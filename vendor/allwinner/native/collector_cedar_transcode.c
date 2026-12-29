#define _GNU_SOURCE
/*
 * collector-cedar-transcode:
 *   Allwinner H618 CedarVE zero-copy hardware MJPEG decode -> H.264 encode
 *   streaming worker for the Unified Collector SDK (RVF1 framing).
 *
 * Protocol:
 *   - CLI: collector-cedar-transcode --probe
 *          collector-cedar-transcode WIDTH HEIGHT FPS
 *   - On startup (streaming mode): writes 32-byte RVF1 READY frame on stdout
 *     (magic = 0x52564630, size = 0).
 *   - For each input RVF1 MJPEG frame on stdin (magic = 0x52564631):
 *     decodes via CedarC libvdecoder/libawmjpeg -> passes zero-copy NV12 IOMMU
 *     address to CedarC libvencoder -> emits 32-byte RVF1 H.264 Annex-B frame
 *     on stdout (with VUI-fixed SPS/PPS prepended on frame 0 and keyframes).
 *   - Cleanly destroys encoder/decoder/memops on EOF or SIGTERM/SIGINT so zero
 *     DMA-BUFs leak.
 */
#include <dlfcn.h>
#include <errno.h>
#include <fcntl.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <unistd.h>

#define RVF1_MAGIC_READY 0x52564630u
#define RVF1_MAGIC_FRAME 0x52564631u
#define MAX_PAYLOAD_BYTES (32u * 1024u * 1024u)

#define LOG(fmt, ...) fprintf(stderr, "[collector-cedar] " fmt "\n", ##__VA_ARGS__)

typedef struct __attribute__((packed)) {
    uint32_t magic;
    uint32_t size;
    uint64_t pts;
    uint64_t duration;
    uint32_t width;
    uint32_t height;
} Rvf1Header;

/* ── CedarC v1.3.0 pinned TrimUI AArch64 ABI ───────────────────────────── */

typedef enum { VENC_CODEC_H264 = 0 } VENC_CODEC_TYPE;
typedef enum { VENC_PIXEL_YUV420SP = 0 } VENC_PIXEL_FMT;
typedef struct VideoEncoder VideoEncoder;

typedef struct ScMemOpsS {
    int   (*open)(void);
    int   (*open2)(void *, void *);
    void  (*close)(void);
    int   (*total_size)(void);
    void *(*palloc)(int, void *, void *);
    void *(*palloc_no_cache)(int, void *, void *);
    void  (*pfree)(void *, void *, void *);
    void  (*flush_cache)(void *, int);
    void *(*ve_get_phyaddr)(void *);
    void *(*ve_get_viraddr)(void *);
    void *(*cpu_get_phyaddr)(void *);
    void *(*cpu_get_viraddr)(void *);
    int   (*mem_set)(void *, int, size_t);
    int   (*mem_cpy)(void *, void *, size_t);
    int   (*mem_read)(void *, void *, size_t);
    int   (*mem_write)(void *, void *, size_t);
    int   (*setup)(void);
    int   (*shutdown)(void);
    unsigned int (*get_ve_addr_offset)(void);
    int   (*get_debug_info)(char *, int);
    void *(*get_vir_by_fd)(int);
    int   (*get_phy_by_fd)(int, void *);
    int   (*free_phy_by_fd)(int, unsigned long);
    int   (*get_fd_by_vir)(void *);
} ScMemOpsS;

typedef struct {
    unsigned char   bEncH264Nalu;
    unsigned int    nInputWidth;
    unsigned int    nInputHeight;
    unsigned int    nDstWidth;
    unsigned int    nDstHeight;
    unsigned int    nStride;
    VENC_PIXEL_FMT  eInputFormat;
    void           *memops;
    void           *veOpsS;
    void           *pVeOpsSelf;
    unsigned char   bOnlyWbFlag;
    unsigned char   bLbcLossyComEnFlag2x;
    unsigned char   bLbcLossyComEnFlag2_5x;
    unsigned char   bIsVbvNoCache;
    unsigned char   _reserved[512];
} VencBaseConfig;

typedef struct {
    unsigned char *pAddrVirY;
    unsigned char *pAddrVirC;
    unsigned char *pAddrPhyY;
    unsigned char *pAddrPhyC;
    unsigned char *_phyUV;
    unsigned char *_virY;
    unsigned char *_virUV;
    int            nID;
    int            _pad;
    long long      nPts;
    long long      nDuration;
    int            bIsFirstFrame;
    int            bLastFrame;
    int            bEnableCorp;
    unsigned int   nShareBufFd;
    unsigned char  _tail[64];
} VencInputBuffer;

typedef struct {
    unsigned long  nID;
    long long      nPts;
    int            bIsKeyFrame;
    unsigned int   nSize0, nSize1, _align;
    unsigned char *pData0, *pData1;
    unsigned char  _tail[512];
} VencOutputBuffer;

typedef struct {
    unsigned char *pBuffer;
    unsigned int   nLength;
} VencHeaderData;

typedef struct {
    int codec, w, h, fps, duration, aspect, is3d, extra_len;
    void *extra;
    int secure, secure1, frame_package, refs, reopen, cts;
    char spare[64];
} HwStreamInfo;

typedef struct {
    char *data;
    int len;
    int64_t pts, pcr;
    int first, last, id, index, valid, infoflag;
    void *info;
    char spare[64];
} HwStreamData;

typedef struct {
    int id, index, format, w, h, stride, top, left, bottom, right, fps, aspect;
    int progressive, topfirst, repeat;
    int64_t pts, pcr;
    unsigned char *data[4];
    int maf;
    void *mafdata;
    int mafstride, prev, bufid;
    uintptr_t phy_y, phy_uv;
} HwPicture;

/* ── Symbols & global handles for clean teardown ───────────────────────── */

static void *g_libVE, *g_libMem, *g_libvenc, *g_libvdec, *g_libmjpeg;
static VideoEncoder *g_enc;
static ScMemOpsS *g_mem;
static void *g_dec;
static HwPicture *g_held;

static void *(*p_GetVeOpsS)(int);
static void *(*p_MemAdapterGetOpsS)(void);
static VideoEncoder *(*p_VideoEncCreate)(VENC_CODEC_TYPE);
static int  (*p_VideoEncInit)(VideoEncoder *, VencBaseConfig *);
static void (*p_VideoEncDestroy)(VideoEncoder *);
static int  (*p_VideoEncSetParameter)(VideoEncoder *, int, void *);
static int  (*p_VideoEncGetParameter)(VideoEncoder *, int, void *);
static int  (*p_AddOneInputBuffer)(VideoEncoder *, VencInputBuffer *);
static int  (*p_VideoEncodeOneFrame)(VideoEncoder *);
static int  (*p_AlreadyUsedInputBuffer)(VideoEncoder *, VencInputBuffer *);
static int  (*p_ValidBitstreamFrameNum)(VideoEncoder *);
static int  (*p_GetOneBitstreamFrame)(VideoEncoder *, VencOutputBuffer *);
static int  (*p_FreeOneBitStreamFrame)(VideoEncoder *, VencOutputBuffer *);

static void *(*p_CreateVideoDecoder)(void);
static int   (*p_InitializeVideoDecoder)(void *, void *, void *);
static void  (*p_DestroyVideoDecoder)(void *);
static int   (*p_RequestVideoStreamBuffer)(void *, int, char **, int *, char **, int *, int);
static int   (*p_SubmitVideoStreamData)(void *, void *, int);
static int   (*p_DecodeVideoStream)(void *, int, int, int, int64_t);
static HwPicture *(*p_RequestPicture)(void *, int);
static int   (*p_ReturnPicture)(void *, void *);

static volatile sig_atomic_t g_stop;
static void on_stop(int sig) { g_stop = sig; }

static void cleanup_all(void) {
    if (g_held && g_dec && p_ReturnPicture) {
        p_ReturnPicture(g_dec, g_held);
        g_held = NULL;
    }
    if (g_enc && p_VideoEncDestroy) {
        p_VideoEncDestroy(g_enc);
        g_enc = NULL;
    }
    if (g_dec && p_DestroyVideoDecoder) {
        p_DestroyVideoDecoder(g_dec);
        g_dec = NULL;
    }
    if (g_mem) {
        g_mem->close();
        g_mem = NULL;
    }
}

#define LOADSYM(lib, var, name) do { \
    *(void **)(&(var)) = dlsym((lib), (name)); \
    if (!(var)) { LOG("dlsym(%s): %s", (name), dlerror()); return -1; } \
} while (0)

static int load_all_symbols(void) {
    g_libVE = dlopen("libVE.so", RTLD_LAZY | RTLD_GLOBAL);
    if (!g_libVE) { LOG("dlopen(libVE.so): %s", dlerror()); return -1; }
    g_libMem = dlopen("libMemAdapter.so", RTLD_LAZY | RTLD_GLOBAL);
    if (!g_libMem) { LOG("dlopen(libMemAdapter.so): %s", dlerror()); return -1; }
    g_libvenc = dlopen("libvencoder.so", RTLD_LAZY | RTLD_GLOBAL);
    if (!g_libvenc) { LOG("dlopen(libvencoder.so): %s", dlerror()); return -1; }
    g_libvdec = dlopen("libvdecoder.so", RTLD_NOW | RTLD_GLOBAL);
    if (!g_libvdec) { LOG("dlopen(libvdecoder.so): %s", dlerror()); return -1; }
    g_libmjpeg = dlopen("libawmjpeg.so", RTLD_NOW | RTLD_GLOBAL);
    if (!g_libmjpeg) { LOG("dlopen(libawmjpeg.so): %s", dlerror()); return -1; }

    LOADSYM(g_libVE,   p_GetVeOpsS,                "GetVeOpsS");
    LOADSYM(g_libMem,  p_MemAdapterGetOpsS,        "MemAdapterGetOpsS");
    LOADSYM(g_libvenc, p_VideoEncCreate,           "VideoEncCreate");
    LOADSYM(g_libvenc, p_VideoEncInit,             "VideoEncInit");
    LOADSYM(g_libvenc, p_VideoEncDestroy,          "VideoEncDestroy");
    LOADSYM(g_libvenc, p_VideoEncSetParameter,     "VideoEncSetParameter");
    LOADSYM(g_libvenc, p_VideoEncGetParameter,     "VideoEncGetParameter");
    LOADSYM(g_libvenc, p_AddOneInputBuffer,        "AddOneInputBuffer");
    LOADSYM(g_libvenc, p_VideoEncodeOneFrame,      "VideoEncodeOneFrame");
    LOADSYM(g_libvenc, p_AlreadyUsedInputBuffer,   "AlreadyUsedInputBuffer");
    LOADSYM(g_libvenc, p_ValidBitstreamFrameNum,   "ValidBitstreamFrameNum");
    LOADSYM(g_libvenc, p_GetOneBitstreamFrame,     "GetOneBitstreamFrame");
    LOADSYM(g_libvenc, p_FreeOneBitStreamFrame,    "FreeOneBitStreamFrame");

    LOADSYM(g_libvdec, p_CreateVideoDecoder,       "CreateVideoDecoder");
    LOADSYM(g_libvdec, p_InitializeVideoDecoder,   "InitializeVideoDecoder");
    LOADSYM(g_libvdec, p_DestroyVideoDecoder,      "DestroyVideoDecoder");
    LOADSYM(g_libvdec, p_RequestVideoStreamBuffer, "RequestVideoStreamBuffer");
    LOADSYM(g_libvdec, p_SubmitVideoStreamData,    "SubmitVideoStreamData");
    LOADSYM(g_libvdec, p_DecodeVideoStream,        "DecodeVideoStream");
    LOADSYM(g_libvdec, p_RequestPicture,           "RequestPicture");
    LOADSYM(g_libvdec, p_ReturnPicture,            "ReturnPicture");

    void (*reg)(void) = dlsym(g_libmjpeg, "CedarPluginVDInit");
    if (!reg) { LOG("dlsym(CedarPluginVDInit) failed"); return -1; }
    reg();
    return 0;
}

/* ── Fix vendor SPS VUI colour description (BT.601 full-range) ─────────── */

struct h264_bits { unsigned char *p; size_t bits, pos; int error; };
static unsigned h264_get(struct h264_bits *b, unsigned n) {
    if (n > 32 || b->pos + n > b->bits) { b->error = 1; return 0; }
    unsigned v = 0;
    while (n--) { v = (v << 1) | ((b->p[b->pos / 8] >> (7 - b->pos % 8)) & 1); b->pos++; }
    return v;
}
static unsigned h264_ue(struct h264_bits *b) {
    unsigned n = 0;
    while (!b->error && !h264_get(b, 1)) { if (++n >= 31) { b->error = 1; return 0; } }
    unsigned x = h264_get(b, n);
    return ((1u << n) - 1) + x;
}
static void h264_put8(struct h264_bits *b, unsigned value) {
    if (b->pos + 8 > b->bits) { b->error = 1; return; }
    for (unsigned n = 0; n < 8; n++, b->pos++) {
        unsigned mask = 1u << (7 - b->pos % 8);
        b->p[b->pos / 8] = (b->p[b->pos / 8] & ~mask) | (((value >> (7 - n)) & 1) ? mask : 0);
    }
}
static size_t h264_fix_header(const unsigned char *src, size_t len, unsigned char *dst, size_t cap) {
    size_t used = 0, off = 0;
    while (off < len) {
        if (off + 5 > len || memcmp(src + off, "\0\0\0\1", 4)) return 0;
        size_t end = off + 4;
        while (end + 4 <= len && memcmp(src + end, "\0\0\0\1", 4)) end++;
        if (end + 4 > len) end = len;
        if ((src[off + 4] & 31) != 7) {
            if (used + end - off > cap) return 0;
            memcpy(dst + used, src + off, end - off);
            used += end - off;
            off = end;
            continue;
        }
        unsigned char rbsp[1024];
        size_t count = 0;
        unsigned zeros = 0;
        for (size_t i = off + 5; i < end; i++) {
            if (zeros == 2 && src[i] == 3) { zeros = 0; continue; }
            if (count == sizeof(rbsp)) return 0;
            rbsp[count++] = src[i];
            zeros = (src[i] == 0) ? (zeros + 1) : 0;
        }
        struct h264_bits b = { .p = rbsp, .bits = count * 8 };
        if (h264_get(&b, 8) != 77) return 0;
        h264_get(&b, 16); h264_ue(&b); h264_ue(&b);
        unsigned poc = h264_ue(&b);
        if (poc == 0) h264_ue(&b);
        else if (poc == 1) {
            h264_get(&b, 1); h264_ue(&b); h264_ue(&b);
            unsigned n = h264_ue(&b);
            if (n > 256) return 0;
            while (n--) h264_ue(&b);
        } else if (poc != 2) return 0;
        h264_ue(&b); h264_get(&b, 1); h264_ue(&b); h264_ue(&b);
        if (!h264_get(&b, 1)) h264_get(&b, 1);
        h264_get(&b, 1);
        if (h264_get(&b, 1)) { for (int i = 0; i < 4; i++) h264_ue(&b); }
        if (!h264_get(&b, 1)) return 0;
        if (h264_get(&b, 1)) { if (h264_get(&b, 8) == 255) h264_get(&b, 32); }
        if (h264_get(&b, 1)) h264_get(&b, 1);
        if (!h264_get(&b, 1)) return 0;
        h264_get(&b, 3);
        if (h264_get(&b, 1) != 1 || h264_get(&b, 1) != 1) return 0;
        h264_put8(&b, 5); h264_put8(&b, 6); h264_put8(&b, 5);
        if (b.error || used + 5 > cap) return 0;
        memcpy(dst + used, src + off, 5);
        used += 5;
        zeros = 0;
        for (size_t i = 0; i < count; i++) {
            if (zeros == 2 && rbsp[i] <= 3) {
                if (used == cap) return 0;
                dst[used++] = 3;
                zeros = 0;
            }
            if (used == cap) return 0;
            dst[used++] = rbsp[i];
            zeros = (rbsp[i] == 0) ? (zeros + 1) : 0;
        }
        off = end;
    }
    return used;
}

static size_t convert_to_annexb(const unsigned char *data, size_t len, unsigned char *dst, size_t cap) {
    static const unsigned char sc[4] = {0, 0, 0, 1};
    if (len >= 4 && data[0] == 0 && data[1] == 0 && data[2] == 0 && data[3] == 1) {
        if (len > cap) return 0;
        memcpy(dst, data, len);
        return len;
    }
    size_t written = 0, off = 0;
    while (off + 4 <= len) {
        unsigned int nal = ((unsigned int)data[off] << 24) |
                           ((unsigned int)data[off + 1] << 16) |
                           ((unsigned int)data[off + 2] << 8) |
                           (unsigned int)data[off + 3];
        if (nal == 0 || off + 4 + nal > len) break;
        if (written + 4 + nal > cap) return 0;
        memcpy(dst + written, sc, 4);
        memcpy(dst + written + 4, data + off + 4, nal);
        written += 4 + nal;
        off += 4 + nal;
    }
    if (written == 0 && len <= cap) {
        memcpy(dst, data, len);
        return len;
    }
    return written;
}

static int read_exact(int fd, void *buf, size_t n, int allow_eof) {
    unsigned char *p = (unsigned char *)buf;
    size_t got = 0;
    while (got < n) {
        ssize_t r = read(fd, p + got, n - got);
        if (r == 0) {
            if (allow_eof && got == 0) return 0;
            return -1;
        }
        if (r < 0) {
            if (errno == EINTR) {
                if (g_stop) return 0;
                continue;
            }
            return -1;
        }
        got += (size_t)r;
    }
    return 1;
}

static int write_exact(int fd, const void *buf, size_t n) {
    const unsigned char *p = (const unsigned char *)buf;
    size_t sent = 0;
    while (sent < n) {
        ssize_t w = write(fd, p + sent, n - sent);
        if (w <= 0) {
            if (w < 0 && errno == EINTR) continue;
            return -1;
        }
        sent += (size_t)w;
    }
    return 0;
}

int main(int argc, char **argv) {
    signal(SIGINT, on_stop);
    signal(SIGTERM, on_stop);
    signal(SIGPIPE, SIG_IGN);

    if (argc == 2 && strcmp(argv[1], "--probe") == 0) {
        if (access("/dev/cedar_dev", R_OK | W_OK) != 0 || access("/dev/cedar_heap", R_OK | W_OK) != 0) {
            LOG("missing /dev/cedar_dev or /dev/cedar_heap");
            return 1;
        }
        if (load_all_symbols() != 0) return 1;
        printf("{\"available\":true,\"backend\":\"cedar\",\"decoder\":\"libawmjpeg\",\"encoder\":\"libvencoder_h264\"}\n");
        return 0;
    }

    if (argc != 4) {
        fprintf(stderr, "usage: %s --probe | %s WIDTH HEIGHT FPS\n", argv[0], argv[0]);
        return 2;
    }

    /* Isolate binary RVF1 stream from vendor CedarC stdout INFO logs. */
    int out_fd = dup(STDOUT_FILENO);
    if (out_fd < 0) { perror("dup stdout"); return 1; }
    dup2(STDERR_FILENO, STDOUT_FILENO);

    unsigned w = (unsigned)atoi(argv[1]);
    unsigned h = (unsigned)atoi(argv[2]);
    unsigned fps = (unsigned)atoi(argv[3]);
    if (fps < 1 || fps > 120) fps = 30;
    unsigned stride = (w + 15u) & ~15u;
    if ((w % 32) || (h % 16) || w < 16 || h < 16 || w > 3840 || h > 2160) {
        LOG("unsupported CedarC dimensions %ux%u (requires w%%32==0, h%%16==0)", w, h);
        return 2;
    }

    if (load_all_symbols() != 0) return 1;
    atexit(cleanup_all);

    int *vendor_log = dlsym(RTLD_DEFAULT, "GLOBAL_LOG_LEVEL");
    if (vendor_log) *vendor_log = 6;

    /* 1. Init CedarC HW MJPEG decoder */
    g_dec = p_CreateVideoDecoder();
    if (!g_dec) { LOG("CreateVideoDecoder failed"); return 1; }
    HwStreamInfo sinfo = { .codec = 0x101, .w = (int)w, .h = (int)h, .fps = (int)(fps * 1000),
                           .duration = (int)(1000000 / fps), .frame_package = 1 };
    union { uint64_t align; unsigned char b[1024]; } dcfg = {0};
    *(int *)(dcfg.b + 48) = 6; /* NV12 */
    *(int *)(dcfg.b + 72) = 2 * 1024 * 1024;
    *(int *)(dcfg.b + 88) = 16;
    *(int *)(dcfg.b + 104) = 1;
    *(int *)(dcfg.b + 108) = 1;
    *(int *)(dcfg.b + 116) = 1;
    int ve_mhz = getenv("H618_VE_MHZ") ? atoi(getenv("H618_VE_MHZ")) : 600;
    if (ve_mhz != 300 && ve_mhz != 600) ve_mhz = 600;
    *(int *)(dcfg.b + 172) = ve_mhz;
    int rc = p_InitializeVideoDecoder(g_dec, &sinfo, dcfg.b);
    if (rc != 0) { LOG("InitializeVideoDecoder failed: %d", rc); return 1; }

    /* 2. Init CedarC HW H.264 encoder */
    g_mem = (ScMemOpsS *)p_MemAdapterGetOpsS();
    if (!g_mem || g_mem->open()) { LOG("MemAdapter open failed"); return 1; }
    g_enc = p_VideoEncCreate(VENC_CODEC_H264);
    if (!g_enc) { LOG("VideoEncCreate failed"); return 1; }

    int bitrate = (int)(w * h * 4);
    int ifps = (int)fps;
    int gop = (int)fps;
    int profile[2] = { 77, (w * h > 1920 * 1080) ? 51 : 41 };
    int qp[2] = { 45, 20 };
    p_VideoEncSetParameter(g_enc, 0, &bitrate);
    p_VideoEncSetParameter(g_enc, 1, &ifps);
    p_VideoEncSetParameter(g_enc, 2, &gop);
    p_VideoEncSetParameter(g_enc, 0x103, profile);
    p_VideoEncSetParameter(g_enc, 0x102, qp);
    struct { int format; unsigned char full; unsigned char pad[3]; int src, dst; } sig = { 5, 1, {0}, 5, 5 };
    p_VideoEncSetParameter(g_enc, 0x10a, &sig);

    VencBaseConfig ecfg = {0};
    ecfg.bEncH264Nalu = 0;
    ecfg.nInputWidth = w;
    ecfg.nInputHeight = h;
    ecfg.nDstWidth = w;
    ecfg.nDstHeight = h;
    ecfg.nStride = stride;
    ecfg.eInputFormat = VENC_PIXEL_YUV420SP;
    ecfg.memops = g_mem;
    ecfg.veOpsS = p_GetVeOpsS(0);
    if (p_VideoEncInit(g_enc, &ecfg) != 0) { LOG("VideoEncInit failed"); return 1; }

    int (*freqfn)(VideoEncoder *, int) = dlsym(g_libvenc, "VideoEncoderSetFreq");
    if (freqfn) freqfn(g_enc, ve_mhz);

    VencHeaderData *hdr = calloc(1, 1024);
    if (!hdr || p_VideoEncGetParameter(g_enc, 0x101, hdr) || !hdr->pBuffer || !hdr->nLength || hdr->nLength > 4096) {
        LOG("SPS/PPS query failed");
        free(hdr);
        return 1;
    }
    unsigned char fixed_header[2048];
    size_t header_len = h264_fix_header(hdr->pBuffer, hdr->nLength, fixed_header, sizeof(fixed_header));
    if (!header_len) {
        if (hdr->nLength <= sizeof(fixed_header)) {
            memcpy(fixed_header, hdr->pBuffer, hdr->nLength);
            header_len = hdr->nLength;
        } else {
            LOG("SPS/PPS fix failed");
            free(hdr);
            return 1;
        }
    }
    free(hdr);

    /* 3. Emit RVF1 READY handshake on out_fd */
    Rvf1Header ready_hdr = { RVF1_MAGIC_READY, 0, 0, 0, w, h };
    if (write_exact(out_fd, &ready_hdr, sizeof(ready_hdr)) != 0) return 1;

    size_t in_cap = 2 * 1024 * 1024;
    unsigned char *in_buf = malloc(in_cap);
    size_t out_cap = 4 * 1024 * 1024;
    unsigned char *raw_bs = malloc(out_cap);
    size_t annexb_cap = out_cap + sizeof(fixed_header);
    unsigned char *annexb_buf = malloc(annexb_cap);
    VencInputBuffer *vin = calloc(1, 2048);
    VencOutputBuffer *vout = calloc(1, 1024);
    if (!in_buf || !raw_bs || !annexb_buf || !vin || !vout) return 1;

    uint64_t frame_idx = 0;
    int status = 0;

    while (!g_stop) {
        Rvf1Header fhdr;
        int rr = read_exact(STDIN_FILENO, &fhdr, sizeof(fhdr), 1);
        if (rr == 0) break; /* clean EOF */
        if (rr < 0) { LOG("truncated RVF1 header"); status = 1; break; }
        if (fhdr.magic != RVF1_MAGIC_FRAME || fhdr.size == 0 || fhdr.size > MAX_PAYLOAD_BYTES ||
            fhdr.width != w || fhdr.height != h) {
            LOG("invalid RVF1 frame header (magic=0x%x size=%u %ux%u)", fhdr.magic, fhdr.size, fhdr.width, fhdr.height);
            status = 1;
            break;
        }
        if (fhdr.size > in_cap) {
            unsigned char *nb = realloc(in_buf, fhdr.size);
            if (!nb) { status = 1; break; }
            in_buf = nb;
            in_cap = fhdr.size;
        }
        if (read_exact(STDIN_FILENO, in_buf, fhdr.size, 0) != 1) {
            LOG("truncated MJPEG payload");
            status = 1;
            break;
        }

        /* Hardware MJPEG decode */
        char *a = NULL, *b = NULL;
        int na = 0, nb = 0;
        int len = (int)fhdr.size;
        if (p_RequestVideoStreamBuffer(g_dec, len, &a, &na, &b, &nb, 0) ||
            na < 0 || nb < 0 || !a || (na < len && (!b || nb < len - na))) {
            LOG("RequestVideoStreamBuffer failed");
            status = 1;
            break;
        }
        int n1 = (na < len) ? na : len;
        memcpy(a, in_buf, (size_t)n1);
        if (n1 < len) memcpy(b, in_buf + n1, (size_t)(len - n1));
        HwStreamData sdata = { .data = a, .len = len, .pts = (int64_t)(fhdr.pts / 1000),
                               .pcr = -1, .first = 1, .last = 1, .valid = 1 };
        if (p_SubmitVideoStreamData(g_dec, &sdata, 0)) {
            LOG("SubmitVideoStreamData failed");
            status = 1;
            break;
        }
        g_held = NULL;
        for (int tries = 0; tries < 8 && !g_held; tries++) {
            int drc = p_DecodeVideoStream(g_dec, 0, 0, 0, 0);
            if (drc < 0) { LOG("DecodeVideoStream=%d", drc); status = 1; break; }
            g_held = p_RequestPicture(g_dec, 0);
            if (!g_held && drc == 5) { LOG("JPEG rejected at frame %llu", (unsigned long long)frame_idx); status = 1; break; }
        }
        if (status || !g_held || g_held->format != 6 || !g_held->phy_y || !g_held->phy_uv) {
            LOG("hardware JPEG decode produced invalid picture at frame %llu", (unsigned long long)frame_idx);
            status = 1;
            break;
        }

        /* Zero-copy IOMMU NV12 -> Hardware H.264 encode */
        memset(vin, 0, 2048);
        memset(vout, 0, 1024);
        vin->_virY = g_held->data[0];
        vin->_virUV = g_held->data[1];
        vin->pAddrPhyC = (unsigned char *)g_held->phy_y;
        vin->_phyUV = (unsigned char *)g_held->phy_uv;
        vin->nID = (int)frame_idx;
        vin->nPts = (long long)(fhdr.pts / 1000);

        if (p_AddOneInputBuffer(g_enc, vin) || p_VideoEncodeOneFrame(g_enc)) {
            LOG("VideoEncodeOneFrame failed at frame %llu", (unsigned long long)frame_idx);
            status = 1;
            break;
        }
        if (p_AlreadyUsedInputBuffer(g_enc, vin) || p_ReturnPicture(g_dec, g_held)) {
            g_held = NULL;
            LOG("buffer return failed at frame %llu", (unsigned long long)frame_idx);
            status = 1;
            break;
        }
        g_held = NULL;

        if (p_ValidBitstreamFrameNum(g_enc) < 1 || p_GetOneBitstreamFrame(g_enc, vout)) {
            LOG("GetOneBitstreamFrame failed at frame %llu", (unsigned long long)frame_idx);
            status = 1;
            break;
        }
        size_t bs_len = (size_t)vout->nSize0 + (size_t)vout->nSize1;
        if (bs_len == 0 || bs_len > MAX_PAYLOAD_BYTES ||
            (vout->nSize0 && !vout->pData0) || (vout->nSize1 && !vout->pData1)) {
            p_FreeOneBitStreamFrame(g_enc, vout);
            LOG("invalid bitstream size %zu", bs_len);
            status = 1;
            break;
        }
        if (bs_len > out_cap) {
            unsigned char *nb1 = realloc(raw_bs, bs_len);
            if (!nb1) { p_FreeOneBitStreamFrame(g_enc, vout); status = 1; break; }
            raw_bs = nb1;
            size_t new_cap = bs_len + sizeof(fixed_header);
            unsigned char *nb2 = realloc(annexb_buf, new_cap);
            if (!nb2) { p_FreeOneBitStreamFrame(g_enc, vout); status = 1; break; }
            annexb_buf = nb2;
            annexb_cap = new_cap;
            out_cap = bs_len;
        }
        if (vout->nSize0) memcpy(raw_bs, vout->pData0, vout->nSize0);
        if (vout->nSize1) memcpy(raw_bs + vout->nSize0, vout->pData1, vout->nSize1);
        int is_key = (frame_idx == 0) || (vout->bIsKeyFrame != 0);
        if (p_FreeOneBitStreamFrame(g_enc, vout)) { status = 1; break; }

        size_t prefix = 0;
        if (is_key) {
            memcpy(annexb_buf, fixed_header, header_len);
            prefix = header_len;
        }
        size_t body = convert_to_annexb(raw_bs, bs_len, annexb_buf + prefix, annexb_cap - prefix);
        if (body == 0) { status = 1; break; }

        Rvf1Header ohdr = { RVF1_MAGIC_FRAME, (uint32_t)(prefix + body), fhdr.pts, fhdr.duration, w, h };
        if (write_exact(out_fd, &ohdr, sizeof(ohdr)) != 0 ||
            write_exact(out_fd, annexb_buf, prefix + body) != 0) {
            status = 1;
            break;
        }
        frame_idx++;
    }

    free(in_buf);
    free(raw_bs);
    free(annexb_buf);
    free(vin);
    free(vout);
    cleanup_all();
    return status;
}
