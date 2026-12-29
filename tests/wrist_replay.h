/* Offline libuvc payload replay. No stream/device open, no USB API calls. */
#include "libuvc/libuvc.h"
#include "libuvc/libuvc_internal.h"
#include <dlfcn.h>
#include <inttypes.h>
#include <time.h>

static void (*feed)(uvc_stream_handle_t *,uint8_t *,size_t);
static uvc_error_t (*poll_frame)(uvc_stream_handle_t *,uvc_frame_t **,int32_t);
static int64_t now_ns;
static const uint32_t step = 1600009; /* 30 Hz on the historical DECXIN clock */
static const int64_t origin = 55154460000000LL;
static int64_t ns(uint64_t ticks) { return (ticks*1000+24)/48; }

/* Supply a test-only clock to the dynamically loaded library. */
int clock_gettime(clockid_t id, struct timespec *ts) {
    (void)id;
    ts->tv_sec=now_ns/1000000000;
    ts->tv_nsec=now_ns%1000000000;
    return 0;
}

typedef struct {
    uvc_stream_handle_t s;
    uvc_device_handle_t d;
    uvc_device_info_t info;
    uvc_streaming_interface_t iface;
    uvc_format_desc_t fmt;
    uvc_frame_desc_t frame;
} Camera;

static Camera *camera(uint32_t first) {
    Camera *c = calloc(1,sizeof(*c));
    assert(c);
    uvc_stream_handle_t *s = &c->s;
    s->devh=&c->d; c->d.info=&c->info; c->info.stream_ifs=&c->iface;
    c->iface.format_descs=&c->fmt; c->fmt.frame_descs=&c->frame;
    c->frame.wWidth=1280; c->frame.wHeight=960;
    s->seq=first+1; s->running=1; s->active_transfers=16;
    s->frame_format=UVC_FRAME_FORMAT_MJPEG;
    s->cur_ctrl.dwMaxVideoFrameSize=512*1024;
    s->outbuf=malloc(s->cur_ctrl.dwMaxVideoFrameSize);
    for(int i=0;i<LIBUVC_HOLD_QUEUE_LEN;++i)
        s->hold_slots[i].buf=malloc(s->cur_ctrl.dwMaxVideoFrameSize);
    s->pts_clock.enabled=1; s->pts_clock.subtract_tx=1;
    s->pts_clock.nominal_hz=48000000; s->pts_clock.ns_per_tick=1e9/48000000;
    pthread_mutex_init(&s->cb_mutex,NULL); pthread_cond_init(&s->cb_cond,NULL);
    return c;
}

static void dispose(Camera *c) {
    uvc_stream_handle_t *s=&c->s;
    free(s->outbuf); free(s->frame.data);
    for(int i=0;i<LIBUVC_HOLD_QUEUE_LEN;++i) free(s->hold_slots[i].buf);
    pthread_mutex_destroy(&s->cb_mutex); pthread_cond_destroy(&s->cb_cond);
    free(c);
}

static void packet(Camera *c, uint8_t flags, uint32_t pts, int64_t host) {
    uint8_t p[]={12,flags,0,0,0,0,0,0,0,0,0,0,0xff,0xd8,1,2,0xff,0xd9};
    uint32_t scr=pts+480000;
    memcpy(p+2,&pts,4); memcpy(p+6,&scr,4);
    now_ns=host+10000000;
    feed(&c->s,p,sizeof(p));
}
static void good(Camera *c, uint32_t fid, uint32_t pts, int64_t host) {
    packet(c,0x8e|(fid&1),pts,host);
}
static uint32_t take(Camera *c, int64_t *ts) {
    uvc_frame_t *f=NULL;
    assert(poll_frame(&c->s,&f,-1)==0 && f!=NULL);
    *ts=(int64_t)f->capture_time_finished.tv_sec*1000000000+f->capture_time_finished.tv_nsec;
    return f->sequence;
}
static void warm(Camera *c, uint32_t first_bad_pts, int64_t *last) {
    /* A simulated continuous 30 Hz stream ending one period before the trace. */
    for(int i=120;i>0;--i) {
        uint32_t n=53920-i;
        good(c,n,first_bad_pts-i*step,origin-ns(i*step));
        assert(take(c,last)==n);
    }
}
