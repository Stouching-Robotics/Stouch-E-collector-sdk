#include <stddef.h>
#include "wrist_replay.h"


typedef struct {
    uint64_t t, i;
    uint32_t kind, seq, bytes, pts, scr, fid, state, detail, xfer, pkt, actual, stored;
    uint8_t data[1280];
} Rec;
typedef struct {
    uint64_t count, cutoff;
    uint32_t capacity, transfer, packet, sealed;
    uint32_t published, early_kind;
    uint64_t early_ns;
    uint32_t early_seq, early_detail;
    uint64_t early_post_ns;
    Rec slot[64];
} Ring;
_Static_assert(offsetof(Ring, slot)==64, "Ring header size");

static void bad_soi_frame(Camera *c, int fid, uint32_t pts, int64_t t) {
    now_ns = t;
    uint8_t b[18] = {12, (uint8_t)(0x8c | (fid & 1) | 2), 0,0,0,0, 0,0,0,0, 0,0,
                     0x80, 0x80, 0x01, 0x02, 0xff, 0xd9};
    memcpy(b+2, &pts, 4); memcpy(b+6, &pts, 4);
    feed(&c->s, b, sizeof(b));
}

int main(int argc,char **argv) {
    assert(argc==3);
    void *lib=dlopen(argv[1],RTLD_LAZY|RTLD_LOCAL);
    if(!lib) {fprintf(stderr,"%s\n",dlerror());return 1;}
    feed=dlsym(lib,"_uvc_process_payload");
    poll_frame=dlsym(lib,"uvc_stream_get_frame");
    int (*attach)(uvc_stream_handle_t*,void*,size_t)=dlsym(lib,"rv_wrist_attach");
    void (*cut)(void*,uint64_t)=dlsym(lib,"rv_wrist_cutoff");
    int (*early)(void*,uint64_t*,uint32_t*,uint32_t*,uint32_t*)=dlsym(lib,"rv_wrist_early");
    assert(attach && cut && early);
    Camera *c=camera(53800);
    c->s.running=0;
    Ring r={0};
    assert(attach(&c->s,&r,sizeof(r))==0);
    assert(attach(&c->s,&r,sizeof(r))!=0);
    c->s.running=1;
    int64_t last,ts;
    uint32_t p=321000000;
    warm(c,p,&last);
    assert(r.count==240 && r.capacity==64 && r.published==120);
    assert(early(&r,NULL,NULL,NULL,NULL)==0);
    packet(c,0xce,p,origin);
    packet(c,0xcf,p+244000,origin+ns(244000));
    good(c,0,p+step,origin+ns(step));
    assert(take(c,&ts)==53922);
    assert(r.slot[241%64].kind==3 && r.slot[241%64].seq==53920);
    assert(r.slot[243%64].kind==3 && r.slot[243%64].seq==53921);
    assert(r.slot[245%64].kind==2 && r.slot[245%64].seq==53922);
    for(int i=0;i<26;i++) good(c,i+1,p+(i+2)*step,origin+ns((i+2)*step));
    assert(r.count==300);
    unsigned evicted=0;
    for(int j=0;j<64;j++) evicted+=r.slot[j].kind==8;
    assert(evicted==2);
    cut(&r,now_ns);
    /* Cutoff must be monotonic (cannot extend to a later timestamp). */
    cut(&r,now_ns+1000000000ULL);
    assert(r.cutoff==(uint64_t)now_ns);
    good(c,1,p+28*step,origin+ns(28*step));
    assert(r.count==300);
    FILE *out=fopen(argv[2],"wb");assert(out);
    fwrite(&r,1,sizeof(r),out);fclose(out);
    dispose(c);

    /* Test 2: startup bad_soi (<10 published) must NOT trigger; post-startup bad_soi_end MUST trigger. */
    Camera *c2=camera(1);
    c2->s.running=0;
    Ring r2={0};
    assert(attach(&c2->s,&r2,sizeof(r2))==0);
    c2->s.running=1;
    uint32_t p2=100000000;
    int64_t t2=origin;
    /* Emit 2 startup bad_soi frames before 10 good frames: must stay unarmed. */
    bad_soi_frame(c2,0,p2,t2); p2+=step; t2+=ns(step);
    bad_soi_frame(c2,1,p2,t2); p2+=step; t2+=ns(step);
    assert(early(&r2,NULL,NULL,NULL,NULL)==0 && r2.cutoff==UINT64_MAX);
    /* Publish 10 clean frames (taking them out so FIFO does not evict). */
    for(int i=0;i<10;i++) {
        good(c2,i&1,p2,t2);
        take(c2,&ts);
        p2+=step; t2+=ns(step);
    }
    assert(r2.published==10 && early(&r2,NULL,NULL,NULL,NULL)==0);
    /* Now 1st post-startup bad_soi_end must arm early trigger immediately and set cutoff=t2+3s. */
    int64_t t_bad=t2;
    bad_soi_frame(c2,0,p2,t_bad);
    uint64_t ens=0; uint32_t ek=0, eseq=0, edet=0;
    assert(early(&r2,&ens,&ek,&eseq,&edet)==1);
    assert(ens==(uint64_t)t_bad && ek==7 /* RV_BAD_SOI_END */);
    assert(r2.cutoff==(uint64_t)t_bad+3000000000ULL);
    /* A second bad_soi_end must NOT overwrite the first early trigger. */
    bad_soi_frame(c2,1,p2+step,t_bad+ns(step));
    uint64_t ens2=0;
    assert(early(&r2,&ens2,NULL,NULL,NULL)==1 && ens2==ens);
    dispose(c2);

    /* Test 3: post-startup PTS glitch (RV_PTS_FALLBACK) MUST arm early trigger immediately. */
    Camera *c3=camera(100);
    c3->s.running=0;
    Ring r3={0};
    assert(attach(&c3->s,&r3,sizeof(r3))==0);
    c3->s.running=1;
    uint32_t p3=200000000;
    int64_t t3=origin;
    for(int i=0;i<12;i++) {
        good(c3,i&1,p3,t3);
        take(c3,&ts);
        p3+=step; t3+=ns(step);
    }
    assert(r3.published==12 && early(&r3,NULL,NULL,NULL,NULL)==0);
    /* Inject a short d_pts (649973 ticks = 13.54ms, like take004) to trigger PTS glitch #1. */
    int64_t t_glitch=t3;
    good(c3,0,p3 - step + 649973, t_glitch);
    take(c3,&ts);
    assert(early(&r3,&ens,&ek,&eseq,&edet)==1);
    assert(ens==(uint64_t)(t_glitch+10000000) && ek==12 /* RV_PTS_FALLBACK */ && edet==1);
    assert(r3.cutoff==(uint64_t)(t_glitch+10000000)+3000000000ULL);
    dispose(c3);

    printf("PASS wrap, increment reasons, 2 FIFO evictions, cut-off, startup-ignore, early bad_soi_end & early pts_fallback\n");
    return 0;
}
