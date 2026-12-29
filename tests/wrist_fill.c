/* Deterministic synthetic UVC input to the packaged library. No USB device. */
#include "wrist_replay.h"

struct Audit {
    uint32_t extra, pairs, uncertain, count;
    uint32_t filled, events, rejected, max_consecutive;
    uint32_t row[32][7];
};
static struct Audit audit;
static int (*attach)(uvc_stream_handle_t *, void *, size_t);
static void (*close_stream)(uvc_stream_handle_t *);
static uint32_t fid, tick;
static int64_t host;

static Camera *start(void) {
    Camera *c=camera(0);
    c->s.running=0;
    c->s.stream_if=&c->iface;
    c->d.streams=&c->s;
    c->s.prev=&c->s;
    assert(attach(&c->s,&audit,sizeof(audit))==0);
    c->s.running=1;
    fid=0;
    tick=UINT32_MAX-11*step; /* first gap crosses PTS/SCR wrap */
    host=origin;
    return c;
}
static void finish(Camera *c) {
    c->s.running=0;
    close_stream(&c->s);
}

/* Advance device time even for a silent trigger. */
static void emit(Camera *c,int tag) {
    if (tag>=0) {
        uint8_t p[]={12,0x8e|(fid++&1),0,0,0,0,0,0,0,0,0,0,0xff,0xd8,tag,0xff,0xd9};
        uint32_t scr=tick+480000;
        memcpy(p+2,&tick,4);
        memcpy(p+6,&scr,4);
        now_ns=host;
        feed(&c->s,p,sizeof(p));
    } else if (tag==-1) {
        packet(c,0xce|(fid++&1),tick,host-10000000);
    }
    tick+=step;
    host+=ns(step);
}

static int64_t read_tag(Camera *c,uint32_t expected,int tag) {
    int64_t t;
    assert(take(c,&t)==expected);
    assert(c->s.frame.data_bytes==5 && ((uint8_t *)c->s.frame.data)[2]==tag);
    return t;
}

static void burst(int missing, int silent) {
    Camera *c=start();
    int64_t t=0;
    for (int i=0;i<11;i++) {
        emit(c,i);
        t=read_tag(c,i,i);
    }
    for (int i=0;i<missing;i++) emit(c,silent?-2:-1);
    emit(c,99);
    assert(c->s.pts_clock.count==12); /* no synthetic samples in fit */
    if (missing<=3) {
        assert(audit.max_consecutive==3 && audit.filled==(unsigned)missing);
        assert(audit.events==1 && audit.rejected==0);
        assert(audit.row[0][0]==5 && audit.row[0][1]==11 && audit.row[0][3]==(unsigned)missing);
        for (int i=0;i<=missing;i++) {
            int64_t n=read_tag(c,11+i,i==missing?99:10);
            assert(n-t>33000000 && n-t<33700000);
            t=n;
        }
        emit(c,100);
        read_tag(c,12+missing,100);
    } else {
        assert(!audit.filled && c->s.hold_count==1);
        int64_t n=read_tag(c,silent?11:11+missing,99);
        assert(n-t>160000000); /* leave real timestamp gap visible */
    }
    assert(!c->s.hold_count);
    finish(c);
}

/* Advance the test host clock, without sleeping, to test exact quota boundaries. */
static void quotas(void) {
    Camera *c=start();
    uint32_t seq=0;
    for (int i=0;i<24;i++) {
        int reject=(i==1 || i==6 || i==22 || i==23);
        if (i>0 && i!=1) host+=12000000000LL;
        if (i==7 || i==12 || i==17 || i==22) host+=3600000000000LL;
        for (int j=0;j<6;j++) {
            emit(c,42);
            read_tag(c,seq++,42);
        }
        for (int j=0;j<3;j++) emit(c,-1);
        emit(c,43);
        if (reject) {
            assert(c->s.hold_count==1);
            seq+=3;
        } else {
            for (int j=0;j<3;j++) read_tag(c,seq++,42);
        }
        read_tag(c,seq++,43);
    }
    finish(c);
    assert(audit.events==20 && audit.filled==60 && audit.rejected==4);
}

static void blocked_gap(int mode) {
    Camera *c=start();
    int warm=mode==0?4:11;
    for (int i=0;i<warm;i++) {
        emit(c,i);
        read_tag(c,i,i);
    }
    if (mode==1) {
        uint8_t p[]={12,0x8e|(fid++&1),0,0,0,0,0,0,0,0,0,0,0x80,0x80,0xff,0xd9};
        memcpy(p+2,&tick,4);
        now_ns=host;
        feed(&c->s,p,sizeof(p));
        tick+=step;
        host+=ns(step);
    } else {
        emit(c,-1);
    }
    if (mode==2) {
        /* PTS suggests one missed period, but SCR did not advance. */
        uint32_t stale=tick-2*step+480000;
        uint8_t p[]={12,0x8e|(fid&1),0,0,0,0,0,0,0,0,0,0,0xff,0xd8,99,0xff,0xd9};
        memcpy(p+2,&tick,4);
        memcpy(p+6,&stale,4);
        now_ns=host;
        feed(&c->s,p,sizeof(p));
    } else {
        emit(c,99);
    }
    assert(!audit.filled && c->s.hold_count==1);
    read_tag(c,warm+1,99);
    finish(c);
}

/* An image after a short header must never supply PTS/SCR bytes. */
static void truncated_clock(void) {
    const uint8_t flags[] = {0x86, 0x8a, 0x8e};
    const uint8_t lengths[] = {5, 7, 11};
    for (int i=0; i<3; i++) {
        Camera *c=start();
        for (int j=0; j<11; j++) {
            emit(c,j);
            read_tag(c,j,j);
        }
        uint8_t pkt[16]={lengths[i], flags[i] | (fid++&1)};
        uint8_t jpeg[]={0xff,0xd8,55,0xff,0xd9};
        memcpy(pkt+lengths[i],jpeg,sizeof(jpeg));
        now_ns=host;
        feed(&c->s,pkt,lengths[i]+sizeof(jpeg));
        assert(!c->s.hold_count && !c->s.has_scr && !c->s.has_pts);
        tick+=step;
        host+=ns(step);
        emit(c,99);
        assert(!audit.filled && c->s.hold_count==1);
        read_tag(c,12,99);
        finish(c);
    }
}

static void fifo_overflow(void) {
    Camera *c=start();
    for (int i=0;i<24;i++) emit(c,i);
    emit(c,-1);
    emit(c,25);
    assert(audit.filled==1 && c->s.hold_count==24);
    for (int i=2;i<26;i++) read_tag(c,i,i==24?23:i);
    finish(c);
}

int main(int argc,char **argv) {
    assert(argc==2);
    void *lib=dlopen(argv[1],RTLD_LAZY|RTLD_LOCAL);
    assert(lib);
    feed=dlsym(lib,"_uvc_process_payload");
    poll_frame=dlsym(lib,"uvc_stream_get_frame");
    attach=dlsym(lib,"rv_guard_attach");
    close_stream=dlsym(lib,"uvc_stream_close");
    assert(feed && poll_frame && attach && close_stream);
    for (int n=1;n<=5;n++) {
        burst(n,0);
        burst(n,1);
    }
    for (int mode=0;mode<3;mode++) blocked_gap(mode);
    truncated_clock();
    quotas();
    fifo_overflow();
    puts("PASS wrist fill payloads, clock, sequence, wrap, FIFO, cooldown and quotas");
    return 0;
}
