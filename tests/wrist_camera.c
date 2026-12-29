#include "wrist_replay.h"
void *fake_camera(const char *path) {
    void *lib=dlopen(path,RTLD_LAZY|RTLD_LOCAL);
    assert(lib);
    feed=dlsym(lib,"_uvc_process_payload");
    assert(feed);
    Camera *c=camera(0);
    c->s.running=0;
    c->s.stream_if=&c->iface;
    c->d.streams=&c->s;
    c->s.prev=&c->s;
    return c;
}
void fake_emit(Camera *c,int mode) {
    c->s.running=1;
    for(int i=0;i<12;i++)good(c,i,i*step,origin+ns(i*step));
    if (mode == 3) {
        packet(c,0xce,12*step,origin+ns(12*step));
        packet(c,0xcf,12*step+1000,origin+ns(12*step+1000));
        good(c,0,13*step,origin+ns(13*step));
        c->s.running=0;
        return;
    }
    good(c,0,11*step+713077,origin+ns(11*step+713077));
    if(mode!=2)good(c,1,(12+mode)*step,origin+ns((12+mode)*step));
    c->s.running=0;
}
