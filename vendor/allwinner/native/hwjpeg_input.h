/* ABI for the pinned 2025-11-28 AArch64 CedarC firmware. */
typedef struct {int codec,w,h,fps,duration,aspect,is3d,extra_len;void *extra;int secure,secure1,frame_package,refs,reopen,cts;char spare[64];} HwStreamInfo;
typedef struct {char *data;int len;int64_t pts,pcr;int first,last,id,index,valid,infoflag;void *info;char spare[64];} HwStreamData;
typedef struct {int id,index,format,w,h,stride,top,left,bottom,right,fps,aspect,progressive,topfirst,repeat;int64_t pts,pcr;unsigned char *data[4];int maf;void *mafdata;int mafstride,prev,bufid;uintptr_t phy_y,phy_uv;} HwPicture;
struct jpeg_clip {
 unsigned char *data;size_t bytes,offset[1000],size[1000];unsigned count;
 void *decoder,*lib,*plugin;HwPicture *held;
 void (*destroy)(void*);
 int (*request)(void*,int,char**,int*,char**,int*,int);
 int (*submit)(void*,void*,int);
 int (*decode)(void*,int,int,int,int64_t);
 HwPicture *(*picture)(void*,int);
 int (*retpic)(void*,void*);
};
static struct jpeg_clip *active_clip;
static void clip_cleanup(void){
 struct jpeg_clip *c=active_clip;if(!c)return;
 if(c->held){c->retpic(c->decoder,c->held);c->held=NULL;}
 if(c->decoder){c->destroy(c->decoder);c->decoder=NULL;}
 free(c->data);c->data=NULL;active_clip=NULL;
}
static int clip_open(struct jpeg_clip *c,const char *path,unsigned w,unsigned h){
 memset(c,0,sizeof(*c));active_clip=c;atexit(clip_cleanup);
 FILE *f=fopen(path,"rb");if(!f)return -1;
 fseek(f,0,SEEK_END);long len=ftell(f);rewind(f);if(len<=0||len>128*1024*1024){fclose(f);return -1;}
 c->data=malloc(len);c->bytes=len;if(!c->data||fread(c->data,1,len,f)!=(size_t)len){fclose(f);return -1;}fclose(f);
 for(size_t i=0;i+1<c->bytes;){
  if(c->data[i]!=255||c->data[i+1]!=216){i++;continue;}size_t start=i;i+=2;
  while(i+1<c->bytes&&!(c->data[i]==255&&c->data[i+1]==217))i++;
  if(i+1==c->bytes||c->count>=1000)return -1;
  c->offset[c->count]=start;c->size[c->count++]=i+2-start;i+=2;
 }
 if(!c->count)return -1;
 c->lib=dlopen("libvdecoder.so",RTLD_NOW|RTLD_GLOBAL);if(!c->lib){LOG("%s",dlerror());return -1;}
 c->plugin=dlopen("libawmjpeg.so",RTLD_NOW|RTLD_GLOBAL);if(!c->plugin){LOG("%s",dlerror());return -1;}
 void (*reg)(void)=dlsym(c->plugin,"CedarPluginVDInit");if(!reg)return -1;reg();
 void *(*create)(void)=dlsym(c->lib,"CreateVideoDecoder");
 int (*init)(void*,void*,void*)=dlsym(c->lib,"InitializeVideoDecoder");
 c->destroy=dlsym(c->lib,"DestroyVideoDecoder");c->request=dlsym(c->lib,"RequestVideoStreamBuffer");
 c->submit=dlsym(c->lib,"SubmitVideoStreamData");c->decode=dlsym(c->lib,"DecodeVideoStream");
 c->picture=dlsym(c->lib,"RequestPicture");c->retpic=dlsym(c->lib,"ReturnPicture");
 if(!create||!init||!c->destroy||!c->request||!c->submit||!c->decode||!c->picture||!c->retpic)return -1;
 c->decoder=create();if(!c->decoder)return -1;
 HwStreamInfo info={.codec=0x101,.w=w,.h=h,.fps=30000,.duration=33333,.frame_package=1};
 union {uint64_t align;unsigned char b[1024];} cfg={0};
 *(int*)(cfg.b+48)=6; /* NV12 */
 *(int*)(cfg.b+72)=2*1024*1024;*(int*)(cfg.b+88)=16;
 *(int*)(cfg.b+104)=1;*(int*)(cfg.b+108)=1;*(int*)(cfg.b+116)=1;
 *(int*)(cfg.b+172)=getenv("H618_VE_MHZ")?atoi(getenv("H618_VE_MHZ")):600;
 int rc=init(c->decoder,&info,cfg.b);if(rc){LOG("hardware JPEG init=%d",rc);return -1;}
 return 0;
}
static HwPicture *clip_decode(struct jpeg_clip *c,unsigned frame,unsigned w,unsigned h){
 unsigned j=frame%c->count;int len=c->size[j];char *a=NULL,*b=NULL;int na=0,nb=0;
 if(c->held)return NULL;
 if(c->request(c->decoder,len,&a,&na,&b,&nb,0)||na+nb<len)return NULL;
 int n=na<len?na:len;memcpy(a,c->data+c->offset[j],n);if(n<len)memcpy(b,c->data+c->offset[j]+n,len-n);
 HwStreamData data={.data=a,.len=len,.pts=(int64_t)frame*1000000/30,.pcr=-1,.first=1,.last=1,.valid=1};
 if(c->submit(c->decoder,&data,0))return NULL;
 for(int i=0;i<8&&!c->held;i++){
  int rc=c->decode(c->decoder,0,0,0,0);if(rc<0)return NULL;
  c->held=c->picture(c->decoder,0);
  if(!c->held&&rc==5){LOG("JPEG rejected (no decoded picture), frame=%u",frame);return NULL;}
 }
 HwPicture *p=c->held;
 if(!p||p->w!=(int)w||p->h!=(int)h||p->stride!=(int)w||p->format!=6||!p->phy_y||!p->phy_uv){LOG("unexpected hardware picture");return NULL;}
 return p;
}
static int clip_return(struct jpeg_clip *c){int rc=c->retpic(c->decoder,c->held);c->held=NULL;return rc;}
static void clip_close(struct jpeg_clip *c){(void)c;clip_cleanup();}
