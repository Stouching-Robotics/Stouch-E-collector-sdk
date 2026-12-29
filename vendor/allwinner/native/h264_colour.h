/* Fix the pinned vendor's VUI transfer/matrix fields. Pixels are untouched.
 * The encoder emits Main-profile SPS with an existing colour description.
 * Rebuild emulation prevention bytes after replacing those three 8-bit fields.
 */
struct h264_bits {unsigned char *p;size_t bits,pos;int error;};
static unsigned h264_get(struct h264_bits *b,unsigned n){
 if(n>32||b->pos+n>b->bits){b->error=1;return 0;}unsigned v=0;
 while(n--){v=(v<<1)|((b->p[b->pos/8]>>(7-b->pos%8))&1);b->pos++;}return v;
}
static unsigned h264_ue(struct h264_bits *b){
 unsigned n=0;while(!b->error&&!h264_get(b,1)){if(++n>=31){b->error=1;return 0;}}
 unsigned x=h264_get(b,n);return ((1u<<n)-1)+x;
}
static void h264_put8(struct h264_bits *b,unsigned value){
 if(b->pos+8>b->bits){b->error=1;return;}
 for(unsigned n=0;n<8;n++,b->pos++){
  unsigned mask=1u<<(7-b->pos%8);
  b->p[b->pos/8]=(b->p[b->pos/8]&~mask)|(((value>>(7-n))&1)?mask:0);
 }
}
static size_t h264_fix_header(const unsigned char *src,size_t len,unsigned char *dst,size_t cap){
 size_t used=0,off=0;
 while(off<len){
  if(off+5>len||memcmp(src+off,"\0\0\0\1",4))return 0;
  size_t end=off+4;while(end+4<=len&&memcmp(src+end,"\0\0\0\1",4))end++;
  if(end+4>len)end=len;
  if((src[off+4]&31)!=7){if(used+end-off>cap)return 0;memcpy(dst+used,src+off,end-off);used+=end-off;off=end;continue;}
  unsigned char rbsp[1024];size_t count=0;unsigned zeros=0;
  for(size_t i=off+5;i<end;i++){
   if(zeros==2&&src[i]==3){zeros=0;continue;}
   if(count==sizeof(rbsp))return 0;
   rbsp[count++]=src[i];zeros=src[i]==0?zeros+1:0;
  }
  struct h264_bits b={.p=rbsp,.bits=count*8};
  if(h264_get(&b,8)!=77)return 0;
  h264_get(&b,16);h264_ue(&b);h264_ue(&b);
  unsigned poc=h264_ue(&b);
  if(poc==0)h264_ue(&b);
  else if(poc==1){h264_get(&b,1);h264_ue(&b);h264_ue(&b);unsigned n=h264_ue(&b);if(n>256)return 0;while(n--)h264_ue(&b);}
  else if(poc!=2)return 0;
  h264_ue(&b);h264_get(&b,1);h264_ue(&b);h264_ue(&b);
  if(!h264_get(&b,1))h264_get(&b,1);
  h264_get(&b,1);
  if(h264_get(&b,1)){for(int i=0;i<4;i++)h264_ue(&b);}
  if(!h264_get(&b,1))return 0; /* vui_parameters_present_flag */
  if(h264_get(&b,1)){if(h264_get(&b,8)==255)h264_get(&b,32);}
  if(h264_get(&b,1))h264_get(&b,1);
  if(!h264_get(&b,1))return 0; /* video_signal_type_present_flag */
  h264_get(&b,3);if(h264_get(&b,1)!=1||h264_get(&b,1)!=1)return 0;
  h264_put8(&b,5);h264_put8(&b,6);h264_put8(&b,5); /* BT.601 full range */
  if(b.error||used+5>cap)return 0;
  memcpy(dst+used,src+off,5);used+=5;zeros=0;
  for(size_t i=0;i<count;i++){
   if(zeros==2&&rbsp[i]<=3){if(used==cap)return 0;dst[used++]=3;zeros=0;}
   if(used==cap)return 0;
   dst[used++]=rbsp[i];zeros=rbsp[i]==0?zeros+1:0;
  }
  off=end;
 }
 return used;
}
