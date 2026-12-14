/* File-only export: does not open the camera or send robot commands. */
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <inttypes.h>
#include <dlfcn.h>
#define W 512
#define H 288
static unsigned char rgb[W*H*3];
static unsigned char clamp(int v){return v<0?0:v>255?255:(unsigned char)v;}
int main(int argc,char **argv){
 if(argc!=3)return 2;
 void *lib=dlopen("libturbojpeg.so.0",RTLD_NOW);if(!lib)return 3;
 void *(*init)(void)=(void *(*)(void))dlsym(lib,"tjInitCompress");
 int (*compress)(void *,const unsigned char *,int,int,int,int,unsigned char **,unsigned long *,int,int,int)=(int (*)(void *,const unsigned char *,int,int,int,int,unsigned char **,unsigned long *,int,int,int))dlsym(lib,"tjCompress2");
 void (*release)(unsigned char *)=(void (*)(unsigned char *))dlsym(lib,"tjFree");
 int (*destroy)(void *)=(int (*)(void *))dlsym(lib,"tjDestroy");
 if(!init || !compress || !release || !destroy)return 3;
 void *encoder=init();if(!encoder)return 3;
 FILE *f=fopen(argv[1],"rb"),*out=fopen(argv[2],"wb");if(!f || !out)return 3;
 unsigned char *nv=NULL;size_t capacity=0;char line[200];unsigned total=0;uint64_t bytes=0;int64_t first=0,last=0;
 while(fgets(line,sizeof(line),f)){
  unsigned w,h,index;int64_t stamp;
  if(sscanf(line,"QNXNV12 %u %u %" SCNd64 " %u",&w,&h,&stamp,&index)!=4 || w<32 || h<32 || w>4096 || h>4096 || (w&1) || (h&1))return 3;
  size_t n=(size_t)w*h*3/2;if(n>capacity){unsigned char *next=realloc(nv,n);if(!next)return 3;nv=next;capacity=n;}
  if(fread(nv,1,n,f)!=n)return 3;
  for(unsigned y=0;y<H;y++)for(unsigned x=0;x<W;x++){
   unsigned sx=x*w/W,sy=y*h/H;int c=nv[sy*w+sx]-16;if(c<0)c=0;
   const unsigned char *uv=nv+(size_t)w*h+(sy/2)*w+(sx&~1u);int d=uv[0]-128,e=uv[1]-128;
   unsigned char *v=rgb+3*((H-1-y)*W+W-1-x);
   v[0]=clamp((298*c+409*e+128)>>8);v[1]=clamp((298*c-100*d-208*e+128)>>8);v[2]=clamp((298*c+516*d+128)>>8);
  }
  unsigned char *jpg=NULL;unsigned long size=0;
  if(compress(encoder,rgb,W,0,H,0,&jpg,&size,2,80,0) || !jpg)return 3;
  if(fwrite(jpg,1,size,out)!=size)return 3;
  release(jpg);bytes+=size;
  if(!total)first=stamp;
  last=stamp;total++;
 }
 if(ferror(f) || fclose(out))return 3;
 fclose(f);free(nv);destroy(encoder);dlclose(lib);
 printf("{\"frames\":%u,\"width\":%d,\"height\":%d,\"bytes\":%" PRIu64 ",\"sensor_span_seconds\":%.6f,\"fps\":%.8f}\n",total,W,H,bytes,(last-first)/1e6,total>1?(total-1)*1e6/(last-first):0);
 return total?0:3;
}
