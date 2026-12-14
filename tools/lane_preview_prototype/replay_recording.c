/* Offline file-only evaluation. No camera/motor/servo APIs. */
#include "lane_preview.h"
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <inttypes.h>
#include <time.h>
#define W 640
#define H 360
static unsigned char rgb[W*H*3],mask[W*H*3],overlay[W*H*3];
static unsigned char clamp(int v){return v<0?0:v>255?255:(unsigned char)v;}
static double ms(void){struct timespec t;clock_gettime(CLOCK_MONOTONIC,&t);return t.tv_sec*1000.0+t.tv_nsec/1e6;}
static void ppm(const char *prefix,unsigned index,const char *kind,const unsigned char *data){
 char path[1024];snprintf(path,sizeof(path),"%s_%06u_%s.ppm",prefix,index,kind);FILE *f=fopen(path,"wb");if(!f)exit(3);
 fprintf(f,"P6\n%d %d\n255\n",W,H);if(fwrite(data,1,W*H*3,f)!=W*H*3 || fclose(f))exit(3);
}
int main(int argc,char **argv){
 if(argc!=4 && argc!=5)return 2;
 FILE *f=fopen(argv[1],"rb"),*csv=fopen(argv[2],"w");if(!f||!csv)return 2;
 lane_preview_t *p=lane_preview_create(W,H);if(!p)return 2;
 if(argc==5){
  float q[8];FILE *roi=fopen(argv[4],"r");if(!roi)return 2;
  int count=fscanf(roi,"%f %f %f %f %f %f %f %f",q,q+1,q+2,q+3,q+4,q+5,q+6,q+7);fclose(roi);
  if(count!=8 || lane_preview_set_roi(p,q))return 2;
 }

 unsigned total=0,valid=0,run=0,maxrun=0,transitions=0;int previous=0,previous_estimated=0;unsigned estimated=0;double elapsed=0,max_history_age=0;
 unsigned char *nv=NULL;size_t capacity=0;char line[200];int64_t first=0,last=0;
 fprintf(csv,"index,sensor_us,valid,points,confidence,offset,process_ms,estimated,observed_pairs,history_age_ms,yellow_points,white_points\n");
 while(fgets(line,sizeof(line),f)){
  unsigned w,h,index;int64_t stamp;
  if(sscanf(line,"QNXNV12 %u %u %" SCNd64 " %u",&w,&h,&stamp,&index)!=4 || w<32 || h<32 || w>4096 || h>4096 || (w&1) || (h&1))return 3;
  size_t n=(size_t)w*h*3/2;if(n>capacity){unsigned char *q=realloc(nv,n);if(!q)return 3;nv=q;capacity=n;}
  if(fread(nv,1,n,f)!=n)return 3;
  for(unsigned y=0;y<H;y++)for(unsigned x=0;x<W;x++){
   unsigned sx=x*w/W,sy=y*h/H;int c=nv[sy*w+sx]-16;if(c<0)c=0;
   const unsigned char *uv=nv+(size_t)w*h+(sy/2)*w+(sx&~1u);int d=uv[0]-128,e=uv[1]-128;
   unsigned char *o=rgb+3*((H-1-y)*W+W-1-x);
   o[0]=clamp((298*c+409*e+128)>>8);o[1]=clamp((298*c-100*d-208*e+128)>>8);o[2]=clamp((298*c+516*d+128)>>8);
  }
  lane_result_t r;double start=ms();if(lane_preview_process_at(p,rgb,W,H,0,mask,overlay,&r,stamp/1000.0))return 3;double dt=ms()-start;elapsed+=dt;
  fprintf(csv,"%u,%" PRId64 ",%d,%d,%.4f,%.4f,%.3f,%d,%d,%.1f,%d,%d\n",index,stamp,r.valid,r.points,r.confidence,r.offset_normalized,dt,r.estimated,r.observed_pairs,r.history_age_ms,r.yellow_points,r.white_points);
  if(!total)first=stamp;
  last=stamp;total++;valid+=r.valid;estimated+=r.valid && r.estimated;
  if(r.history_age_ms>max_history_age)max_history_age=r.history_age_ms;
  if(!r.valid){run++;if(run>maxrun)maxrun=run;if(previous)transitions++;}else run=0;
  previous=r.valid;
  if((r.valid && r.estimated && !previous_estimated) || index%150==0 || index==301 || index==747 || index==577 || index==962 || index==1251 || index==1495){ppm(argv[3],index,"raw",rgb);ppm(argv[3],index,"overlay",overlay);}
  previous_estimated=r.valid && r.estimated;
 }
 fclose(f);if(fclose(csv))return 3;free(nv);lane_preview_destroy(p);
 printf("{\"frames\":%u,\"valid_frames\":%u,\"invalid_frames\":%u,\"longest_invalid_run\":%u,\"valid_to_invalid\":%u,\"recorded_seconds\":%.3f,\"avg_process_ms\":%.3f,\"estimated_frames\":%u,\"max_history_age_ms\":%.1f}\n",total,valid,total-valid,maxrun,transitions,(last-first)/1e6,total?elapsed/total:0,estimated,max_history_age);
 return total?0:3;
}
