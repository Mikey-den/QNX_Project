#include "lane_preview.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#define W 320
#define H 180
static unsigned char rgb[W*H*3],mask[W*H*3],overlay[W*H*3];
static void image(int yellow,int white,int shift) {
 memset(rgb,0,sizeof(rgb));
 for(int y=0;y<H;y++)for(int x=0;x<W;x++){
  unsigned char *v=rgb+3*(y*W+x);
  if(yellow && x>=58+shift && x<65+shift){v[0]=v[1]=255;}
  if(white && x>=254+shift && x<261+shift){v[0]=v[1]=v[2]=255;}
 }
}
static lane_result_t process(lane_preview_t *p,double t){lane_result_t r;assert(!lane_preview_process_at(p,rgb,W,H,0,mask,overlay,&r,t));return r;}
int main(void){
 lane_preview_t *p=lane_preview_create(W,H);assert(p);float q[8]={0,0,1,0,1,1,0,1};assert(!lane_preview_set_roi(p,q));
 image(0,1,0);lane_result_t r=process(p,900);assert(!r.valid);
 image(1,1,0);for(int i=0;i<3;i++){r=process(p,1000+i*100);assert(r.valid && !r.estimated);}
 /* A visible conflicting white boundary must not be hidden as occlusion. */
 image(1,0,0);for(int yy=0;yy<H;yy++)for(int xx=154;xx<161;xx++)memset(rgb+3*(yy*W+xx),255,3);
 r=process(p,1220);assert(!r.valid);
 image(1,1,0);for(int i=0;i<3;i++)assert(process(p,1230+i*5).valid);
 image(0,1,0);r=process(p,1250);assert(r.valid && r.estimated && fabsf(r.offset_normalized)<.08f);
 r=process(p,1600);assert(r.valid && r.estimated);
 r=process(p,1741);assert(!r.valid); /* History expires, not refreshed by inference. */
 image(1,1,0);for(int i=0;i<3;i++)assert(process(p,1800+i*100).valid);
 image(1,0,0);r=process(p,2050);assert(r.valid && r.estimated && fabsf(r.offset_normalized)<.08f);
 image(0,0,0);r=process(p,2100);assert(!r.valid); /* Never coast blind. */
 image(0,1,-100);r=process(p,2150);assert(!r.valid); /* Reject a different boundary. */
 image(0,1,0);assert(!lane_preview_set_roi(p,q));assert(!process(p,2200).valid);
 image(1,1,0);for(int i=0;i<3;i++)assert(process(p,2300+i*100).valid);
 image(0,1,0);assert(!process(p,2500).valid); /* Duplicate time invalidates history. */
 image(1,1,0);assert(!process(p,2400).valid);assert(!process(p,2401).valid);assert(!process(p,2402).valid);
 image(0,1,0);assert(!process(p,2600).valid);
 /* Learn perspective-dependent width rather than a fixed pixel offset. */
 lane_preview_destroy(p);p=lane_preview_create(W,H);assert(p);assert(!lane_preview_set_roi(p,q));
 for(int pass=0;pass<4;pass++){
  memset(rgb,0,sizeof(rgb));
  for(int yy=0;yy<H;yy++){
   int left=40+yy/10,right=left+100+yy/3;
   for(int xx=left;xx<left+6;xx++){unsigned char *v=rgb+3*(yy*W+xx);if(pass<3)v[0]=v[1]=255;}
   for(int xx=right;xx<right+6;xx++)memset(rgb+3*(yy*W+xx),255,3);
  }
  r=process(p,3000+pass*100);assert(r.valid);assert(r.estimated==(pass==3));
 }
 r=process(p,3700);assert(r.valid && r.estimated); /* Exactly 500ms is allowed. */
 r=process(p,3700.1);assert(!r.valid);
 assert(!process(p,NAN).valid);assert(!process(p,INFINITY).valid);
 lane_preview_destroy(p);p=lane_preview_create(W,H);assert(p);assert(!lane_preview_set_roi(p,q));
 image(1,1,0);for(int i=0;i<3;i++)assert(process(p,4000+i*100).valid);
 image(1,0,0);for(int yy=0;yy<H;yy++)for(int xx=304;xx<311;xx++)memset(rgb+3*(yy*W+xx),255,3);
 assert(!process(p,4250).valid); /* Outward white jump is also contradictory. */
 image(1,1,0);for(int i=0;i<3;i++)assert(process(p,4300+i*100).valid);
 image(0,1,0);for(int yy=0;yy<H;yy++)for(int xx=8;xx<15;xx++){unsigned char *v=rgb+3*(yy*W+xx);v[0]=v[1]=255;}
 assert(!process(p,4550).valid); /* Outward yellow jump. */
 lane_preview_destroy(p);
 puts("PASS: sliding windows, no cold single-line inference, bounded history, both colors, blind/jump/ROI/stale rejection");return 0;
}
