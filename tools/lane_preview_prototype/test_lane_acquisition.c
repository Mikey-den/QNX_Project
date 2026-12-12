#include "lane_preview.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
#define W 320
#define H 180
static unsigned char rgb[W*H*3],mask[W*H*3],overlay[W*H*3];
static lane_result_t frame(lane_preview_t *p,double t,int marks) {
 memset(rgb,0,sizeof(rgb));
 if(marks)for(int y=0;y<H;y++)for(int x=0;x<W;x++){
  unsigned char *v=rgb+3*(y*W+x);
  if(x>=55 && x<62){v[0]=v[1]=255;}
  if(x>=255 && x<262)memset(v,255,3);
 }
 lane_result_t r;assert(!lane_preview_process_at(p,rgb,W,H,0,mask,overlay,&r,t));return r;
}
int main(void) {
 lane_preview_t *p=lane_preview_create(W,H);assert(p);
 assert(!frame(p,1000,1).valid); /* Isolated marking/object pair is tentative. */
 assert(!frame(p,1100,0).valid);
 assert(!frame(p,1200,1).valid); /* A missing frame breaks initial confirmation. */
 assert(!frame(p,1300,1).valid);
 assert(frame(p,1400,1).valid);
 assert(!frame(p,1500,0).valid); /* Never coast with both boundaries absent. */
 assert(frame(p,1600,1).valid); /* Confirmed recent path reacquires promptly. */
 assert(!frame(p,2200,1).valid); /* New acquisition after >500ms gap. */
 lane_preview_destroy(p);puts("PASS: three-frame acquisition, initial streak reset, confirmed reacquisition, expiry");
 return 0;
}
