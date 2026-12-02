#include "lane_preview.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#define W 320
#define H 180
static unsigned char rgb[W*H*3],mask[W*H*3],overlay[W*H*3];
static void stripe(int x,int width,int yellow) {
    for(int y=0;y<H;y++) for(int xx=x;xx<x+width;xx++) {
        unsigned char *p=rgb+3*(y*W+xx);p[0]=255;p[1]=255;p[2]=yellow?0:255;
    }
}
int main(void) {
    unsigned char hsv[3];
    lane_rgb_hsv(255,255,0,hsv);assert(hsv[0]==30 && hsv[1]==255 && hsv[2]==255);
    lane_rgb_hsv(255,255,255,hsv);assert(hsv[1]==0 && hsv[2]==255);
    lane_rgb_hsv(0,0,255,hsv);assert(hsv[0]==120);
    lane_preview_t *p=lane_preview_create(W,H);assert(p);
    float initial_x,initial_y;
    assert(!lane_preview_source_point(p,0,0,&initial_x,&initial_y));
    assert(fabsf(initial_x)<.01f && fabsf(initial_y)<.01f);
    assert(!lane_preview_source_point(p,W-1,H-1,&initial_x,&initial_y));
    assert(fabsf(initial_x-(W-1))<.01f && fabsf(initial_y-(H-1))<.01f);
    float corners[8]={0,0,1,0,1,1,0,1};
    assert(lane_preview_set_roi(p,corners)==0);
    float x,y;assert(lane_preview_source_point(p,0,0,&x,&y)==0);assert(fabsf(x)<.01f && fabsf(y)<.01f);
    assert(lane_preview_source_point(p,W-1,H-1,&x,&y)==0);assert(fabsf(x-(W-1))<.01f && fabsf(y-(H-1))<.01f);
    float invalid[8]={0,0,0,0,0,0,0,0};assert(lane_preview_set_roi(p,invalid)!=0);
    lane_result_t r;
    assert(lane_preview_process(p,rgb,W,H,0,mask,overlay,&r)==0);assert(!r.valid && r.points==0);
    stripe(58,7,1);
    lane_preview_process(p,rgb,W,H,0,mask,overlay,&r);assert(!r.valid);
    stripe(254,7,0);
    for(int i=0;i<3;i++)lane_preview_process(p,rgb,W,H,0,mask,overlay,&r);
    assert(r.valid && r.points>=8);assert(fabsf(r.offset_normalized)<.08f);
    memset(rgb,0,sizeof(rgb));stripe(58,7,0);stripe(254,7,1);
    lane_preview_process(p,rgb,W,H,0,mask,overlay,&r);assert(!r.valid);
    assert(!lane_preview_set_roi(p,corners));
    for(int i=0;i<3;i++){lane_preview_process(p,rgb,W,H,0,mask,overlay,&r);}
    assert(r.valid && fabsf(r.offset_normalized)<.08f);
    memset(rgb,0,sizeof(rgb));stripe(58,7,1);stripe(170,100,0);
    lane_preview_process(p,rgb,W,H,0,mask,overlay,&r);assert(!r.valid);
    memset(rgb,0,sizeof(rgb));lane_preview_process(p,rgb,W,H,0,mask,overlay,&r);assert(!r.valid && r.points==0);
    /* A bright tiled floor with a yellow object is not the black track. */
    memset(rgb,255,sizeof(rgb));
    for(int x=0;x<W;x+=32)for(int y=0;y<H;y++)for(int dx=0;dx<3;dx++)
        memset(rgb+3*(y*W+x+dx),0,3);
    stripe(58,7,1);
    lane_preview_process(p,rgb,W,H,0,mask,overlay,&r);assert(!r.valid);
    /* BEV reference quadrilateral must fill the rectangular output. */
    float quad[8]={.35f,.24f,.70f,.24f,.99f,1,.01f,1};
    assert(lane_preview_set_roi(p,quad)==0);
    const int dst[4][2]={{0,0},{W-1,0},{W-1,H-1},{0,H-1}};
    for(int i=0;i<4;i++) {
        assert(lane_preview_source_point(p,dst[i][0],dst[i][1],&x,&y)==0);
        assert(fabsf(x-quad[i*2]*(W-1))<.01f);
        assert(fabsf(y-quad[i*2+1]*(H-1))<.01f);
    }
    memset(rgb,127,sizeof(rgb));
    lane_preview_process(p,rgb,W,H,0,mask,overlay,&r);
    for(int i=0;i<W*H*3;i++)assert(overlay[i]==127);
    lane_preview_destroy(p);
    memset(mask,255,sizeof(mask));memset(overlay,255,sizeof(overlay));r.valid=1;r.points=10;
    assert(lane_preview_process(NULL,rgb,W,H,0,mask,overlay,&r)==-1);
    assert(!r.valid && r.points==0 && mask[0]==0 && overlay[sizeof(overlay)-1]==0);
    puts("PASS: HSV, ROI geometry, missing boundaries, center, color order, wide markings, stale/failure clearing");
    return 0;
}
