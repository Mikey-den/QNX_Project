#include "lane_preview.h"
#include <stdio.h>
#include <stdlib.h>
#include <time.h>
static double ms(void){struct timespec t;clock_gettime(CLOCK_MONOTONIC,&t);return t.tv_sec*1000.0+t.tv_nsec/1e6;}
int main(int argc,char **argv) {
    if(argc!=5)return 2;
    int w=atoi(argv[2]),h=atoi(argv[3]);lane_preview_t *p=lane_preview_create(w,h);if(!p)return 2;
    size_t n=(size_t)w*h*3;unsigned char *rgb=malloc(n),*mask=malloc(n),*overlay=malloc(n);
    if(!rgb||!mask||!overlay)return 2;
    FILE *f=fopen(argv[1],"rb");if(!f||fread(rgb,1,n,f)!=n)return 2;fclose(f);
    lane_result_t r;double start=ms();int e=lane_preview_process(p,rgb,w,h,0,mask,overlay,&r);double elapsed=ms()-start;
    if(e)return 1;
    char path[1024];unsigned char *images[2]={mask,overlay};const char *names[2]={"mask","overlay"};
    for(int i=0;i<2;i++) {
        snprintf(path,sizeof(path),"%s_%s.ppm",argv[4],names[i]);f=fopen(path,"wb");if(!f)return 2;
        fprintf(f,"P6\n%d %d\n255\n",w,h);if(fwrite(images[i],1,n,f)!=n)return 2;if(fclose(f))return 2;
    }
    printf("{\"valid\":%s,\"points\":%d,\"confidence\":%.4f,\"offset\":%.4f,\"process_ms\":%.3f}\n",r.valid?"true":"false",r.points,r.confidence,r.offset_normalized,elapsed);
    free(rgb);free(mask);free(overlay);lane_preview_destroy(p);return 0;
}
