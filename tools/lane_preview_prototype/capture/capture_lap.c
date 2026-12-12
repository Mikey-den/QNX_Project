/* Track recording: writes at most one packed NV12 snapshot/second.
 * Disk I/O here can affect capture timing. Do not use for performance tests.
 * Use camera_capture.c directly for the future on-board lane process. */
#include "camera_capture.h"
#include <inttypes.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
static volatile sig_atomic_t quit;
typedef struct { const char *path; int64_t last; unsigned count,errors; unsigned char *packed; size_t capacity; } preview_t;
static void stop(int sig) { quit=sig; }
static void frame(const camera_buffer_t *b,void *arg) {
    preview_t *p=arg;
    if (b->frametimestamp-p->last<66600) return;
    p->last=b->frametimestamp;
    if (b->frametype!=CAMERA_FRAMETYPE_NV12 || !b->framebuf) { p->errors++; return; }
    camera_frame_nv12_t d=b->framedesc.nv12;
    if (!d.width || !d.height || (d.width&1) || (d.height&1) || d.stride<d.width || d.uv_offset<0 || d.uv_stride<(int64_t)d.width) { p->errors++; return; }
    /* Nearest-neighbor decimation reduces debug network traffic by 9x.
     * Keep each chroma pair aligned with its 2x2 output luminance block. */
    unsigned w=(d.width/3)&~1u,h=(d.height/3)&~1u;
    if (!w || !h) { p->errors++; return; }
    size_t bytes=(size_t)w*h*3/2;
    if (bytes>p->capacity) {
        unsigned char *next=realloc(p->packed,bytes);
        if (!next) { p->errors++; return; }
        p->packed=next; p->capacity=bytes;
    }
    for (unsigned y=0;y<h;y++) for (unsigned x=0;x<w;x++)
        p->packed[(size_t)y*w+x]=b->framebuf[(size_t)y*3*d.stride+x*3];
    for (unsigned y=0;y<h/2;y++) for (unsigned x=0;x<w/2;x++) {
        const unsigned char *src=b->framebuf+d.uv_offset+(int64_t)y*3*d.uv_stride+x*6;
        unsigned char *dst=p->packed+(size_t)w*h+(size_t)y*w+x*2;
        dst[0]=src[0]; dst[1]=src[1];
    }
    char tmp[1024]; snprintf(tmp,sizeof(tmp),"%s",p->path);
    FILE *f=fopen(tmp,"ab"); if (!f) { p->errors++; return; }
    int ok=fprintf(f,"QNXNV12 %u %u %" PRId64 " %u\n",w,h,b->frametimestamp,p->count)>0;
    if (ok) ok=fwrite(p->packed,1,bytes,f)==bytes;
    if (fclose(f)) ok=0;
    if (ok) { p->count++; if (p->count==1 || p->count%150==0) fprintf(stderr,"LAP_RECORDING frames=%u sensor_us=%" PRId64 "\n",p->count,b->frametimestamp); } else { p->errors++; quit=1; }
}
int main(int argc,char **argv) {
    if (argc!=3 || strlen(argv[2])>950) return 2;
    char *end; long seconds=strtol(argv[1],&end,10);
    if (*end || seconds<1 || seconds>3600) return 2;
    signal(SIGINT,stop); signal(SIGTERM,stop);
    preview_t p={.path=argv[2]}; camera_capture_t c;
    int e=capture_open(&c,3,frame,&p);
    if (e) { fprintf(stderr,"open=%d\n",e); capture_close(&c); return 1; }
    e=capture_start(&c);
    if (e) { fprintf(stderr,"start=%d\n",e); capture_close(&c); return 1; }
    for (long i=0;i<seconds*10 && !quit;i++) { struct timespec t={0,100000000}; nanosleep(&t,NULL); }
    e=capture_close(&c);
    free(p.packed);
    fprintf(stderr,"preview_saved=%u errors=%u signal=%d\n",p.count,p.errors,(int)quit);
    return e || p.errors || !p.count ? 1 : 0;
}
