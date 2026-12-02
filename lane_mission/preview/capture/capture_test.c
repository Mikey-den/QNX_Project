#include "camera_capture.h"
#include <camera/camera_config.h>
#include <errno.h>
#include <inttypes.h>
#include <math.h>
#include <pthread.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/resource.h>
#include <time.h>
#include <unistd.h>

#define MAX_FRAMES 30000
#define MAX_SNAPSHOTS 16
typedef struct { int64_t sensor_us, arrival_ns; } frame_time_t;
typedef struct { unsigned char *pixels; size_t bytes; unsigned index, width, height; int format; } snapshot_t;
typedef struct {
    pthread_mutex_t lock;
    frame_time_t times[MAX_FRAMES];
    unsigned count, invalid, overflow, saved;
    snapshot_t images[MAX_SNAPSHOTS];
    int64_t next_snapshot_ns;
    unsigned width, height, stride; int format;
} test_state_t;
static test_state_t state = {.lock = PTHREAD_MUTEX_INITIALIZER};
static volatile sig_atomic_t interrupted;
static void on_signal(int sig) { interrupted = sig; }
static int64_t mono_ns(void) {
    struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t);
    return (int64_t)t.tv_sec * 1000000000LL + t.tv_nsec;
}
static const char *format_name(int f) {
    switch (f) {
    case CAMERA_FRAMETYPE_NV12: return "NV12";
    case CAMERA_FRAMETYPE_CBYCRY: return "CbYCrY";
    case CAMERA_FRAMETYPE_YCBYCR: return "YCbYCr";
    case CAMERA_FRAMETYPE_RGB8888: return "RGB8888";
    case CAMERA_FRAMETYPE_BGR8888: return "BGR8888";
    default: return "unsupported";
    }
}
static void consume(const camera_buffer_t *b, void *context) {
    test_state_t *s = context;
    int64_t now = mono_ns();
    pthread_mutex_lock(&s->lock);
    if (!b || !b->framebuf) { s->invalid++; goto done; }
    unsigned w=0,h=0,stride=0,bpp=2;
    switch (b->frametype) {
    case CAMERA_FRAMETYPE_NV12: w=b->framedesc.nv12.width; h=b->framedesc.nv12.height; stride=b->framedesc.nv12.stride; bpp=1; break;
    case CAMERA_FRAMETYPE_CBYCRY: w=b->framedesc.cbycry.width; h=b->framedesc.cbycry.height; stride=b->framedesc.cbycry.stride; break;
    case CAMERA_FRAMETYPE_YCBYCR: w=b->framedesc.ycbycr.width; h=b->framedesc.ycbycr.height; stride=b->framedesc.ycbycr.stride; break;
    case CAMERA_FRAMETYPE_RGB8888: w=b->framedesc.rgb8888.width; h=b->framedesc.rgb8888.height; stride=b->framedesc.rgb8888.stride; bpp=4; break;
    case CAMERA_FRAMETYPE_BGR8888: w=b->framedesc.bgr8888.width; h=b->framedesc.bgr8888.height; stride=b->framedesc.bgr8888.stride; bpp=4; break;
    default: s->invalid++; goto done;
    }
    if (!w || !h || w>8192 || h>8192 || stride<w*bpp ||
        (bpp<=2 && (w&1)) ||
        (b->frametype==CAMERA_FRAMETYPE_NV12 &&
         ((h&1) || b->framedesc.nv12.uv_offset<0 || b->framedesc.nv12.uv_stride<(int64_t)w))) {
        s->invalid++; goto done;
    }
    if (s->count && (s->width!=w || s->height!=h || s->format!=(int)b->frametype)) {
        s->invalid++; goto done;
    }
    s->width=w; s->height=h; s->stride=stride; s->format=b->frametype;
    if (s->count>=MAX_FRAMES) { s->overflow++; goto done; }
    unsigned index=s->count++;
    s->times[index]=(frame_time_t){b->frametimestamp,now};
    if (now>=s->next_snapshot_ns && s->saved<MAX_SNAPSHOTS) {
        size_t row=(size_t)w*bpp;
        size_t bytes=row*h + (b->frametype==CAMERA_FRAMETYPE_NV12 ? (size_t)w*h/2 : 0);
        snapshot_t *im=&s->images[s->saved];
        im->pixels=malloc(bytes);
        if (!im->pixels) { s->invalid++; goto done; }
        for (unsigned y=0;y<h;y++) memcpy(im->pixels+y*row,b->framebuf+(size_t)y*stride,row);
        if (b->frametype==CAMERA_FRAMETYPE_NV12) {
            for (unsigned y=0;y<h/2;y++)
                memcpy(im->pixels+row*h+(size_t)y*w,
                       b->framebuf+b->framedesc.nv12.uv_offset+(int64_t)y*b->framedesc.nv12.uv_stride,w);
        }
        im->bytes=bytes; im->index=index; im->width=w; im->height=h; im->format=b->frametype;
        s->saved++; s->next_snapshot_ns=now+5000000000LL;
    }
done:
    pthread_mutex_unlock(&s->lock);
}
static void capabilities(camera_handle_t h) {
    uint32_t n=0;
    int e=camera_get_supported_vf_resolutions(h,0,&n,NULL);
    printf("resolution_query=%d count=%u\n",e,n);
    if (!e && n && n<1024) {
        camera_res_t *r=calloc(n,sizeof(*r));
        if (r && !camera_get_supported_vf_resolutions(h,n,&n,r))
            for (unsigned i=0;i<n;i++) printf("supported_resolution=%ux%u\n",r[i].width,r[i].height);
        free(r);
    }
    n=0; e=camera_get_supported_vf_frame_types(h,0,&n,NULL);
    printf("format_query=%d count=%u\n",e,n);
    if (!e && n && n<1024) {
        camera_frametype_t *f=calloc(n,sizeof(*f));
        if (f && !camera_get_supported_vf_frame_types(h,n,&n,f)) {
            for (unsigned i=0;i<n;i++) {
                printf("supported_format=%d %s\n",f[i],format_name(f[i]));
                uint32_t nr=0; bool range=false;
                int re=camera_get_supported_vf_framerates(h,f[i],0,&nr,NULL,&range);
                if (!re && nr && nr<1024) {
                    double *rates=calloc(nr,sizeof(*rates));
                    if (rates && !camera_get_supported_vf_framerates(h,f[i],nr,&nr,rates,&range))
                        for (unsigned j=0;j<nr;j++) printf("supported_fps_current_resolution=%g format=%d range=%d\n",rates[j],f[i],range);
                    free(rates);
                } else printf("fps_query=%d count=%u\n",re,nr);
            }
        }
        free(f);
    }
}
static double cpu_seconds(struct rusage *r) {
    return r->ru_utime.tv_sec+r->ru_utime.tv_usec/1e6+r->ru_stime.tv_sec+r->ru_stime.tv_usec/1e6;
}
int main(int argc,char **argv) {
    if (argc!=4) { fprintf(stderr,"usage: %s unit seconds existing_output_directory\n",argv[0]); return 2; }
    char *end; long unit=strtol(argv[1],&end,10);
    if (*end || unit<3 || unit>=CAMERA_UNIT_NUM_UNITS) { fprintf(stderr,"physical camera unit >=3 required\n"); return 2; }
    double duration=strtod(argv[2],&end);
    if (*end || !isfinite(duration) || duration<1 || duration>60) { fprintf(stderr,"seconds must be 1..60\n"); return 2; }
    signal(SIGINT,on_signal); signal(SIGTERM,on_signal);
    setvbuf(stdout,NULL,_IOLBF,0);
    camera_capture_t camera;
    int e=capture_open(&camera,(unsigned)unit,consume,&state);
    printf("camera_open=%d unit=%ld\n",e,unit);
    if (e) { capture_close(&camera); return 1; }
    capabilities(camera.handle);
    uint32_t w=0,h=0; camera_frametype_t format=CAMERA_FRAMETYPE_UNSPECIFIED; double fps=0;
    e=camera_get_vf_property(camera.handle,CAMERA_IMGPROP_WIDTH,&w,CAMERA_IMGPROP_HEIGHT,&h,
                             CAMERA_IMGPROP_FORMAT,&format,CAMERA_IMGPROP_FRAMERATE,&fps);
    printf("properties_error=%d width=%u height=%u format=%d %s configured_fps=%.6f\n",e,w,h,format,format_name(format),fps);
    if (e) { capture_close(&camera); return 1; }
    struct rusage before,after; getrusage(RUSAGE_SELF,&before);
    int64_t started=mono_ns(),last_seen=started; unsigned previous=0; int failed=0;
    e=capture_start(&camera); printf("camera_start=%d\n",e);
    if (e) { capture_close(&camera); return 1; }
    while (!interrupted && (mono_ns()-started)/1e9<duration) {
        struct timespec pause={0,100000000}; nanosleep(&pause,NULL);
        pthread_mutex_lock(&state.lock); unsigned n=state.count; pthread_mutex_unlock(&state.lock);
        if (n!=previous) { previous=n; last_seen=mono_ns(); }
        if (mono_ns()-last_seen>3000000000LL) { fprintf(stderr,"ERROR no frames for 3 seconds\n"); failed=1; break; }
    }
    if (capture_close(&camera)) failed=1;
    int64_t stopped=mono_ns(); getrusage(RUSAGE_SELF,&after);
    char path[1024];
    snprintf(path,sizeof(path),"%s/frames.csv",argv[3]); FILE *csv=fopen(path,"w");
    if (!csv) { perror(path); failed=1; }
    if (csv) {
        fprintf(csv,"index,sensor_us,arrival_ns\n");
        for (unsigned i=0;i<state.count;i++) fprintf(csv,"%u,%" PRId64 ",%" PRId64 "\n",i,state.times[i].sensor_us,state.times[i].arrival_ns);
        if (fclose(csv)) { perror("frames.csv close"); failed=1; }
    }
    for (unsigned i=0;i<state.saved;i++) {
        snapshot_t *im=&state.images[i];
        snprintf(path,sizeof(path),"%s/frame_%06u_%ux%u_%s.raw",argv[3],im->index,im->width,im->height,format_name(im->format));
        FILE *f=fopen(path,"wb");
        if (!f) { perror(path); failed=1; }
        else { if (fwrite(im->pixels,1,im->bytes,f)!=im->bytes) { perror("image write"); failed=1; } if (fclose(f)) { perror("image close"); failed=1; } }
        free(im->pixels);
    }
    double wall=(stopped-started)/1e9,cpu=cpu_seconds(&after)-cpu_seconds(&before);
    printf("frames=%u invalid=%u overflow=%u saved=%u wall_seconds=%.9f cpu_seconds=%.9f cpu_one_core_percent=%.6f maxrss_kb=%ld signal=%d\n",
           state.count,state.invalid,state.overflow,state.saved,wall,cpu,100*cpu/wall,after.ru_maxrss,(int)interrupted);
    printf("actual_width=%u actual_height=%u actual_format=%d %s source_stride=%u\n",state.width,state.height,state.format,format_name(state.format),state.stride);
    if (state.count>1) {
        double sum=0,sumsq=0,max=0; unsigned gaps=0,nonmonotonic=0;
        for (unsigned i=1;i<state.count;i++) {
            double d=(state.times[i].sensor_us-state.times[i-1].sensor_us)/1000.0;
            sum+=d; sumsq+=d*d; if (d>max) max=d;
            if (fps>0 && d>1500/fps) gaps++;
            if (d<=0) nonmonotonic++;
        }
        double n=state.count-1,mean=sum/n;
        printf("sensor_fps=%.9f interval_mean_ms=%.9f interval_max_ms=%.9f interval_population_std_ms=%.9f gap_over_1_5_period=%u nonmonotonic=%u\n",
               sum>0 ? n*1000/sum : 0,mean,max,sqrt(fmax(0,sumsq/n-mean*mean)),gaps,nonmonotonic);
        if (nonmonotonic) failed=1;
    }
    return failed || state.count<2 || state.invalid || state.overflow ? 1 : interrupted ? 128+interrupted : 0;
}
