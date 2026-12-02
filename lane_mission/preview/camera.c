/*
 * camera.c - QNX Camera API 뷰파인더 콜백 -> 축소 RGB -> JPEG(turbojpeg) -> WebSocket
 *
 *  - 카메라 관련 실패는 전부 여기서 흡수: 실패해도 camera_ok=false 만 보고하고
 *    5초마다 다시 열어 본다. (다른 기능에는 영향 없음)
 *  - JPEG: 파이에 /usr/lib/libturbojpeg.so.0 은 있지만 헤더가 없어서 dlopen 으로 사용.
 *    없으면 축소 RGB 원본을 그대로 보낸다 (브라우저 canvas 가 둘 다 처리).
 *  - camera_example3_viewfinder 등 다른 프로세스가 카메라를 잡고 있으면 camera_open 이
 *    CAMERA_EBUSY 로 실패한다 -> 그 프로세스를 먼저 종료할 것.
 *  - NO_CAMERA 로 빌드하면 (파이에 camera 헤더가 없을 때) 이 모듈은 "비활성"만 보고.
 *
 * WebSocket 바이너리 프레임 형식 (little-endian)
 *   [0]   type  1 = JPEG, 2 = RGB888
 *   [1]   0
 *   [2:3] width
 *   [4:5] height
 *   [6:7] 0
 *   [8..] payload
 */
#include <dlfcn.h>
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#include "robot.h"
#include "lane_preview.h"

/* ---- 설정 ------------------------------------------------------------------- */
/* 카메라 유닛 = /etc/config/sensor/sensor_rpi5.conf 의 SENSOR_UNIT_n = /dev/sensor/cameraN
 *   1 : simulator_camera (컬러바 테스트 패턴!)
 *   2 : file_camera (동영상 재생)
 *   3 : IMX708 on /dev/i2c6  = CAM/DISP0 포트   <- 기본값
 *   4 : IMX708 on /dev/i2c4  = CAM/DISP1 포트
 *   5 : USB 카메라
 * 이 QNX 이미지의 CSI 카메라 드라이버는 IMX708(Camera Module 3)뿐이다.
 * 2026-11-25 확인: CAM/DISP0 에 꽂힌 카메라는 OV5647(칩 ID 0x5647) -> 드라이버 없음 -> 유닛 3 이 생성되지 않음.
 * 실행 옵션 -u N 으로 바꿀 수 있음. */
#define CAM_DEFAULT_UNIT 3
#define CAM_OUT_W      640        /* 전송 폭 (높이는 원본 비율로) */
#define CAM_MAX_H      360
#define CAM_FPS         10        /* 전송 최대 fps */
#define CAM_JPEG_Q      78
#define CAM_SEND_W     384        /* display only; HSV/BEV still use 640x360 */
#define CAM_SWAP_RB      0        /* 색이 파랑/빨강 뒤바뀌어 보이면 1 */
#define CAM_RETRY_MS  5000
#define HDR_SIZE         8

static pthread_mutex_t lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t  cond;
static camera_status_t st;
static volatile int    quit;
static pthread_t       cam_thread;
static int             cam_unit = CAM_DEFAULT_UNIT;
static float vision_roi[8] = {0,.24f,1,.24f,1,1,0,1};
static unsigned vision_revision = 1;
int camera_set_vision_roi(const float corners[8]) {
    if(lane_preview_roi_valid(corners)) return -1;
    pthread_mutex_lock(&lock);
    memcpy(vision_roi,corners,sizeof(vision_roi));vision_revision++;
    st.vision_valid=0;st.vision_frame_ms=0;
    pthread_mutex_unlock(&lock);return 0;
}

#ifdef NO_CAMERA

int camera_init(int enable, int unit)
{
    (void)enable;
    memset(&st, 0, sizeof(st));
    st.unit = unit > 0 ? unit : CAM_DEFAULT_UNIT;
    snprintf(st.err, sizeof(st.err), "NO_CAMERA 빌드 (camera 헤더 없음)");
    return 0;
}

#else  /* ------------------------------------------------------------------- */

#include <camera/camera_api.h>

/* ---- turbojpeg (dlopen) --------------------------------------------------- */
typedef void *tjhandle;
#define TJPF_RGB   0
#define TJSAMP_420 2
static struct {
    void    *lib;
    tjhandle h;
    tjhandle (*init)(void);
    int      (*compress2)(tjhandle, const unsigned char *, int, int, int, int,
                          unsigned char **, unsigned long *, int, int, int);
    void     (*free_)(unsigned char *);
} tj;

static void tj_load(void)
{
    const char *names[] = { "libturbojpeg.so.0", "libturbojpeg.so", NULL };
    for (int i = 0; names[i] && !tj.lib; i++)
        tj.lib = dlopen(names[i], RTLD_NOW);
    if (!tj.lib)
        return;
    tj.init      = (tjhandle (*)(void))dlsym(tj.lib, "tjInitCompress");
    tj.compress2 = (int (*)(tjhandle, const unsigned char *, int, int, int, int,
                            unsigned char **, unsigned long *, int, int, int))
                   dlsym(tj.lib, "tjCompress2");
    tj.free_     = (void (*)(unsigned char *))dlsym(tj.lib, "tjFree");
    if (tj.init && tj.compress2 && tj.free_)
        tj.h = tj.init();
    if (!tj.h)
        fprintf(stderr, "[camera] turbojpeg 로드 실패 -> RGB 원본 전송\n");
}

/* ---- 콜백 <-> 인코더 공유 버퍼 ------------------------------------------- */
static unsigned char frame[HDR_SIZE + CAM_OUT_W * CAM_MAX_H * 3];
static int    frame_w, frame_h, frame_new;
static double last_cb_ms, last_frame_ms, fps_ema;
static int    unsupported_type = -1;

static inline unsigned char clamp8(int v) { return v < 0 ? 0 : v > 255 ? 255 : (unsigned char)v; }

static inline void yuv2rgb(int y, int u, int v, unsigned char *o)
{
    int c = y - 16, d = u - 128, e = v - 128;
    if (c < 0) c = 0;
    int r = (298 * c + 409 * e + 128) >> 8;
    int g = (298 * c - 100 * d - 208 * e + 128) >> 8;
    int b = (298 * c + 516 * d + 128) >> 8;
#if CAM_SWAP_RB
    o[0] = clamp8(b); o[1] = clamp8(g); o[2] = clamp8(r);
#else
    o[0] = clamp8(r); o[1] = clamp8(g); o[2] = clamp8(b);
#endif
}

static inline void put_rgb(unsigned char *o, int r, int g, int b)
{
#if CAM_SWAP_RB
    o[0] = (unsigned char)b; o[1] = (unsigned char)g; o[2] = (unsigned char)r;
#else
    o[0] = (unsigned char)r; o[1] = (unsigned char)g; o[2] = (unsigned char)b;
#endif
}

/* 최근접 축소 + RGB888 변환. 지원 안 하는 형식이면 -1 */
static int convert(const camera_buffer_t *b, unsigned char *dst, int *ow, int *oh)
{
    const uint8_t *src = b->framebuf;
    int sw, sh, stride;

    switch (b->frametype) {
    case CAMERA_FRAMETYPE_NV12:
        sw = b->framedesc.nv12.width; sh = b->framedesc.nv12.height;
        stride = b->framedesc.nv12.stride; break;
    case CAMERA_FRAMETYPE_RGB8888:
    case CAMERA_FRAMETYPE_BGR8888:
        sw = b->framedesc.rgb8888.width; sh = b->framedesc.rgb8888.height;
        stride = b->framedesc.rgb8888.stride; break;
    case CAMERA_FRAMETYPE_RGB888:
        sw = b->framedesc.rgb888.width; sh = b->framedesc.rgb888.height;
        stride = b->framedesc.rgb888.stride; break;
    case CAMERA_FRAMETYPE_YCBYCR:
    case CAMERA_FRAMETYPE_YCRYCB:
        sw = b->framedesc.ycbycr.width; sh = b->framedesc.ycbycr.height;
        stride = b->framedesc.ycbycr.stride; break;
    case CAMERA_FRAMETYPE_CBYCRY:
        sw = b->framedesc.cbycry.width; sh = b->framedesc.cbycry.height;
        stride = b->framedesc.cbycry.stride; break;
    default:
        return -1;
    }
    if (sw <= 0 || sh <= 0 || !src)
        return -1;

    int w = sw < CAM_OUT_W ? sw : CAM_OUT_W;
    int h = sh * w / sw;
    if (h > CAM_MAX_H) h = CAM_MAX_H;
    if (h < 1) h = 1;

    pthread_mutex_lock(&lock);
    st.src_w = sw; st.src_h = sh; st.src_type = b->frametype;
    pthread_mutex_unlock(&lock);

    for (int oy = 0; oy < h; oy++) {
        int sy = oy * sh / h;
        const uint8_t *row = src + (size_t)sy * stride;
        unsigned char *o = dst + (size_t)oy * w * 3;
        for (int ox = 0; ox < w; ox++, o += 3) {
            int sx = ox * sw / w;
            switch (b->frametype) {
            case CAMERA_FRAMETYPE_NV12: {
                const uint8_t *uv = src + b->framedesc.nv12.uv_offset +
                                    (size_t)(sy / 2) * b->framedesc.nv12.uv_stride +
                                    (sx & ~1);
                yuv2rgb(row[sx], uv[0], uv[1], o);
                break;
            }
            case CAMERA_FRAMETYPE_RGB8888: {     /* 메모리 순서 B,G,R,A (ARGB LE) */
                const uint8_t *p = row + sx * 4;
                put_rgb(o, p[2], p[1], p[0]);
                break;
            }
            case CAMERA_FRAMETYPE_BGR8888: {     /* 메모리 순서 R,G,B,A 로 가정 */
                const uint8_t *p = row + sx * 4;
                put_rgb(o, p[0], p[1], p[2]);
                break;
            }
            case CAMERA_FRAMETYPE_RGB888: {
                const uint8_t *p = row + sx * 3;
                put_rgb(o, p[0], p[1], p[2]);
                break;
            }
            case CAMERA_FRAMETYPE_YCBYCR: {      /* Y0 Cb Y1 Cr */
                const uint8_t *p = row + (sx & ~1) * 2;
                yuv2rgb(p[(sx & 1) ? 2 : 0], p[1], p[3], o);
                break;
            }
            case CAMERA_FRAMETYPE_YCRYCB: {      /* Y0 Cr Y1 Cb */
                const uint8_t *p = row + (sx & ~1) * 2;
                yuv2rgb(p[(sx & 1) ? 2 : 0], p[3], p[1], o);
                break;
            }
            case CAMERA_FRAMETYPE_CBYCRY: {      /* Cb Y0 Cr Y1 (8bit) */
                const uint8_t *p = row + (sx & ~1) * 2;
                yuv2rgb(p[(sx & 1) ? 3 : 1], p[0], p[2], o);
                break;
            }
            default:
                break;
            }
        }
    }
    *ow = w; *oh = h;
    return 0;
}

/* 카메라 라이브러리 스레드에서 호출됨 - 빨리 리턴해야 함 */
static void vf_callback(camera_handle_t h, camera_buffer_t *buf, void *arg)
{
    (void)h; (void)arg;
    double t = now_ms();
    if (t - last_cb_ms < 1000.0 / CAM_FPS - 5)
        return;   /* fps 제한 */
    last_cb_ms = t;

    static unsigned char tmp[CAM_OUT_W * CAM_MAX_H * 3];
    int w, hh;
    if (convert(buf, tmp, &w, &hh) != 0) {
        unsupported_type = buf->frametype;
        return;
    }
    pthread_mutex_lock(&lock);
    memcpy(frame + HDR_SIZE, tmp, (size_t)w * hh * 3);
    frame_w = w; frame_h = hh; frame_new = 1;
    if (last_frame_ms > 0) {
        double f = 1000.0 / (t - last_frame_ms);
        fps_ema = fps_ema <= 0 ? f : fps_ema * 0.8 + f * 0.2;
    }
    last_frame_ms = t;
    pthread_cond_signal(&cond);
    pthread_mutex_unlock(&lock);
}

static void status_callback(camera_handle_t h, camera_devstatus_t s,
                            uint16_t extra, void *arg)
{
    (void)h; (void)extra; (void)arg;
    if (s == CAMERA_STATUS_DISCONNECTED) {
        pthread_mutex_lock(&lock);
        snprintf(st.err, sizeof(st.err), "카메라 연결 끊김");
        pthread_mutex_unlock(&lock);
    }
}

static void set_err(const char *what, int rc)
{
    pthread_mutex_lock(&lock);
    snprintf(st.err, sizeof(st.err), "유닛 %d %s 실패: %s (%d)", cam_unit, what,
             strerror(rc), rc);
    st.opened = 0;
    pthread_mutex_unlock(&lock);
    fprintf(stderr, "[camera] %s\n", st.err);
}

static int camera_try_start(camera_handle_t *out)
{
    camera_handle_t h = CAMERA_HANDLE_INVALID;
    camera_unit_t unit = (camera_unit_t)(CAMERA_UNIT_1 + cam_unit - 1);
    char node[32];
    snprintf(node, sizeof(node), "/dev/sensor/camera%d", cam_unit);
    if (access(node, F_OK) != 0) {
        pthread_mutex_lock(&lock);
        snprintf(st.err, sizeof(st.err), "%.24s 없음 - 센서 서비스가 이 카메라를 인식하지 못함", node);
        st.opened = 0;
        pthread_mutex_unlock(&lock);
        return -1;
    }
    int rc = camera_open(unit, CAMERA_MODE_RW, &h);
    if (rc != CAMERA_EOK)
        rc = camera_open(unit, CAMERA_MODE_RO, &h);
    if (rc != CAMERA_EOK) { set_err("camera_open", rc); return -1; }

    /* 화면(Screen) 창은 만들지 않음 - 파이에 모니터 없음 */
    rc = camera_set_vf_property(h, CAMERA_IMGPROP_CREATEWINDOW, 0);
    if (rc != CAMERA_EOK)
        fprintf(stderr, "[camera] CREATEWINDOW=0 설정 실패(%d) - 계속 진행\n", rc);

    rc = camera_start_viewfinder(h, vf_callback, status_callback, NULL);
    if (rc != CAMERA_EOK) {
        set_err("camera_start_viewfinder", rc);
        camera_close(h);
        return -1;
    }
    pthread_mutex_lock(&lock);
    st.opened = 1;
    st.err[0] = 0;
    pthread_mutex_unlock(&lock);
    fprintf(stderr, "[camera] viewfinder 시작\n");
    *out = h;
    return 0;
}

/* Three view IDs: 0=raw, 1=BEV HSV mask, 2=BEV center overlay.
 * Header 6=sequence modulo 256, 7=valid flag (bit 7) and paired point count. */
static void send_view(const unsigned char *rgb,int w,int h,unsigned char view,unsigned char sequence,unsigned char flags) {
    static unsigned char resized[CAM_SEND_W*CAM_MAX_H*3];
    if(w>CAM_SEND_W) {
        int height=h*CAM_SEND_W/w;
        for(int y=0;y<height;y++)for(int x=0;x<CAM_SEND_W;x++)
            memcpy(resized+3*(y*CAM_SEND_W+x),rgb+3*((y*h/height)*w+x*w/CAM_SEND_W),3);
        rgb=resized;w=CAM_SEND_W;h=height;
    }
    unsigned char *jpg=NULL;unsigned long bytes=0;
    int jpeg=tj.h && tj.compress2(tj.h,rgb,w,0,h,TJPF_RGB,&jpg,&bytes,TJSAMP_420,CAM_JPEG_Q,0)==0 && jpg;
    size_t length=jpeg?bytes:(size_t)w*h*3;
    unsigned char *out=malloc(HDR_SIZE+length);
    if(out) {
        memset(out,0,HDR_SIZE);out[0]=jpeg?1:2;out[1]=view;
        out[2]=w&255;out[3]=w>>8;out[4]=h&255;out[5]=h>>8;out[6]=sequence;out[7]=flags;
        memcpy(out+HDR_SIZE,jpeg?jpg:rgb,length);web_broadcast_binary(out,(int)(HDR_SIZE+length));free(out);
    }
    if(jpg)tj.free_(jpg);
}

static void *camera_main(void *arg)
{
    (void)arg;
    camera_handle_t h = CAMERA_HANDLE_INVALID;
    double next_try = 0;
    lane_preview_t *pipeline=NULL;int pipeline_w=0,pipeline_h=0;
    unsigned applied_revision=0;unsigned char sequence=0;
    static unsigned char mask_rgb[CAM_OUT_W*CAM_MAX_H*3],overlay_rgb[CAM_OUT_W*CAM_MAX_H*3];

    tj_load();
    pthread_mutex_lock(&lock);
    st.jpeg = tj.h != NULL;
    pthread_mutex_unlock(&lock);

    while (!quit) {
        if (h == CAMERA_HANDLE_INVALID) {
            if (now_ms() >= next_try && camera_try_start(&h) != 0) {
                h = CAMERA_HANDLE_INVALID;
                next_try = now_ms() + CAM_RETRY_MS;
            }
            if (h == CAMERA_HANDLE_INVALID) { usleep(200000); continue; }
        }

        /* 새 프레임 기다림 */
        pthread_mutex_lock(&lock);
        if (!frame_new) {
            struct timespec ts;
            ts_after_ms(&ts, 500);
            pthread_cond_timedwait(&cond, &lock, &ts);
        }
        if (unsupported_type >= 0 && !frame_new)
            snprintf(st.err, sizeof(st.err), "지원 안 하는 프레임 형식 %d", unsupported_type);
        int have = frame_new;
        int w = frame_w, hh = frame_h;
        double selected_frame_ms=last_frame_ms;
        static unsigned char pkt[HDR_SIZE + CAM_OUT_W * CAM_MAX_H * 3];
        if (have) {
            memcpy(pkt, frame, HDR_SIZE + (size_t)w * hh * 3);
            frame_new = 0;
        }
        /* 2초 넘게 프레임이 없으면 다시 열기 */
        int stale = last_frame_ms > 0 && now_ms() - last_frame_ms > 2000 && st.opened;
        pthread_mutex_unlock(&lock);

        if (stale && now_ms() - last_frame_ms > 5000) {
            fprintf(stderr, "[camera] 5초간 프레임 없음 - 다시 시작\n");
            camera_stop_viewfinder(h);
            camera_close(h);
            h = CAMERA_HANDLE_INVALID;
            pthread_mutex_lock(&lock);
            last_frame_ms = 0;
            st.opened = 0;
            snprintf(st.err, sizeof(st.err), "프레임 없음 - 재시작 중");
            pthread_mutex_unlock(&lock);
            continue;
        }
        if (!have || web_client_count() == 0)
            continue;

        if(!pipeline || pipeline_w!=w || pipeline_h!=hh) {
            lane_preview_destroy(pipeline);pipeline=lane_preview_create(w,hh);
            pipeline_w=w;pipeline_h=hh;applied_revision=0;
        }
        float corners[8];unsigned revision;
        pthread_mutex_lock(&lock);memcpy(corners,vision_roi,sizeof(corners));revision=vision_revision;pthread_mutex_unlock(&lock);
        if(pipeline && revision!=applied_revision) {
            if(lane_preview_set_roi(pipeline,corners)==0)applied_revision=revision;
        }
        lane_result_t result={0};double before=now_ms();
        int processed=lane_preview_process_at(pipeline,pkt+HDR_SIZE,w,hh,1,mask_rgb,overlay_rgb,&result,selected_frame_ms)==0;
        double elapsed=now_ms()-before;
        pthread_mutex_lock(&lock);
        st.vision_valid=processed && result.valid && revision==vision_revision;
        st.vision_estimated=result.estimated;st.vision_observed_pairs=result.observed_pairs;st.vision_history_age_ms=result.history_age_ms;st.vision_points=result.points;
        st.vision_confidence=result.confidence;st.vision_offset=result.offset_normalized;st.vision_ms=elapsed;st.vision_frame_ms=revision==vision_revision?selected_frame_ms:0;
        pthread_mutex_unlock(&lock);
        unsigned char flags=(unsigned char)((result.valid?128:0)|(result.estimated?64:0)|(result.points>63?63:result.points));
        sequence++;
        send_view(pkt+HDR_SIZE,w,hh,0,sequence,flags);
        /* Even when vision is unavailable, send empty processed views so that
         * the synchronized browser group can still display the raw camera. */
        send_view(mask_rgb,w,hh,1,sequence,flags);
        send_view(overlay_rgb,w,hh,2,sequence,flags);
        pthread_mutex_lock(&lock);
        st.width = w>CAM_SEND_W?CAM_SEND_W:w; st.height = hh*st.width/w;
        pthread_mutex_unlock(&lock);
    }

    if (h != CAMERA_HANDLE_INVALID) {
        camera_stop_viewfinder(h);
        camera_close(h);
    }
    lane_preview_destroy(pipeline);
    return NULL;
}

int camera_init(int enable, int unit)
{
    memset(&st, 0, sizeof(st));
    cond_init_mono(&cond);
    if (unit > 0)
        cam_unit = unit;
    st.unit = cam_unit;
    if (!enable) {
        snprintf(st.err, sizeof(st.err), "카메라 비활성 (-c 옵션)");
        return 0;
    }
    snprintf(st.err, sizeof(st.err), "시작 중");
    return start_thread(&cam_thread, PRIO_CAMERA, camera_main, NULL, "camera");
}

#endif /* NO_CAMERA */

void camera_get_status(camera_status_t *out)
{
    pthread_mutex_lock(&lock);
    *out = st;
    memcpy(out->vision_roi,vision_roi,sizeof(vision_roi));
#ifndef NO_CAMERA
    out->ok  = last_frame_ms > 0 && now_ms() - last_frame_ms < 2000;
    out->fps = out->ok ? fps_ema : 0;
#endif
    pthread_mutex_unlock(&lock);
}

void camera_shutdown(void)
{
    quit = 1;
#ifndef NO_CAMERA
    pthread_mutex_lock(&lock);
    pthread_cond_signal(&cond);
    pthread_mutex_unlock(&lock);
#endif
}
