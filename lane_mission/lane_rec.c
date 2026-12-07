/*
 * lane_rec.c - 주행 영상 저장
 *
 *   lane_mission 이 처리한 카메라 프레임(640x360 RGB)을 정해진 간격(-R fps)마다 복사해 두면,
 *   낮은 우선순위(RB_PRIO_LANE_REC) 스레드가 JPEG 로 바꿔 "프레임번호.jpg" 로 쓴다.
 *   파일 이름이 lane.csv 의 frame 열과 같아서, PC 에서 tools/replay/overlay_video.py 로
 *   인식 결과(노란선·흰선·목표 경로·조향)를 겹친 영상을 만들 수 있다.
 *
 *   - 차선 처리 스레드는 복사(약 0.7MB memcpy)만 하고 바로 돌아간다. 저장 스레드가 아직 바쁘면 그 프레임은 건너뜀.
 *   - JPEG 은 turbojpeg 를 dlopen 으로 사용 (파이에 라이브러리만 있고 헤더가 없음, 대시보드와 같은 방식).
 *     없으면 저장하지 않는다 (주행에는 영향 없음).
 */
#include <dlfcn.h>
#include <sys/stat.h>
#include "rb_ipc.h"
#include "lane_rec.h"

typedef void *tjhandle;
#define TJPF_RGB   0
#define TJSAMP_420 2
#define REC_JPEG_Q 80

static struct {
    void    *lib;
    tjhandle h;
    tjhandle (*init)(void);
    int      (*compress2)(tjhandle, const unsigned char *, int, int, int, int,
                          unsigned char **, unsigned long *, int, int, int);
    void     (*free_)(unsigned char *);
} tj;

static pthread_mutex_t lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t  cond = PTHREAD_COND_INITIALIZER;
static pthread_t       thr;
static int      running, full, stop_req;
static uint8_t *buf;                 /* 저장 대기 프레임 1장 */
static int      bw, bh, bstride;
static uint32_t bframe;
static uint64_t period_ns, last_ns;
static unsigned saved, skipped, failed;
static char     dir[256];

static int tj_load(void)
{
    const char *names[] = { "libturbojpeg.so.0", "libturbojpeg.so", NULL };
    for (int i = 0; names[i] && !tj.lib; i++)
        tj.lib = dlopen(names[i], RTLD_NOW);
    if (!tj.lib)
        return -1;
    tj.init      = (tjhandle (*)(void))dlsym(tj.lib, "tjInitCompress");
    tj.compress2 = (int (*)(tjhandle, const unsigned char *, int, int, int, int,
                            unsigned char **, unsigned long *, int, int, int))
                   dlsym(tj.lib, "tjCompress2");
    tj.free_     = (void (*)(unsigned char *))dlsym(tj.lib, "tjFree");
    if (tj.init && tj.compress2 && tj.free_)
        tj.h = tj.init();
    return tj.h ? 0 : -1;
}

static void write_one(void)
{
    unsigned char *jpg = NULL;
    unsigned long jlen = 0;
    if (tj.compress2(tj.h, buf, bw, bstride, bh, TJPF_RGB, &jpg, &jlen, TJSAMP_420, REC_JPEG_Q, 0) == 0 && jpg) {
        char path[300];
        snprintf(path, sizeof(path), "%s/%06u.jpg", dir, bframe);
        FILE *f = fopen(path, "wb");
        if (f && fwrite(jpg, 1, jlen, f) == jlen) saved++; else failed++;
        if (f) fclose(f);
    } else {
        failed++;
    }
    if (jpg) tj.free_(jpg);
}

static void *rec_main(void *arg)
{
    (void)arg;
    pthread_mutex_lock(&lock);
    for (;;) {
        while (!full && !stop_req)
            pthread_cond_wait(&cond, &lock);
        if (!full && stop_req)
            break;
        pthread_mutex_unlock(&lock);
        write_one();                      /* buf 는 full 인 동안 offer 가 건드리지 않음 */
        pthread_mutex_lock(&lock);
        full = 0;
    }
    pthread_mutex_unlock(&lock);
    return NULL;
}

int lane_rec_start(const char *d, int fps)
{
    if (!d || !*d || fps <= 0)
        return -1;
    snprintf(dir, sizeof(dir), "%s", d);
    mkdir(dir, 0755);
    if (tj_load() != 0) {
        fprintf(stderr, "[lane] 영상 저장 안 함: turbojpeg 없음\n");
        return -1;
    }
    buf = malloc(RB_CAM_MAX_BYTES);
    if (!buf)
        return -1;
    period_ns = 1000000000ULL / (uint64_t)fps;
    if (rb_thread_start(&thr, RB_PRIO_LANE_REC, rec_main, NULL, "rec") != 0) {
        free(buf); buf = NULL;
        return -1;
    }
    running = 1;
    fprintf(stderr, "[lane] 영상 저장: %s (초당 %d장, JPEG)\n", dir, fps);
    return 0;
}

void lane_rec_offer(const uint8_t *rgb, int w, int h, int stride, uint32_t frame_no, uint64_t stamp_ns)
{
    if (!running || (last_ns && stamp_ns - last_ns < period_ns))
        return;
    size_t bytes = (size_t)stride * h;
    if (bytes > RB_CAM_MAX_BYTES)
        return;
    pthread_mutex_lock(&lock);
    if (full) {                           /* 저장 스레드가 아직 바쁨 -> 이번 프레임은 건너뜀 */
        skipped++;
        pthread_mutex_unlock(&lock);
        return;
    }
    memcpy(buf, rgb, bytes);
    bw = w; bh = h; bstride = stride; bframe = frame_no;
    full = 1;
    last_ns = stamp_ns;
    pthread_cond_signal(&cond);
    pthread_mutex_unlock(&lock);
}

void lane_rec_stop(void)
{
    if (!running)
        return;
    pthread_mutex_lock(&lock);
    stop_req = 1;
    pthread_cond_signal(&cond);
    pthread_mutex_unlock(&lock);
    pthread_join(thr, NULL);
    running = 0;
    fprintf(stderr, "[lane] 영상 저장 끝: %u장 (건너뜀 %u, 실패 %u) -> %s\n", saved, skipped, failed, dir);
}
