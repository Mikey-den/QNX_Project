/*
 * camera_service (팀원 C) - 카메라 프레임 획득·제공
 *
 *   공유 메모리 RB_SHM_CAMERA 에 최신 프레임(RGB888, 바로 세운 영상, upright=1)을 쓰고,
 *   구독자에게 RB_PULSE_FRAME 펄스를 보낸다.
 *   구독: 서버 이름 RB_NAME_CAMERA 로 RB_MSG_CAMERA_SUBSCRIBE (rb_ipc.h 의 rb_camera_subscribe()).
 *
 *   공유 메모리는 seqlock 으로 보호: 쓰는 쪽(이 프로세스)은 구독자를 기다리지 않고,
 *   읽는 쪽은 쓰는 도중이면 다시 읽는다 (rb_cam_read()).
 *
 * 옵션
 *   -f        가짜 영상 (움직이는 검은 선, 카메라 안 씀)
 *   -u N      카메라 유닛 (기본 RB_CAMERA_UNIT=3, 1 = 컬러바 시뮬레이터)
 *   -R        180° 회전 끔 (카메라를 바로 달았을 때)
 *   -F fps    공유메모리 갱신 최대 fps (기본 제한 없음 = 카메라 속도)
 *
 * 스레드
 *   main      (RB_PRIO_CAMERA_MAIN) : 새 프레임을 공유메모리에 쓰고 펄스 전송
 *   sub       (RB_PRIO_CAMERA_SUB)  : 구독 요청 수신
 *   (카메라 라이브러리 콜백 스레드)  : 축소·회전 변환 후 main 에 넘김
 */
#include <math.h>
#include "rb_ipc.h"
#include "camera_hw.h"

#define MAX_SUBS        8
#define RETRY_MS     2000
#define STALE_MS     3000      /* 이 시간 동안 프레임이 없으면 카메라 재시작 */

static pthread_mutex_t sub_lock = PTHREAD_MUTEX_INITIALIZER;
static struct { int rcvid; struct sigevent ev; } subs[MAX_SUBS];
static int nsubs;
static rb_cam_shm_t *shm;

/* 콜백 -> main 전달용 (변환은 콜백에서, 공유메모리 쓰기·펄스는 main 에서) */
static pthread_mutex_t frm_lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t  frm_cond;
static uint8_t  frm[RB_CAM_OUT_W * RB_CAM_OUT_H * 3];
static uint64_t frm_stamp;
static int      frm_new;
static uint64_t last_frame_ns;
static int      min_interval_ms;

static void *sub_main(void *arg)
{
    name_attach_t *att = arg;
    rb_msgbuf_t buf;
    struct _msg_info info;
    int rcvid;
    for (;;) {
        if (rb_server_receive(att, &buf, &info, &rcvid) != RB_RX_MSG)
            continue;
        if (buf.hdr.type != RB_MSG_CAMERA_SUBSCRIBE) {
            MsgError(rcvid, ENOSYS);
            continue;
        }
        if (!rb_check_len(rcvid, &info, sizeof(rb_camera_sub_t)))
            continue;

        rb_camera_info_t r;
        memset(&r, 0, sizeof(r));
        rb_hdr_init(&r.hdr, RB_MSG_CAMERA_SUBSCRIBE, 0);
        r.width = RB_CAM_OUT_W; r.height = RB_CAM_OUT_H; r.format = RB_PIX_RGB888;
        snprintf(r.shm_name, sizeof(r.shm_name), "%s", RB_SHM_CAMERA);

        pthread_mutex_lock(&sub_lock);
        if (nsubs < MAX_SUBS) {
            subs[nsubs].rcvid = rcvid;       /* 응답 후에도 MsgDeliverEvent 에 쓸 수 있음 */
            subs[nsubs].ev = buf.camsub.event;
            nsubs++;
            r.status = EOK;
            fprintf(stderr, "[camera] 구독자 추가 (총 %d)\n", nsubs);
        } else {
            r.status = ENOSPC;
        }
        pthread_mutex_unlock(&sub_lock);
        MsgReply(rcvid, EOK, &r, sizeof(r));
    }
    return NULL;
}

static void notify_subscribers(void)
{
    pthread_mutex_lock(&sub_lock);
    for (int i = 0; i < nsubs; ) {
        if (MsgDeliverEvent(subs[i].rcvid, &subs[i].ev) == -1) {
            fprintf(stderr, "[camera] 구독자 제거 (%s)\n", strerror(errno));
            subs[i] = subs[--nsubs];
            continue;
        }
        i++;
    }
    pthread_mutex_unlock(&sub_lock);
}

/* 카메라 라이브러리 스레드에서 호출 */
static void on_frame(const uint8_t *rgb, int w, int h, uint64_t stamp)
{
    pthread_mutex_lock(&frm_lock);
    if (min_interval_ms && frm_stamp && (stamp - frm_stamp) / 1000000ULL < (uint64_t)min_interval_ms) {
        pthread_mutex_unlock(&frm_lock);
        return;
    }
    memcpy(frm, rgb, (size_t)w * h * 3);
    frm_stamp = stamp;
    frm_new = 1;
    pthread_cond_signal(&frm_cond);
    pthread_mutex_unlock(&frm_lock);
}

static void publish(const uint8_t *rgb, uint64_t stamp, uint32_t n)
{
    rb_cam_write_begin(shm);
    shm->width = RB_CAM_OUT_W; shm->height = RB_CAM_OUT_H; shm->stride = RB_CAM_OUT_W * 3;
    shm->format = RB_PIX_RGB888;
    shm->upright = 1;
    shm->stamp_ns = stamp;
    shm->frame_no = n;
    memcpy(shm->data, rgb, (size_t)RB_CAM_OUT_W * RB_CAM_OUT_H * 3);
    rb_cam_write_end(shm);
    last_frame_ns = stamp;
    notify_subscribers();
}

/* 가짜 차선 영상: 밝은 바닥 위 검은 선이 좌우로 움직임 */
static void make_fake_frame(uint8_t *dst, uint32_t n)
{
    double x0 = RB_CAM_OUT_W / 2.0 + (RB_CAM_OUT_W / 3.0) * sin(n * 0.05);
    for (int y = 0; y < RB_CAM_OUT_H; y++) {
        double cx = RB_CAM_OUT_W / 2.0 + (x0 - RB_CAM_OUT_W / 2.0) * (0.4 + 0.6 * y / RB_CAM_OUT_H);
        for (int x = 0; x < RB_CAM_OUT_W; x++) {
            uint8_t v = fabs(x - cx) < 12 ? 20 : 200;
            uint8_t *p = dst + (y * RB_CAM_OUT_W + x) * 3;
            p[0] = v; p[1] = v; p[2] = v;
        }
    }
}

int main(int argc, char *argv[])
{
    int fake = 0, unit = RB_CAMERA_UNIT, rotate = 1, opt;
    while ((opt = getopt(argc, argv, "fu:RF:")) != -1) {
        switch (opt) {
        case 'f': fake = 1; break;
        case 'u': unit = atoi(optarg); break;
        case 'R': rotate = 0; break;
        case 'F': min_interval_ms = atoi(optarg) > 0 ? 1000 / atoi(optarg) : 0; break;
        default:
            fprintf(stderr, "사용법: %s [-f 가짜영상] [-u 유닛] [-R 회전끔] [-F 최대fps]\n", argv[0]);
            return 1;
        }
    }
    rb_set_self(RB_PRIO_CAMERA_MAIN, "main");
    pthread_condattr_t ca;
    pthread_condattr_init(&ca);
    pthread_condattr_setclock(&ca, CLOCK_MONOTONIC);
    pthread_cond_init(&frm_cond, &ca);

    shm = rb_cam_shm_create();
    if (!shm)
        return 1;
    name_attach_t *att = rb_server_attach(RB_NAME_CAMERA);
    if (!att)
        return 1;
    pthread_t t;
    rb_thread_start(&t, RB_PRIO_CAMERA_SUB, sub_main, att, "sub");
    fprintf(stderr, "[camera] 시작: %s, 출력 %dx%d%s, shm %s\n",
            fake ? "가짜 영상" : "카메라", RB_CAM_OUT_W, RB_CAM_OUT_H,
            (!fake && rotate) ? " (180° 회전)" : "", RB_SHM_CAMERA);

    static uint8_t local[RB_CAM_OUT_W * RB_CAM_OUT_H * 3];
    uint32_t n = 0;

    if (fake) {
        struct timespec next;
        rb_period_init(&next);
        for (;;) {
            make_fake_frame(local, n);
            publish(local, rb_now_ns(), n++);
            rb_period_wait(&next, 66);
        }
    }

    int running = 0;
    uint64_t next_try = 0, started_ns = 0;
    for (;;) {
        if (!running) {
            if (rb_now_ns() >= next_try) {
                int rc = camera_hw_start(unit, RB_CAM_OUT_W, RB_CAM_OUT_H, rotate, on_frame);
                if (rc == 0) {
                    running = 1;
                    started_ns = rb_now_ns();
                    fprintf(stderr, "[camera] 유닛 %d viewfinder 시작\n", unit);
                } else {
                    fprintf(stderr, "[camera] %s - %d초 후 재시도\n", camera_hw_error(), RETRY_MS / 1000);
                    next_try = rb_now_ns() + RETRY_MS * 1000000ULL;
                }
            }
            if (!running) { usleep(100000); continue; }
        }

        pthread_mutex_lock(&frm_lock);
        if (!frm_new) {
            struct timespec ts;
            clock_gettime(CLOCK_MONOTONIC, &ts);
            ts.tv_nsec += 200 * 1000000L;
            if (ts.tv_nsec >= 1000000000L) { ts.tv_sec++; ts.tv_nsec -= 1000000000L; }
            pthread_cond_timedwait(&frm_cond, &frm_lock, &ts);
        }
        int have = frm_new;
        uint64_t stamp = frm_stamp;
        if (have) {
            memcpy(local, frm, sizeof(local));
            frm_new = 0;
        }
        pthread_mutex_unlock(&frm_lock);

        if (have) {
            publish(local, stamp, n++);
            if (n == 1) {
                int sw, sh, ty;
                camera_hw_source(&sw, &sh, &ty);
                fprintf(stderr, "[camera] 첫 프레임: 원본 %dx%d 형식 %d -> %dx%d\n",
                        sw, sh, ty, RB_CAM_OUT_W, RB_CAM_OUT_H);
            }
            continue;
        }
        /* 프레임이 끊기면 카메라 재시작 */
        uint64_t ref = last_frame_ns ? last_frame_ns : started_ns;
        if (rb_age_ms(ref) > STALE_MS) {
            fprintf(stderr, "[camera] %d초 동안 프레임 없음 (%s) - 재시작\n",
                    STALE_MS / 1000, camera_hw_error());
            camera_hw_stop();
            running = 0;
            last_frame_ns = 0;
            next_try = 0;
        }
    }
}
