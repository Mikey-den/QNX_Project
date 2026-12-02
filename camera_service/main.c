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
 *   -p 파일   녹화 재생 (.nv12seq, capture_lap 형식) - 카메라 대신. -x 배속, -l 반복
 *             예) camera_service -p outer_angle_pan130_tilt82_20261202_115349.nv12seq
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

/*
 * 녹화 재생: capture_lap 형식(.nv12seq) - 프레임마다
 *   "QNXNV12 <폭> <높이> <센서시각us> <번호>\n" + stride 없는 NV12 (폭*높이*1.5 바이트)
 * 녹화는 카메라 설치 방향 그대로이므로 실제 카메라와 똑같이 180° 회전해 내보낸다.
 * 녹화 당시 시간 간격대로 (speed 배속) 공유메모리에 쓰고 펄스를 보낸다.
 */
static int replay(const char *path, double speed, int loop, int rotate)
{
    /* lane_mission 이 구독할 때까지 최대 10초 기다림 (첫 프레임을 놓치지 않게) */
    for (int i = 0; i < 100; i++) {
        pthread_mutex_lock(&sub_lock);
        int n = nsubs;
        pthread_mutex_unlock(&sub_lock);
        if (n > 0) break;
        usleep(100000);
    }
    static uint8_t out[RB_CAM_OUT_W * RB_CAM_OUT_H * 3];
    uint8_t *nv12 = NULL;
    size_t cap = 0;
    uint32_t n = 0;
    do {
        FILE *f = fopen(path, "rb");
        if (!f) { fprintf(stderr, "[camera] %s 열기 실패: %s\n", path, strerror(errno)); return 1; }
        char hdr[128];
        long long t0_us = -1;
        uint64_t wall0 = 0;
        unsigned w, h, idx, count = 0;
        long long t_us;
        while (fgets(hdr, sizeof(hdr), f)) {
            if (sscanf(hdr, "QNXNV12 %u %u %lld %u", &w, &h, &t_us, &idx) != 4 || !w || !h || (w & 1) || (h & 1)) {
                fprintf(stderr, "[camera] 녹화 형식 오류 (프레임 %u): %.40s\n", count, hdr);
                break;
            }
            size_t bytes = (size_t)w * h * 3 / 2;
            if (bytes > cap) {
                uint8_t *p = realloc(nv12, bytes);
                if (!p) { fclose(f); free(nv12); return 1; }
                nv12 = p; cap = bytes;
            }
            if (fread(nv12, 1, bytes, f) != bytes)
                break;
            camera_hw_nv12_to_rgb(nv12, (int)w, (int)h, (int)w, (size_t)w * h, (int)w,
                                  out, RB_CAM_OUT_W, RB_CAM_OUT_H, rotate);
            /* 녹화 당시 간격 맞추기 */
            if (t0_us < 0) { t0_us = t_us; wall0 = rb_now_ns(); }
            uint64_t due = wall0 + (uint64_t)((t_us - t0_us) * 1000.0 / speed);
            uint64_t now = rb_now_ns();
            if (due > now) {
                struct timespec ts = { (time_t)((due - now) / 1000000000ULL), (long)((due - now) % 1000000000ULL) };
                nanosleep(&ts, NULL);
            }
            publish(out, rb_now_ns(), n++);
            if (count == 0)
                fprintf(stderr, "[camera] 재생 시작: %s (%ux%u, %.1f배속)\n", path, w, h, speed);
            count++;
            if (count % 150 == 0)
                fprintf(stderr, "[camera] 재생 %u프레임 (녹화 %.1f초)\n", count, (t_us - t0_us) / 1e6);
        }
        fclose(f);
        fprintf(stderr, "[camera] 재생 끝: %u프레임%s\n", count, loop ? " - 처음부터 다시" : "");
    } while (loop);
    free(nv12);
    return 0;
}

int main(int argc, char *argv[])
{
    int fake = 0, unit = RB_CAMERA_UNIT, rotate = 1, loop = 0, opt;
    const char *play = NULL;
    double speed = 1.0;
    while ((opt = getopt(argc, argv, "fu:RF:p:x:l")) != -1) {
        switch (opt) {
        case 'f': fake = 1; break;
        case 'u': unit = atoi(optarg); break;
        case 'R': rotate = 0; break;
        case 'F': min_interval_ms = atoi(optarg) > 0 ? 1000 / atoi(optarg) : 0; break;
        case 'p': play = optarg; break;
        case 'x': speed = atof(optarg) > 0 ? atof(optarg) : 1.0; break;
        case 'l': loop = 1; break;
        default:
            fprintf(stderr, "사용법: %s [-f 가짜영상] [-u 유닛] [-R 회전끔] [-F 최대fps]\n"
                            "       %s -p 녹화.nv12seq [-x 배속] [-l 반복]\n", argv[0], argv[0]);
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
            play ? "녹화 재생" : fake ? "가짜 영상" : "카메라", RB_CAM_OUT_W, RB_CAM_OUT_H,
            (!fake && rotate) ? " (180° 회전)" : "", RB_SHM_CAMERA);

    static uint8_t local[RB_CAM_OUT_W * RB_CAM_OUT_H * 3];
    uint32_t n = 0;

    if (play)
        return replay(play, speed, loop, rotate);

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
