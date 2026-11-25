/*
 * camera_service (팀원 C) - 카메라 프레임 획득·제공
 *
 *   공유 메모리 RB_SHM_CAMERA 에 최신 프레임(RGB888)을 쓰고, 구독자에게 RB_PULSE_FRAME 펄스를 보낸다.
 *   구독: 서버 이름 RB_NAME_CAMERA 로 RB_MSG_CAMERA_SUBSCRIBE (rb_ipc.h 의 rb_camera_subscribe()).
 *
 *   공유 메모리는 seqlock 으로 보호: 쓰는 쪽(이 프로세스)은 구독자를 기다리지 않고,
 *   읽는 쪽은 쓰는 도중이면 다시 읽는다 (rb_cam_read()).
 *
 * 스레드
 *   main  (RB_PRIO_CAMERA_MAIN) : 프레임 생성/변환 -> 공유메모리 -> 펄스
 *   sub   (RB_PRIO_CAMERA_SUB)  : 구독 요청 수신
 *
 * [0단계] 가짜 영상: 밝은 바닥 위에 검은 선 하나가 좌우로 천천히 움직인다 (차선 미션 시험용).
 *          1단계에서 dashboard/camera.c 의 QNX Camera API 코드를 옮겨 온다.
 *          카메라가 거꾸로 달려 있으므로 1단계에서 180° 회전해 upright=1 로 내보낸다.
 */
#include <math.h>
#include "rb_ipc.h"

#define OUT_W         320
#define OUT_H         180
#define FPS           10
#define MAX_SUBS       8

static pthread_mutex_t sub_lock = PTHREAD_MUTEX_INITIALIZER;
static struct { int rcvid; struct sigevent ev; } subs[MAX_SUBS];
static int nsubs;
static rb_cam_shm_t *shm;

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
        r.width = OUT_W; r.height = OUT_H; r.format = RB_PIX_RGB888;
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
            /* 구독자 종료 -> 목록에서 제거 */
            fprintf(stderr, "[camera] 구독자 제거 (%s)\n", strerror(errno));
            subs[i] = subs[--nsubs];
            continue;
        }
        i++;
    }
    pthread_mutex_unlock(&sub_lock);
}

/* TODO(1단계, C): 실제 카메라. 지금은 가짜 차선 영상 */
static void make_fake_frame(uint8_t *dst, uint32_t n)
{
    double x0 = OUT_W / 2.0 + (OUT_W / 3.0) * sin(n * 0.05);   /* 선 중심이 좌우로 움직임 */
    for (int y = 0; y < OUT_H; y++) {
        /* 원근감: 위로 갈수록 선이 화면 중앙 쪽으로 */
        double cx = OUT_W / 2.0 + (x0 - OUT_W / 2.0) * (0.4 + 0.6 * y / OUT_H);
        for (int x = 0; x < OUT_W; x++) {
            uint8_t v = fabs(x - cx) < 8 ? 20 : 200;
            uint8_t *p = dst + (y * OUT_W + x) * 3;
            p[0] = v; p[1] = v; p[2] = v;
        }
    }
}

int main(void)
{
    rb_set_self(RB_PRIO_CAMERA_MAIN, "main");
    shm = rb_cam_shm_create();
    if (!shm)
        return 1;
    name_attach_t *att = rb_server_attach(RB_NAME_CAMERA);
    if (!att)
        return 1;

    pthread_t t;
    rb_thread_start(&t, RB_PRIO_CAMERA_SUB, sub_main, att, "sub");
    fprintf(stderr, "[camera] 시작 (0단계: 가짜 영상 %dx%d %dfps, shm %s)\n",
            OUT_W, OUT_H, FPS, RB_SHM_CAMERA);

    static uint8_t frame[OUT_W * OUT_H * 3];
    uint32_t n = 0;
    struct timespec next;
    rb_period_init(&next);
    for (;;) {
        make_fake_frame(frame, n);
        uint64_t stamp = rb_now_ns();

        rb_cam_write_begin(shm);
        shm->width = OUT_W; shm->height = OUT_H; shm->stride = OUT_W * 3;
        shm->format = RB_PIX_RGB888;
        shm->upright = 1;
        shm->stamp_ns = stamp;
        shm->frame_no = n++;
        memcpy(shm->data, frame, sizeof(frame));
        rb_cam_write_end(shm);

        notify_subscribers();
        rb_period_wait(&next, 1000 / FPS);
    }
}
