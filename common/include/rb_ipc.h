/*
 * rb_ipc.h - 공통 IPC / 시간 / 스레드 도우미 (헤더만, 링크할 라이브러리 없음)
 *
 * 클라이언트 (미션 등)
 *     rb_client_t dec = RB_CLIENT_INIT(RB_NAME_DECISION);
 *     rb_lane_req_t m; rb_hdr_init(&m.hdr, RB_MSG_LANE_REQ, seq++); ...
 *     rb_reply_t r;
 *     int rc = rb_client_send(&dec, &m, sizeof(m), &r, sizeof(r));  // 서버 재시작돼도 자동 재연결
 *
 * 서버 (서비스)
 *     name_attach_t *att = rb_server_attach(RB_NAME_DECISION);
 *     rb_msgbuf_t buf; struct _msg_info info; int rcvid;
 *     for (;;) {
 *         int k = rb_server_receive(att, &buf, &info, &rcvid);
 *         if (k == RB_RX_PULSE) { ...buf.pulse.code... continue; }
 *         if (k != RB_RX_MSG) continue;
 *         switch (buf.hdr.type) { case RB_MSG_LANE_REQ: ... rb_reply_status(rcvid, EOK); }
 *     }
 */
#ifndef RB_IPC_H
#define RB_IPC_H

#include <errno.h>
#include <fcntl.h>
#include <pthread.h>
#include <sched.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#include <sys/dispatch.h>
#include <sys/mman.h>
#include <sys/neutrino.h>

#include "rb_msg.h"
#include "rb_config.h"

/* ============================== 시간 ===================================== */
static inline uint64_t rb_now_ns(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000000ULL + (uint64_t)ts.tv_nsec;
}

/* stamp 이후 지난 시간(ms). stamp 가 0(받은 적 없음)이면 -1 */
static inline int32_t rb_age_ms(uint64_t stamp_ns)
{
    if (stamp_ns == 0)
        return -1;
    return (int32_t)((rb_now_ns() - stamp_ns) / 1000000ULL);
}

static inline void rb_hdr_init(rb_hdr_t *h, uint16_t type, uint32_t seq)
{
    h->type     = type;
    h->version  = RB_PROTO_VERSION;
    h->seq      = seq;
    h->stamp_ns = rb_now_ns();
}

/* 주기 실행: rb_period_init(&next); for(;;){ ...; rb_period_wait(&next, 20); } */
static inline void rb_period_init(struct timespec *next)
{
    clock_gettime(CLOCK_MONOTONIC, next);
}

static inline void rb_period_wait(struct timespec *next, int period_ms)
{
    next->tv_nsec += (long)period_ms * 1000000L;
    while (next->tv_nsec >= 1000000000L) { next->tv_sec++; next->tv_nsec -= 1000000000L; }
    /* 처리가 한 주기 넘게 밀렸으면 따라잡지 말고 지금부터 다시 */
    struct timespec now;
    clock_gettime(CLOCK_MONOTONIC, &now);
    if (now.tv_sec > next->tv_sec + 1)
        *next = now;
    clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, next, NULL);
}

/* ============================== 스레드 =================================== */
static inline int rb_thread_start(pthread_t *t, int prio, void *(*fn)(void *), void *arg,
                                  const char *name)
{
    pthread_attr_t a;
    struct sched_param sp;
    memset(&sp, 0, sizeof(sp));
    sp.sched_priority = prio;
    pthread_attr_init(&a);
    pthread_attr_setinheritsched(&a, PTHREAD_EXPLICIT_SCHED);
    pthread_attr_setschedpolicy(&a, SCHED_RR);
    pthread_attr_setschedparam(&a, &sp);
    int rc = pthread_create(t, &a, fn, arg);
    pthread_attr_destroy(&a);
    if (rc != 0) {
        fprintf(stderr, "[rb] %s: 우선순위 %d 실패(%s), 기본값으로 생성\n", name, prio, strerror(rc));
        rc = pthread_create(t, NULL, fn, arg);
    }
    if (rc == 0)
        pthread_setname_np(*t, name);
    return rc;
}

/* 현재(호출한) 스레드의 우선순위/이름 설정 - main 스레드에 사용 */
static inline void rb_set_self(int prio, const char *name)
{
    struct sched_param sp;
    memset(&sp, 0, sizeof(sp));
    sp.sched_priority = prio;
    int rc = pthread_setschedparam(pthread_self(), SCHED_RR, &sp);
    if (rc != 0)
        fprintf(stderr, "[rb] %s: 우선순위 %d 설정 실패: %s\n", name, prio, strerror(rc));
    pthread_setname_np(pthread_self(), name);
}

/* ============================== 클라이언트 =============================== */
typedef struct {
    const char *name;
    int         coid;    /* -1 = 아직 연결 안 됨 */
} rb_client_t;

#define RB_CLIENT_INIT(n)   { (n), -1 }

/* MsgSend + 커널 타임아웃(RB_SEND_TIMEOUT_MS). 성공 0, 실패 errno */
static inline int rb_send(int coid, const void *msg, size_t len, void *reply, size_t rlen)
{
    uint64_t to = (uint64_t)RB_SEND_TIMEOUT_MS * 1000000ULL;
    TimerTimeout(CLOCK_MONOTONIC, _NTO_TIMEOUT_SEND | _NTO_TIMEOUT_REPLY, NULL, &to, NULL);
    if (MsgSend(coid, msg, len, reply, rlen) == -1)
        return errno;
    return 0;
}

/* 연결이 없으면 연결하고 보냄. 서버가 죽었거나 재시작했으면 연결을 버리고 다음에 다시 연결 */
static inline int rb_client_send(rb_client_t *c, const void *msg, size_t len, void *reply, size_t rlen)
{
    if (c->coid < 0) {
        c->coid = name_open(c->name, 0);
        if (c->coid < 0)
            return errno ? errno : ENOENT;
    }
    int rc = rb_send(c->coid, msg, len, reply, rlen);
    if (rc == EBADF || rc == ESRCH || rc == ENOTCONN || rc == ECONNREFUSED) {
        name_close(c->coid);
        c->coid = -1;
    }
    return rc;
}

/* 서버가 뜰 때까지 기다리며 연결 (timeout_ms < 0 이면 무한). 성공 0 */
static inline int rb_client_wait(rb_client_t *c, int timeout_ms)
{
    uint64_t end = rb_now_ns() + (uint64_t)(timeout_ms < 0 ? 0 : timeout_ms) * 1000000ULL;
    while (c->coid < 0) {
        c->coid = name_open(c->name, 0);
        if (c->coid >= 0)
            break;
        if (timeout_ms >= 0 && rb_now_ns() > end)
            return ETIMEDOUT;
        usleep(100000);
    }
    return 0;
}

/* ============================== 서버 ===================================== */
typedef union {
    struct _pulse        pulse;
    rb_hdr_t             hdr;
    struct _io_connect   connect;
    rb_lane_req_t        lane;
    rb_obstacle_req_t    obstacle;
    rb_run_ctrl_t        run;
    rb_drive_cmd_t       drive;
    rb_servo_cmd_t       servo;
    rb_camera_sub_t      camsub;
    uint8_t              raw[256];
} rb_msgbuf_t;

enum { RB_RX_ERROR = -1, RB_RX_PULSE = 0, RB_RX_MSG = 1 };

static inline name_attach_t *rb_server_attach(const char *name)
{
    name_attach_t *att = name_attach(NULL, name, 0);
    if (!att)
        fprintf(stderr, "[rb] name_attach(%s) 실패: %s (같은 이름 프로세스가 이미 실행 중?)\n",
                name, strerror(errno));
    return att;
}

/*
 * 메시지 하나 받기. QNX 시스템 메시지(연결/끊김/unblock)는 여기서 처리하고
 *   RB_RX_MSG   : rb 메시지 (*rcvid 로 반드시 응답할 것)
 *   RB_RX_PULSE : 시스템이 아닌 펄스 (buf->pulse.code 확인)
 *   RB_RX_ERROR : MsgReceive 실패
 */
static inline int rb_server_receive(name_attach_t *att, rb_msgbuf_t *buf,
                                    struct _msg_info *info, int *rcvid)
{
    for (;;) {
        int id = MsgReceive(att->chid, buf, sizeof(*buf), info);
        if (id == -1) {
            if (errno == EINTR)
                continue;
            return RB_RX_ERROR;
        }
        if (id == 0) {                                  /* 펄스 */
            if (buf->pulse.code == _PULSE_CODE_DISCONNECT) {
                ConnectDetach(buf->pulse.scoid);        /* 클라이언트 종료 */
                continue;
            }
            if (buf->pulse.code == _PULSE_CODE_UNBLOCK) {
                /* 클라이언트 타임아웃: 아직 응답 안 한 메시지면 풀어 준다 */
                MsgError(buf->pulse.value.sival_int, ETIMEDOUT);
                continue;
            }
            *rcvid = 0;
            return RB_RX_PULSE;
        }
        if (buf->hdr.type == _IO_CONNECT) {             /* name_open() */
            MsgReply(id, EOK, NULL, 0);
            continue;
        }
        if (buf->hdr.type <= _IO_MAX) {                 /* 그 외 시스템 메시지 */
            MsgError(id, ENOSYS);
            continue;
        }
        if ((size_t)info->msglen < sizeof(rb_hdr_t)) {
            MsgError(id, EBADMSG);
            continue;
        }
        if (buf->hdr.version != RB_PROTO_VERSION) {
            fprintf(stderr, "[rb] 메시지 버전 %u != %u (type 0x%x) - 거절. 모두 다시 빌드할 것\n",
                    buf->hdr.version, RB_PROTO_VERSION, buf->hdr.type);
            MsgError(id, EPROTO);
            continue;
        }
        *rcvid = id;
        return RB_RX_MSG;
    }
}

/* 받은 메시지 크기 확인. 작으면 MsgError 하고 0 리턴 */
static inline int rb_check_len(int rcvid, const struct _msg_info *info, size_t need)
{
    if ((size_t)info->msglen < need) {
        MsgError(rcvid, EBADMSG);
        return 0;
    }
    return 1;
}

static inline void rb_reply_status(int rcvid, int status)
{
    rb_reply_t r = { status, 0 };
    MsgReply(rcvid, EOK, &r, sizeof(r));
}

/* ============================== 카메라 공유 메모리 ======================= */

/* camera_service: 공유 메모리 생성 */
static inline rb_cam_shm_t *rb_cam_shm_create(void)
{
    int fd = shm_open(RB_SHM_CAMERA, O_RDWR | O_CREAT, 0644);
    if (fd < 0) { perror("[rb] shm_open"); return NULL; }
    if (ftruncate(fd, sizeof(rb_cam_shm_t)) < 0) { perror("[rb] ftruncate"); close(fd); return NULL; }
    void *p = mmap(NULL, sizeof(rb_cam_shm_t), PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    close(fd);
    if (p == MAP_FAILED) { perror("[rb] mmap"); return NULL; }
    rb_cam_shm_t *s = p;
    s->magic = RB_CAM_MAGIC;
    s->version = RB_PROTO_VERSION;
    return s;
}

/* 구독자: 읽기 전용으로 열기 */
static inline const rb_cam_shm_t *rb_cam_shm_open(void)
{
    int fd = shm_open(RB_SHM_CAMERA, O_RDONLY, 0);
    if (fd < 0) return NULL;
    void *p = mmap(NULL, sizeof(rb_cam_shm_t), PROT_READ, MAP_SHARED, fd, 0);
    close(fd);
    if (p == MAP_FAILED) return NULL;
    const rb_cam_shm_t *s = p;
    if (s->magic != RB_CAM_MAGIC || s->version != RB_PROTO_VERSION) {
        fprintf(stderr, "[rb] 카메라 공유메모리 버전 불일치\n");
        munmap(p, sizeof(rb_cam_shm_t));
        return NULL;
    }
    return s;
}

/* seqlock 쓰기 (camera_service 전용: 쓰는 쪽은 하나뿐) */
static inline void rb_cam_write_begin(rb_cam_shm_t *s)
{
    __atomic_store_n(&s->seq, s->seq + 1, __ATOMIC_RELAXED);   /* 홀수 = 쓰는 중 */
    __atomic_thread_fence(__ATOMIC_RELEASE);
}

static inline void rb_cam_write_end(rb_cam_shm_t *s)
{
    __atomic_thread_fence(__ATOMIC_RELEASE);
    __atomic_store_n(&s->seq, s->seq + 1, __ATOMIC_RELEASE);   /* 짝수 = 완료 */
}

typedef struct {
    uint32_t frame_no, width, height, stride, format, upright;
    uint64_t stamp_ns;
} rb_cam_meta_t;

/*
 * 최신 프레임을 dst 로 복사. 쓰는 도중이면 몇 번 재시도.
 * 성공 0, 아직 프레임 없음 ENODATA, 계속 겹침 EAGAIN, dst 작음 ENOSPC
 */
static inline int rb_cam_read(const rb_cam_shm_t *s, void *dst, size_t dst_size, rb_cam_meta_t *meta)
{
    for (int tries = 0; tries < 5; tries++) {
        uint32_t s1 = __atomic_load_n(&s->seq, __ATOMIC_ACQUIRE);
        if (s1 == 0)
            return ENODATA;
        if (s1 & 1) { sched_yield(); continue; }
        rb_cam_meta_t m;
        m.frame_no = s->frame_no; m.width = s->width; m.height = s->height;
        m.stride = s->stride; m.format = s->format; m.upright = s->upright;
        m.stamp_ns = s->stamp_ns;
        size_t n = (size_t)m.stride * m.height;
        if (n > RB_CAM_MAX_BYTES) n = RB_CAM_MAX_BYTES;
        if (n > dst_size)
            return ENOSPC;
        memcpy(dst, s->data, n);
        __atomic_thread_fence(__ATOMIC_ACQUIRE);
        if (__atomic_load_n(&s->seq, __ATOMIC_RELAXED) == s1) {
            if (meta) *meta = m;
            return 0;
        }
    }
    return EAGAIN;
}

/*
 * 카메라 구독: 새 프레임마다 RB_PULSE_FRAME 펄스를 my_chid 로 받는다.
 *   int chid = ChannelCreate(_NTO_CHF_PRIVATE);
 *   rb_client_t cam = RB_CLIENT_INIT(RB_NAME_CAMERA);
 *   rb_camera_subscribe(&cam, chid, &info);
 *   for(;;){ struct _pulse p; MsgReceivePulse(chid, &p, sizeof p, NULL); if(p.code==RB_PULSE_FRAME) rb_cam_read(...); }
 */
static inline int rb_camera_subscribe(rb_client_t *cam, int my_chid, rb_camera_info_t *info)
{
    int rc = rb_client_wait(cam, 3000);
    if (rc) return rc;
    int self = ConnectAttach(0, 0, my_chid, _NTO_SIDE_CHANNEL, 0);
    if (self < 0) return errno;

    rb_camera_sub_t m;
    memset(&m, 0, sizeof(m));
    rb_hdr_init(&m.hdr, RB_MSG_CAMERA_SUBSCRIBE, 0);
    SIGEV_PULSE_INIT(&m.event, self, RB_PULSE_PRIO_FRAME, RB_PULSE_FRAME, 0);
    /* QNX 7.1+: 서버가 이 이벤트를 보낼 수 있도록 등록 (secure event) */
    if (MsgRegisterEvent(&m.event, cam->coid) == -1) {
        rc = errno;
        ConnectDetach(self);
        return rc;
    }
    rb_camera_info_t tmp;
    rc = rb_client_send(cam, &m, sizeof(m), info ? info : &tmp, sizeof(tmp));
    return rc;
}

#endif /* RB_IPC_H */
