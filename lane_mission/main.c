/*
 * lane_mission (팀원 A) - 차선 인식 + PD 추종
 *
 * ★ 이 파일은 C 가 만든 "틀"이다. 구조(구독 -> 프레임 읽기 -> 계산 -> decision 전송)는 그대로 두고
 *   lane_detect() 와 pd_control() 안쪽을 팀원 A 가 채운다. 다른 파일로 나눠도 된다 (lane.c 등).
 *
 * 흐름
 *   1. camera_service 구독 -> 새 프레임마다 RB_PULSE_FRAME 펄스
 *   2. rb_cam_read() 로 공유 메모리에서 프레임 복사
 *   3. lane_detect() : 차선 중앙 대비 오차 계산
 *   4. pd_control()  : 오차 -> steer(-1~1), speed
 *   5. RB_MSG_LANE_REQ 를 decision_service 로 전송
 *   카메라가 멈추면 펄스가 안 오므로 요청도 멈추고, decision 이 만료(RB_LANE_TIMEOUT_MS)로 정지시킨다.
 *
 * 옵션: -s 속도(기본 0 = 바퀴 안 돌림)  -p Kp  -d Kd  -v (프레임마다 출력)
 */
#include <math.h>
#include "rb_ipc.h"

static int   opt_speed = 0;
static float opt_kp = 1.0f, opt_kd = 0.2f;
static int   opt_verbose;

/* 화면 좌표(바로 세운 기준) (x,y) 의 밝기. 카메라가 거꾸로면(upright=0) 180° 돌려서 읽는다 */
static inline int luma(const uint8_t *img, const rb_cam_meta_t *m, int x, int y)
{
    if (!m->upright) { x = (int)m->width - 1 - x; y = (int)m->height - 1 - y; }
    const uint8_t *p = img + (size_t)y * m->stride + (size_t)x * 3;
    return (p[0] * 77 + p[1] * 150 + p[2] * 29) >> 8;
}

/*
 * TODO(A): 차선 인식.
 * 지금은 예시: 화면 아래쪽 띠에서 가장 어두운 열 = 검은 선 위치.
 * 리턴: 1 = 인식 성공. *error = -1(선이 왼쪽 끝) ~ +1(오른쪽 끝), *conf = 0~1
 */
static int lane_detect(const uint8_t *img, const rb_cam_meta_t *m, float *error, float *conf)
{
    int w = (int)m->width, h = (int)m->height;
    int y0 = h * 3 / 4, y1 = h - 1;
    long best = -1; int best_x = -1;
    long sum_all = 0;
    for (int x = 0; x < w; x++) {
        long dark = 0;
        for (int y = y0; y <= y1; y += 2)
            dark += 255 - luma(img, m, x, y);
        sum_all += dark;
        if (dark > best) { best = dark; best_x = x; }
    }
    if (best_x < 0 || sum_all == 0)
        return 0;
    float mean = (float)sum_all / w;
    *conf = best > 0 ? 1.0f - mean / (float)best : 0;   /* 대비가 클수록 1 에 가까움 */
    *error = (best_x - w / 2.0f) / (w / 2.0f);
    return *conf > 0.3f;
}

/* TODO(A): PD 제어. dt 는 초 단위 */
static float pd_control(float error, float dt)
{
    static float prev = 0;
    static int first = 1;
    float d = (first || dt <= 0) ? 0 : (error - prev) / dt;
    first = 0;
    prev = error;
    float s = opt_kp * error + opt_kd * d;
    return s > 1 ? 1 : s < -1 ? -1 : s;
}

int main(int argc, char *argv[])
{
    int opt;
    while ((opt = getopt(argc, argv, "s:p:d:v")) != -1) {
        switch (opt) {
        case 's': opt_speed = atoi(optarg); break;
        case 'p': opt_kp = (float)atof(optarg); break;
        case 'd': opt_kd = (float)atof(optarg); break;
        case 'v': opt_verbose = 1; break;
        default:
            fprintf(stderr, "사용법: %s [-s 속도0~255] [-p Kp] [-d Kd] [-v]\n", argv[0]);
            return 1;
        }
    }
    rb_set_self(RB_PRIO_LANE, "main");

    int chid = ChannelCreate(_NTO_CHF_PRIVATE);
    rb_client_t cam = RB_CLIENT_INIT(RB_NAME_CAMERA);
    rb_client_t dec = RB_CLIENT_INIT(RB_NAME_DECISION);
    rb_camera_info_t ci;
    int rc = rb_camera_subscribe(&cam, chid, &ci);
    if (rc || ci.status) {
        fprintf(stderr, "[lane] 카메라 구독 실패: %s\n", strerror(rc ? rc : ci.status));
        return 1;
    }
    const rb_cam_shm_t *shm = rb_cam_shm_open();
    if (!shm) {
        fprintf(stderr, "[lane] 공유메모리 %s 열기 실패\n", RB_SHM_CAMERA);
        return 1;
    }
    fprintf(stderr, "[lane] 시작: %ux%u, speed=%d Kp=%.2f Kd=%.2f\n",
            ci.width, ci.height, opt_speed, opt_kp, opt_kd);

    static uint8_t img[RB_CAM_MAX_BYTES];
    uint32_t seq = 0, last_frame = 0;
    uint64_t last_stamp = 0;
    int last_err = 0;

    for (;;) {
        struct _pulse p;
        if (MsgReceivePulse(chid, &p, sizeof(p), NULL) == -1)
            continue;
        if (p.code != RB_PULSE_FRAME)
            continue;

        rb_cam_meta_t m;
        if (rb_cam_read(shm, img, sizeof(img), &m) != 0 || m.frame_no == last_frame)
            continue;
        if (last_frame && m.frame_no != last_frame + 1 && opt_verbose)
            fprintf(stderr, "[lane] 프레임 %u개 건너뜀\n", m.frame_no - last_frame - 1);
        last_frame = m.frame_no;

        float error = 0, conf = 0;
        int ok = lane_detect(img, &m, &error, &conf);
        float dt = last_stamp ? (m.stamp_ns - last_stamp) / 1e9f : 0;
        last_stamp = m.stamp_ns;
        float steer = ok ? pd_control(error, dt) : 0;

        rb_lane_req_t q;
        memset(&q, 0, sizeof(q));
        rb_hdr_init(&q.hdr, RB_MSG_LANE_REQ, seq++);
        q.hdr.stamp_ns = m.stamp_ns;          /* 판단에 쓴 프레임 시각 (만료 판단 기준) */
        q.valid = (int16_t)ok;
        q.speed = (int16_t)opt_speed;
        q.steer = steer;
        q.error = error;
        q.confidence = conf;

        rb_reply_t r;
        rc = rb_client_send(&dec, &q, sizeof(q), &r, sizeof(r));
        if (rc && !last_err)
            fprintf(stderr, "[lane] decision 전송 실패: %s\n", strerror(rc));
        last_err = rc;

        if (opt_verbose)
            printf("[lane] #%u ok=%d err=%+.2f conf=%.2f steer=%+.2f\n",
                   m.frame_no, ok, error, conf, steer);
    }
}
