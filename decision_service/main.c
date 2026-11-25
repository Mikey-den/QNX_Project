/*
 * decision_service (팀원 C) - 최종 판단
 *
 *   서버 이름 RB_NAME_DECISION. 미션들의 요청을 받아 두고, 50Hz 루프에서 최종 명령을 만들어
 *   control_service 로 보낸다. 정지 명령도 매 주기 보낸다 (control watchdog 이 살아 있게).
 *
 * 판단 규칙 (위에서부터 먼저 걸리는 것이 이김 = 정지 우선)
 *   1. RUN 시작 전(IDLE)                               -> 정지
 *   2. 장애물 요청이 없거나 RB_OBSTACLE_TIMEOUT_MS 초과 -> 정지 (장애물 미션이 죽어도 안전)
 *   3. 장애물 stop=1                                    -> 정지. stop=0 이 오면 자동 재출발
 *   4. 차선 요청이 없거나 만료 또는 valid=0             -> 정지
 *   5. 그 외                                             -> 차선 요청의 speed/steer 로 주행
 *
 * 옵션
 *   -a  시작하자마자 RUN (기본: rbctl start 를 받아야 RUN)
 *   -O  장애물 미션 없이 시험 (규칙 2·3 끔) - 통합 시험 단계에서만 사용!
 *
 * 스레드
 *   main  (RB_PRIO_DECISION_MAIN) : 요청 수신
 *   loop  (RB_PRIO_DECISION_LOOP) : 50Hz 판단 + control 전송
 */
#include "rb_ipc.h"

static pthread_mutex_t lock = PTHREAD_MUTEX_INITIALIZER;
static int               run_enabled;
static int               no_obstacle;
static rb_lane_req_t     lane;          /* 마지막 요청 (hdr.stamp_ns == 0 이면 아직 없음) */
static rb_obstacle_req_t obs;
static uint32_t          lane_count, obs_count, drive_tx, drive_err;
static int               state = RB_STATE_IDLE;
static int16_t           cmd_speed;
static float             cmd_steer;

static const char *state_name(int s)
{
    switch (s) {
    case RB_STATE_IDLE:                  return "IDLE";
    case RB_STATE_RUN:                   return "RUN";
    case RB_STATE_STOP_OBSTACLE:         return "STOP_OBSTACLE";
    case RB_STATE_STOP_NO_LANE:          return "STOP_NO_LANE";
    case RB_STATE_STOP_NO_OBSTACLE_DATA: return "STOP_NO_OBSTACLE_DATA";
    default:                             return "?";
    }
}

/* lock 잡은 상태에서 호출 */
static int decide(int16_t *speed, float *steer)
{
    *speed = 0;
    *steer = 0;
    if (!run_enabled)
        return RB_STATE_IDLE;
    if (!no_obstacle) {
        int32_t oa = rb_age_ms(obs.hdr.stamp_ns);
        if (oa < 0 || oa > RB_OBSTACLE_TIMEOUT_MS)
            return RB_STATE_STOP_NO_OBSTACLE_DATA;
        if (obs.stop)
            return RB_STATE_STOP_OBSTACLE;
    }
    int32_t la = rb_age_ms(lane.hdr.stamp_ns);
    if (la < 0 || la > RB_LANE_TIMEOUT_MS || !lane.valid)
        return RB_STATE_STOP_NO_LANE;
    *speed = lane.speed < 0 ? 0 : lane.speed > 255 ? 255 : lane.speed;
    *steer = lane.steer;
    return RB_STATE_RUN;
}

static void *loop_main(void *arg)
{
    (void)arg;
    rb_client_t ctl = RB_CLIENT_INIT(RB_NAME_CONTROL);
    uint32_t seq = 0;
    int last_state = -1, last_err = 0;
    struct timespec next;
    rb_period_init(&next);

    for (;;) {
        rb_drive_cmd_t c;
        memset(&c, 0, sizeof(c));
        int16_t sp; float st;

        pthread_mutex_lock(&lock);
        int s = decide(&sp, &st);
        state = s; cmd_speed = sp; cmd_steer = st;
        pthread_mutex_unlock(&lock);

        if (s != last_state) {
            fprintf(stderr, "[decision] 상태 %s -> %s\n",
                    last_state < 0 ? "-" : state_name(last_state), state_name(s));
            last_state = s;
        }

        rb_hdr_init(&c.hdr, RB_MSG_DRIVE_CMD, seq++);
        c.mode  = s == RB_STATE_RUN ? RB_DRIVE_RUN : RB_DRIVE_STOP;
        c.speed = sp;
        c.steer = st;
        rb_reply_t r;
        int rc = rb_client_send(&ctl, &c, sizeof(c), &r, sizeof(r));
        pthread_mutex_lock(&lock);
        drive_tx++;
        if (rc) drive_err++;
        pthread_mutex_unlock(&lock);
        if (rc && !last_err)
            fprintf(stderr, "[decision] control 전송 실패: %s (control_service 실행 중?)\n", strerror(rc));
        if (!rc && last_err)
            fprintf(stderr, "[decision] control 연결됨\n");
        last_err = rc;

        rb_period_wait(&next, RB_DECISION_PERIOD_MS);
    }
    return NULL;
}

int main(int argc, char *argv[])
{
    int opt;
    while ((opt = getopt(argc, argv, "aO")) != -1) {
        if (opt == 'a') run_enabled = 1;
        else if (opt == 'O') no_obstacle = 1;
        else { fprintf(stderr, "사용법: %s [-a 자동시작] [-O 장애물 무시(시험용)]\n", argv[0]); return 1; }
    }
    if (no_obstacle)
        fprintf(stderr, "[decision] 경고: -O 장애물 판단을 끈 시험 모드\n");

    rb_set_self(RB_PRIO_DECISION_MAIN, "main");
    name_attach_t *att = rb_server_attach(RB_NAME_DECISION);
    if (!att)
        return 1;

    pthread_t t;
    rb_thread_start(&t, RB_PRIO_DECISION_LOOP, loop_main, NULL, "loop");
    fprintf(stderr, "[decision] 시작 (%s)\n", run_enabled ? "자동 RUN" : "IDLE, 'rbctl start' 로 시작");

    rb_msgbuf_t buf;
    struct _msg_info info;
    int rcvid;
    for (;;) {
        if (rb_server_receive(att, &buf, &info, &rcvid) != RB_RX_MSG)
            continue;

        switch (buf.hdr.type) {
        case RB_MSG_LANE_REQ:
            if (!rb_check_len(rcvid, &info, sizeof(rb_lane_req_t))) break;
            pthread_mutex_lock(&lock);
            lane = buf.lane;
            lane_count++;
            pthread_mutex_unlock(&lock);
            rb_reply_status(rcvid, EOK);
            break;

        case RB_MSG_OBSTACLE_REQ:
            if (!rb_check_len(rcvid, &info, sizeof(rb_obstacle_req_t))) break;
            pthread_mutex_lock(&lock);
            if (obs.stop != buf.obstacle.stop || obs.hdr.stamp_ns == 0)
                fprintf(stderr, "[decision] 장애물 %s (%.1f cm)\n",
                        buf.obstacle.stop ? "정지 요청" : "해제", buf.obstacle.distance_cm);
            obs = buf.obstacle;
            obs_count++;
            pthread_mutex_unlock(&lock);
            rb_reply_status(rcvid, EOK);
            break;

        case RB_MSG_RUN_CTRL:
            if (!rb_check_len(rcvid, &info, sizeof(rb_run_ctrl_t))) break;
            pthread_mutex_lock(&lock);
            run_enabled = buf.run.run ? 1 : 0;
            pthread_mutex_unlock(&lock);
            fprintf(stderr, "[decision] %s\n", buf.run.run ? "START" : "STOP (IDLE)");
            rb_reply_status(rcvid, EOK);
            break;

        case RB_MSG_DECISION_STATUS: {
            rb_decision_status_t s;
            memset(&s, 0, sizeof(s));
            rb_hdr_init(&s.hdr, RB_MSG_DECISION_STATUS, 0);
            pthread_mutex_lock(&lock);
            s.state = state;
            s.lane_age_ms = rb_age_ms(lane.hdr.stamp_ns);
            s.obstacle_age_ms = rb_age_ms(obs.hdr.stamp_ns);
            s.lane_valid = lane.valid; s.obstacle_stop = obs.stop;
            s.cmd_speed = cmd_speed; s.cmd_steer = cmd_steer;
            s.obstacle_cm = obs.distance_cm;
            s.lane_count = lane_count; s.obstacle_count = obs_count;
            s.drive_tx = drive_tx; s.drive_err = drive_err;
            pthread_mutex_unlock(&lock);
            MsgReply(rcvid, EOK, &s, sizeof(s));
            break;
        }
        default:
            MsgError(rcvid, ENOSYS);
        }
    }
}
