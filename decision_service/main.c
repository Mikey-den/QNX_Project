/*
 * decision_service (팀원 C) - 최종 판단 + 주행 단계
 *
 *   서버 이름 RB_NAME_DECISION. 미션들의 요청을 받아 두고, 50Hz 루프에서 최종 명령을 만들어
 *   control_service 로 보낸다. 정지 명령도 매 주기 보낸다 (control watchdog 이 살아 있게).
 *
 * 주행 단계 (코스: 오른쪽 정지선 출발 -> 바깥 트랙 반시계 한 바퀴 -> 같은 정지선 도착)
 *
 *   IDLE ──rbctl start──▶ START ──(출발 무시 시간 경과)──▶ RUN ──(정지선 N개째)──▶ FINISHED
 *                          (출발 정지선·횡단보도 무시)        │                     (정지 유지,
 *                                                              └ 장애물/차선 문제 시 정지      rbctl start 로 재시작)
 *
 * 판단 규칙 (위에서부터 먼저 걸리는 것이 이김 = 정지 우선)
 *   1. IDLE 또는 FINISHED                              -> 정지
 *   2. 장애물 요청이 없거나 RB_OBSTACLE_TIMEOUT_MS 초과 -> 정지 (장애물 미션이 죽어도 안전)
 *   3. 장애물 stop=1                                    -> 정지. stop=0 이 오면 자동 재출발
 *   4. 차선 요청이 없거나 만료 또는 valid=0             -> 정지
 *   5. 그 외                                             -> 차선 요청의 speed/steer 로 주행
 *
 * 정지선 감지 (stopline 스레드, 10ms 마다 sensor_service 조회)
 *   - 바닥 라인센서 중 -B 개 이상이 동시에 밝은 색(흰선) = "정지선 위". 바닥이 검으므로 line[i]==0 이 밝은 색.
 *   - 2회 연속(약 20ms) 밝아야 인정 (잡음 무시)
 *   - 한 번 센 뒤 -G ms 동안은 다시 세지 않음: 정지선 바로 뒤 횡단보도를 같은 사건으로 묶음
 *   - START 구간(출발 후 -I ms)에는 세지 않음: 출발할 때 밟고 있던 정지선·바로 앞 횡단보도
 *   - 출발 후 -T 초가 지나야 도착 인정 (잘못 세서 일찍 멈추는 것 방지)
 *
 * 옵션
 *   -a        시작하자마자 주행 (기본: rbctl start 를 받아야 주행)
 *   -O        장애물 미션 없이 시험 (규칙 2·3 끔) - 통합 시험 단계에서만!
 *   -L N      도착으로 볼 정지선 수 (기본 2, 0 = 도착 판단 안 함 = 계속 주행)
 *   -I ms     출발 무시 시간 (기본 3000)
 *   -G ms     정지선 한 번 센 뒤 다시 세지 않는 시간 (기본 2500)
 *   -T s      최소 주행 시간: 이보다 일찍 N개째를 만나도 도착으로 보지 않음 (기본 20)
 *   -B k      정지선으로 볼 밝은 센서 개수 (기본 4 = 4개 모두)
 *   -A speed  마지막 구간(N-1개째 이후) 최고 속도 제한, 도착 때 덜 밀리게 (기본 0 = 제한 없음)
 *
 * 스레드
 *   main      (RB_PRIO_DECISION_MAIN) : 요청 수신
 *   loop      (RB_PRIO_DECISION_LOOP) : 50Hz 판단 + control 전송
 *   stopline  (RB_PRIO_DECISION_LOOP) : 100Hz 라인센서 조회 -> 정지선 카운트
 */
#include "rb_ipc.h"

#define STOPLINE_PERIOD_MS   10
#define STOPLINE_CONFIRM      2     /* 연속 밝음 횟수 */

static pthread_mutex_t lock = PTHREAD_MUTEX_INITIALIZER;

/* 설정 */
static int no_obstacle;
static int opt_target = 2, opt_ignore_ms = 3000, opt_gap_ms = 2500, opt_min_run_s = 20;
static int opt_bright = 4, opt_final_speed;

/* 상태 (lock) */
static int               running;       /* rbctl start ~ stop/FINISHED */
static int               finished;
static uint64_t          run_start_ns;
static int               stoplines, on_line;
static uint64_t          last_line_ns;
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
    case RB_STATE_START:                 return "START";
    case RB_STATE_RUN:                   return "RUN";
    case RB_STATE_STOP_OBSTACLE:         return "STOP_OBSTACLE";
    case RB_STATE_STOP_NO_LANE:          return "STOP_NO_LANE";
    case RB_STATE_STOP_NO_OBSTACLE_DATA: return "STOP_NO_OBSTACLE_DATA";
    case RB_STATE_FINISHED:              return "FINISHED";
    default:                             return "?";
    }
}

static void start_run(int on)
{
    running = on;
    finished = 0;
    stoplines = 0;
    last_line_ns = 0;
    run_start_ns = on ? rb_now_ns() : 0;
}

/* lock 잡은 상태에서 호출 */
static int decide(int16_t *speed, float *steer)
{
    *speed = 0;
    *steer = 0;
    if (finished)
        return RB_STATE_FINISHED;
    if (!running)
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

    int sp = lane.speed < 0 ? 0 : lane.speed > 255 ? 255 : lane.speed;
    if (opt_final_speed > 0 && opt_target > 0 && stoplines >= opt_target - 1 && sp > opt_final_speed)
        sp = opt_final_speed;                     /* 마지막 구간 감속 */
    *speed = (int16_t)sp;
    *steer = lane.steer;
    return rb_age_ms(run_start_ns) < opt_ignore_ms ? RB_STATE_START : RB_STATE_RUN;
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
        int run_ms = running || finished ? rb_age_ms(run_start_ns) : 0;
        pthread_mutex_unlock(&lock);

        if (s != last_state) {
            fprintf(stderr, "[decision] %6.1fs 상태 %s -> %s\n", run_ms / 1000.0,
                    last_state < 0 ? "-" : state_name(last_state), state_name(s));
            last_state = s;
        }

        rb_hdr_init(&c.hdr, RB_MSG_DRIVE_CMD, seq++);
        c.mode  = (s == RB_STATE_RUN || s == RB_STATE_START) ? RB_DRIVE_RUN : RB_DRIVE_STOP;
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

static void *stopline_main(void *arg)
{
    (void)arg;
    rb_client_t sen = RB_CLIENT_INIT(RB_NAME_SENSOR);
    int streak = 0, last_err = 0;
    struct timespec next;
    rb_period_init(&next);

    for (;;) {
        rb_hdr_t q;
        rb_sensor_data_t d;
        rb_hdr_init(&q, RB_MSG_SENSOR_GET, 0);
        int rc = rb_client_send(&sen, &q, sizeof(q), &d, sizeof(d));
        if (rc && !last_err)
            fprintf(stderr, "[decision] sensor 조회 실패: %s - 정지선 감지 안 됨\n", strerror(rc));
        last_err = rc;

        int bright = 0;
        if (!rc && (d.flags & RB_SENSOR_F_LINE_OK))
            for (int i = 0; i < 4; i++)
                if (d.line[i] == 0)               /* 0 = 반사 있음 = 밝은 선 (바닥은 검정) */
                    bright++;
        streak = bright >= opt_bright ? streak + 1 : 0;

        pthread_mutex_lock(&lock);
        on_line = streak >= STOPLINE_CONFIRM;
        if (on_line && streak == STOPLINE_CONFIRM && running && !finished) {
            int32_t t = rb_age_ms(run_start_ns);
            int in_start = t < opt_ignore_ms;
            int in_gap = last_line_ns && rb_age_ms(last_line_ns) < opt_gap_ms;
            if (!in_start && !in_gap) {
                stoplines++;
                last_line_ns = rb_now_ns();
                fprintf(stderr, "[decision] %6.1fs 정지선 %d번째 (목표 %d)\n", t / 1000.0, stoplines, opt_target);
                if (opt_target > 0 && stoplines >= opt_target) {
                    if (t >= opt_min_run_s * 1000) {
                        finished = 1;
                        fprintf(stderr, "[decision] %6.1fs 도착! 정지\n", t / 1000.0);
                    } else {
                        fprintf(stderr, "[decision] 최소 주행 시간 %ds 전이라 도착으로 보지 않음\n", opt_min_run_s);
                    }
                }
            }
        }
        pthread_mutex_unlock(&lock);
        rb_period_wait(&next, STOPLINE_PERIOD_MS);
    }
    return NULL;
}

int main(int argc, char *argv[])
{
    int opt, autostart = 0;
    while ((opt = getopt(argc, argv, "aOL:I:G:T:B:A:")) != -1) {
        switch (opt) {
        case 'a': autostart = 1; break;
        case 'O': no_obstacle = 1; break;
        case 'L': opt_target = atoi(optarg); break;
        case 'I': opt_ignore_ms = atoi(optarg); break;
        case 'G': opt_gap_ms = atoi(optarg); break;
        case 'T': opt_min_run_s = atoi(optarg); break;
        case 'B': opt_bright = atoi(optarg); break;
        case 'A': opt_final_speed = atoi(optarg); break;
        default:
            fprintf(stderr, "사용법: %s [-a] [-O] [-L 정지선수] [-I 출발무시ms] [-G 재감지금지ms] "
                            "[-T 최소주행초] [-B 밝은센서수] [-A 마지막구간속도]\n", argv[0]);
            return 1;
        }
    }
    if (no_obstacle)
        fprintf(stderr, "[decision] 경고: -O 장애물 판단을 끈 시험 모드\n");
    fprintf(stderr, "[decision] 도착: 정지선 %d개째 (출발 %dms 무시, 재감지 금지 %dms, 최소 %ds, 밝은 센서 %d개 이상)\n",
            opt_target, opt_ignore_ms, opt_gap_ms, opt_min_run_s, opt_bright);

    rb_set_self(RB_PRIO_DECISION_MAIN, "main");
    name_attach_t *att = rb_server_attach(RB_NAME_DECISION);
    if (!att)
        return 1;
    if (autostart)
        start_run(1);

    pthread_t t;
    rb_thread_start(&t, RB_PRIO_DECISION_LOOP, loop_main, NULL, "loop");
    rb_thread_start(&t, RB_PRIO_DECISION_LOOP, stopline_main, NULL, "stopline");
    fprintf(stderr, "[decision] 시작 (%s)\n", autostart ? "자동 주행" : "IDLE, 'rbctl start' 로 시작");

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
            start_run(buf.run.run ? 1 : 0);
            pthread_mutex_unlock(&lock);
            fprintf(stderr, "[decision] %s\n", buf.run.run ? "START (새 주행)" : "STOP (IDLE)");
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
            s.run_ms = (running || finished) ? rb_age_ms(run_start_ns) : 0;
            s.stopline_count = (int16_t)stoplines;
            s.stopline_target = (int16_t)opt_target;
            s.on_line = (int16_t)on_line;
            pthread_mutex_unlock(&lock);
            MsgReply(rcvid, EOK, &s, sizeof(s));
            break;
        }
        default:
            MsgError(rcvid, ENOSYS);
        }
    }
}
