/*
 * decide.c - loop 스레드 (RB_PRIO_DECISION_LOOP, 50Hz): 최종 판단 -> control_service 로 주행 명령
 *
 *   매 주기 마지막 lane/obstacle 요청과 주행 단계를 보고 명령 하나를 만들어 control 로 보낸다.
 *   정지 명령도 매 주기 보낸다 (control watchdog 이 살아 있게).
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
 *   (장애물 회피 동작 중이면 avoid.c 가 조향을 정함)
 */
#include "decision.h"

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
    case RB_STATE_AVOID_OUT:             return "AVOID_OUT";
    case RB_STATE_AVOID_PASS:            return "AVOID_PASS";
    case RB_STATE_AVOID_BACK:            return "AVOID_BACK";
    default:                             return "?";
    }
}

/* dec_lock 잡고 부름 */
void start_run(int on)
{
    running = on;
    finished = 0;
    stoplines = 0;
    last_line_ns = 0;
    run_start_ns = on ? rb_now_ns() : 0;
    avoid_reset();
}

/* lock 잡은 상태에서 호출 */
static int decide_inner(int16_t *speed, float *steer)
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
    if (la < 0 || la > RB_LANE_TIMEOUT_MS || (!lane.valid && !avoid_active()))   /* 회피 동작 중엔 차선 인식 실패해도 계속 */
        return RB_STATE_STOP_NO_LANE;

    int sp = lane.speed < 0 ? 0 : lane.speed > 255 ? 255 : lane.speed;
    if (opt_final_speed > 0 && opt_target > 0 && stoplines >= opt_target - 1 && sp > opt_final_speed)
        sp = opt_final_speed;                     /* 마지막 구간 감속 */
    *steer = lane.steer;
    if (avoid_enabled() && !no_obstacle && avoid_step(steer))
        sp = avoid_speed();                           /* 회피 동작: 고정 속도 */
    if (!avoid_active() && !lane.valid)                  /* 동작이 막 끝났는데 차선이 안 보이면 정지 */
        return RB_STATE_STOP_NO_LANE;
    *speed = (int16_t)sp;
    if (avoid_active())
        return avoid_state();
    return rb_age_ms(run_start_ns) < opt_ignore_ms ? RB_STATE_START : RB_STATE_RUN;
}

/* 정지한 주기는 회피 시간에서 빼기 위해 (다음 주행 주기가 0 부터) */
static int decide(int16_t *speed, float *steer)
{
    int s = decide_inner(speed, steer);
    if (s != RB_STATE_AVOID_OUT && s != RB_STATE_AVOID_PASS && s != RB_STATE_AVOID_BACK)
        avoid_pause();
    return s;
}

void *loop_main(void *arg)
{
    (void)arg;
    rb_client_t ctl = RB_CLIENT_INIT(RB_NAME_CONTROL);
    uint32_t seq = 0;
    int last_state = -1, last_err = 0, conf_tick = 0;
    struct timespec next;
    rb_period_init(&next);

    for (;;) {
        rb_drive_cmd_t c;
        memset(&c, 0, sizeof(c));
        int16_t sp; float st;

        pthread_mutex_lock(&dec_lock);
        if (++conf_tick >= 1000 / RB_DECISION_PERIOD_MS) {   /* 1초마다 avoid.conf 확인 (동작 중엔 끝난 뒤 적용) */
            conf_tick = 0;
            if (!avoid_active() && opt_avoid_cm && !no_obstacle) avoid_conf_check(0);
        }
        int s = decide(&sp, &st);
        state = s; cmd_speed = sp; cmd_steer = st;
        int run_ms = running || finished ? rb_age_ms(run_start_ns) : 0;
        pthread_mutex_unlock(&dec_lock);

        if (s != last_state) {
            fprintf(stderr, "[decision] %6.1fs 상태 %s -> %s\n", run_ms / 1000.0,
                    last_state < 0 ? "-" : state_name(last_state), state_name(s));
            last_state = s;
        }

        rb_hdr_init(&c.hdr, RB_MSG_DRIVE_CMD, seq++);
        c.mode  = (s == RB_STATE_RUN || s == RB_STATE_START || s == RB_STATE_AVOID_OUT ||
                   s == RB_STATE_AVOID_PASS || s == RB_STATE_AVOID_BACK) ? RB_DRIVE_RUN : RB_DRIVE_STOP;
        c.speed = sp;
        c.steer = st;
        rb_reply_t r;
        int rc = rb_client_send(&ctl, &c, sizeof(c), &r, sizeof(r));
        pthread_mutex_lock(&dec_lock);
        drive_tx++;
        if (rc) drive_err++;
        pthread_mutex_unlock(&dec_lock);
        if (rc && !last_err)
            fprintf(stderr, "[decision] control 전송 실패: %s (control_service 실행 중?)\n", strerror(rc));
        if (!rc && last_err)
            fprintf(stderr, "[decision] control 연결됨\n");
        last_err = rc;

        rb_period_wait(&next, RB_DECISION_PERIOD_MS);
    }
    return NULL;
}
