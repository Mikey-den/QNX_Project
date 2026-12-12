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
 * 장애물 회피 (12-11, -V 를 주면 켜짐. 끄면 예전처럼 장애물 앞에서 정지만)
 *
 *   사람이 정한 시간 동작 (12-11 run63 뒤 요청. 차선 추종으로 차로를 바꾸는 판·65도 판은 폐기).
 *   run66 (꺾기 0.5초, 직진 1초): 동작은 됐지만 한 번은 ④ 에서 상자에 11cm 까지 붙어 비상 정지
 *   -> 사람 요청으로 꺾기 1초, 직진 3초.
 *   run71 (45도 1초, 직진 3초): 직진 3초가 길어 장애물 뒤 다음 코너에서 트랙 밖으로 나감.
 *   -> 사람 요청으로 직진 1초, 각도 55도, "나간 만큼 들어오기": 오른쪽 배율(1.1)을 없애 왼쪽·오른쪽 같은 조향,
 *      ④ 는 ② 가 실제로 꺾은 시간만큼, ⑤ 는 ① 만큼 (①② 를 거울처럼 되돌림).
 *   12-11 사람 요청: 직진 없이 시험 (-X 0 = ③ 건너뜀: 왼쪽 1초 -> 오른쪽 2초 -> 왼쪽 1초, S 자로 원래 차로).
 *   12-11 사람 요청: 대시보드에서 단계마다 각도·시간을 바꿔 가며 바로 시험 -> ~/rb/avoid.conf (-P).
 *   ("나간 만큼 되돌림" 자동 계산은 없앰: 사람이 단계마다 정함)
 *
 *   초음파 < 시작 거리(cm) 2번 연속, 직선(|조향| < 0.35) 이면:
 *
 *     ① 왼쪽으로 A1 도를 T1 ms 동안 꺾으며 이동 (처음 꺾기)          AVOID_OUT
 *     ② 오른쪽으로 A2 도를 T2 ms (다시 일직선 = 왼쪽으로 비켜 남)   AVOID_OUT
 *     ③ 직진 S ms (0 = 건너뜀)                                        AVOID_PASS
 *     ④ 오른쪽으로 A3 도를 T3 ms (원래 차로로 복귀 꺾기)             AVOID_BACK
 *     ⑤ 왼쪽으로 A4 도를 T4 ms (다시 일직선 = 원래 차로)            AVOID_BACK
 *     ─▶ RUN (차선 추종)
 *   각도나 시간이 0 인 단계는 건너뜀.
 *
 *   avoid.conf (대시보드 '장애물 회피 설정' 에서 저장, 직접 고쳐도 됨):
 *     DIST=30 SPEED=70 A1=55 T1=1000 A2=55 T2=1000 S=0 A3=55 T3=1000 A4=55 T4=1000  (한 줄에 하나씩)
 *     1초마다 파일이 바뀌었는지 보고, 회피 동작 중이 아니면 바로 적용 (자율주행을 다시 켤 필요 없음).
 *     파일이 없거나 값이 빠지면 -V -W -Y -Z -X 값 (모든 꺾기 = -Y 도 -Z ms).
 *
 *   조향 값은 "T ms 동안 A 도 돌게" 계산: 각속도 = AVOID_YAW_K * 속도 * 조향 (도/초).
 *   AVOID_YAW_K 는 실제 주행 기록에서 잼: 바깥 차로 90도 코너 하나가 속도*|조향|*시간 합 55~60
 *   (run57, run58, run60) -> 약 1.5. 왼쪽·오른쪽 같은 계산 (TRIM 이 직진에서 좌우 차이를 이미 맞춤.
 *   예전엔 오른쪽을 1.1배 덜 꺾었는데, 그러면 ②④ 가 ①⑤ 보다 덜 돌아 나간 만큼 못 들어옴 -> 12-11 없앰).
 *   예) 55도, 1000ms, 속도 70 -> 조향 0.52. 1.0 을 넘으면 1.0 (그 각도까지 못 꺾음: 시간을 늘리거나 속도를 올릴 것).
 *   자이로가 없으니 실제 각도는 탑뷰로 보고 맞출 것.
 *
 *   동작 중에는 차선 인식(valid)을 보지 않음 (비스듬히 서면 차선이 안 보이는 게 정상). lane 메시지가 끊기면 정지.
 *   obstacle_mission 의 정지(가까운 거리, run_track 의 STOPCM)는 그대로 = 마지막 안전장치. 정지한 동안은 시간을
 *   세지 않음 (다시 출발하면 그 단계의 남은 시간부터). rbctl stop/start 하면 회피 상태는 처음으로.
 *
 *   -V cm     회피 시작 거리 (기본 0 = 회피 끔, run_track 기본 30). 0 이면 avoid.conf 가 있어도 회피 안 함
 *   -W speed  회피 동작 속도 (기본 70)
 *   -Y deg    꺾는 각도 기본값 (기본 55)
 *   -Z ms     꺾는 시간 기본값 (기본 1000)
 *   -X ms     직진 시간 기본값 (기본 0)
 *   -P 파일   단계별 설정 파일 (run_track: ~/rb/avoid.conf)
 *
 * 스레드
 *   main      (RB_PRIO_DECISION_MAIN) : 요청 수신
 *   loop      (RB_PRIO_DECISION_LOOP) : 50Hz 판단 + control 전송
 *   stopline  (RB_PRIO_DECISION_LOOP) : 100Hz 라인센서 조회 -> 정지선 카운트
 */
#include <sys/stat.h>
#include "rb_ipc.h"

#define STOPLINE_PERIOD_MS   10
#define STOPLINE_CONFIRM      2     /* 연속 밝음 횟수 */

static pthread_mutex_t lock = PTHREAD_MUTEX_INITIALIZER;

/* 설정 */
static int no_obstacle;
static int opt_target = 2, opt_ignore_ms = 3000, opt_gap_ms = 2500, opt_min_run_s = 20;
static int opt_bright = 4, opt_final_speed;
static int   opt_avoid_cm, opt_avoid_speed = 70, opt_turn_ms = 1000, opt_straight_ms = 0;
static const char *opt_conf;     /* -P avoid.conf */
static float opt_avoid_deg = 55.0f;

#define AVOID_STEER_MAX   0.35f   /* 이보다 크게 꺾는 중(코너)에는 회피 시작 안 함: 코너에서 바깥 칸막이를 장애물로 봄 */
#define AVOID_NEAR_N      2       /* 초음파 근접이 이만큼 연속이어야 회피 시작 (20Hz -> 0.1초) */
#define AVOID_YAW_K       1.5f    /* 도/초 per (속도*조향). 위 설명 */

/* 회피 단계: 0 = 안 함, 1~5 = 위 ①~⑤ */
#define AV_STEPS 5
static const char *av_name[AV_STEPS + 1] = { "-", "① 왼쪽 꺾기", "② 오른쪽 꺾기(일직선)", "③ 직진",
                                             "④ 오른쪽 꺾기(복귀)", "⑤ 왼쪽 꺾기(일직선)" };
/* 단계별 설정 (lock). [1]~[5] = ①~⑤. ③ 은 시간만 */
static float av_deg[AV_STEPS + 1];
static int   av_tms[AV_STEPS + 1];
static float av_st[AV_STEPS + 1];             /* 단계별 조향 (왼쪽 -, 오른쪽 +) */
static int   av_trig_cm, av_speed;            /* 시작 거리, 회피 속도 (avoid.conf 로 바뀜) */
/* 오른쪽 꺾기 세기 % (avoid.conf RK, 기본 100). 오른쪽 단계(②④) 조향 = 계산값 x RK/100.
 * 12-12 run111: 모든 단계 40도인데 ① 왼쪽은 반 차로만 비키고, ④ 오른쪽은 60도 넘게 돌아 트랙 밖을 보고,
 * ⑤ 왼쪽(같은 조향)으로 못 되돌려 차선 없음 정지 = 같은 조향이면 오른쪽이 1.5배 넘게 셈.
 * TRIM 1.0,0.9 로 오른쪽 바퀴 PWM 이 0.9배라, 오른쪽으로 꺾을 때 안쪽(오른쪽) 바퀴가 더 느려 거의 멈추는 쪽으로 감
 * (왼쪽으로 꺾을 땐 바깥쪽이 오른쪽 바퀴라 덜 셈) 탓으로 보임. 대시보드에서 바로 맞춤 */
static int   av_rk = 100;
static struct timespec conf_mtime;
static off_t conf_size = -1;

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
/* 장애물 회피 (lock) */
static int               av;            /* 0 = 안 함, 1~5 단계 */
static float             av_ms;         /* 지금 단계에서 주행한 시간 (정지 중엔 안 셈) */
static uint64_t          av_last_ns;    /* 직전 주행 주기 시각 (0 = 직전 주기는 정지) */
static int               near_n;        /* 초음파 근접 연속 횟수 */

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

static void start_run(int on)
{
    running = on;
    finished = 0;
    stoplines = 0;
    last_line_ns = 0;
    run_start_ns = on ? rb_now_ns() : 0;
    av = 0;
    av_ms = 0;
    av_last_ns = 0;
    near_n = 0;
}

/* 단계별 조향: "T ms 동안 A 도" (오른쪽 단계는 x RK/100). 1.0 넘으면 1.0. 설정을 log 에 한 줄로 */
static void avoid_apply(const char *src)
{
    static const int dir[AV_STEPS + 1] = { 0, -1, 1, 0, 1, -1 };
    char line[480];
    int n = snprintf(line, sizeof(line), "%dcm 안이면, 속도 %d, 오른쪽 세기 %d%% |", av_trig_cm, av_speed, av_rk);
    int clip = 0;
    for (int i = 1; i <= AV_STEPS; i++) {
        av_st[i] = 0;
        if (i == 3) {
            n += snprintf(line + n, sizeof(line) - n, " ③ 직진 %dms%s |", av_tms[3], av_tms[3] > 0 ? "" : "(건너뜀)");
            continue;
        }
        if (av_tms[i] > 0 && av_deg[i] > 0 && av_speed > 0) {
            float k = av_deg[i] / (AVOID_YAW_K * av_speed * (av_tms[i] / 1000.0f));
            if (dir[i] > 0) k *= av_rk / 100.0f;     /* 오른쪽 꺾기 세기 보정 */
            if (k > 1) { k = 1; clip = 1; }
            av_st[i] = dir[i] * k;
        }
        n += snprintf(line + n, sizeof(line) - n, " %s %.0f도 %dms 조향 %.2f%s |", av_name[i], av_deg[i], av_tms[i],
                      fabsf(av_st[i]), av_st[i] == 0 ? "(건너뜀)" : fabsf(av_st[i]) >= 1 ? "(최대!)" : "");
        if (n >= (int)sizeof(line)) n = sizeof(line) - 1;
    }
    fprintf(stderr, "[decision] 장애물 회피 설정 (%s): %s\n", src, line);
    if (clip)
        fprintf(stderr, "[decision]   !! 조향 1.0 에 막힌 단계는 그 각도까지 못 꺾음 (시간을 늘리거나 속도를 올릴 것)\n");
}

static int clampi(int v, int lo, int hi) { return v < lo ? lo : v > hi ? hi : v; }

/* avoid.conf 읽기: 바뀌었으면(또는 force) 적용하고 1. lock 잡은 상태, 회피 동작 중이 아닐 때만 부름 */
static int avoid_conf_check(int force)
{
    struct stat st;
    int have = opt_conf && stat(opt_conf, &st) == 0;
    if (!force) {
        if (!have) return 0;          /* 파일이 지워져도 마지막 값 유지 */
        if (st.st_size == conf_size && st.st_mtim.tv_sec == conf_mtime.tv_sec && st.st_mtim.tv_nsec == conf_mtime.tv_nsec)
            return 0;
    }
    /* 기본값 = 명령줄 */
    av_trig_cm = opt_avoid_cm;
    av_speed = opt_avoid_speed;
    for (int i = 1; i <= AV_STEPS; i++) { av_deg[i] = opt_avoid_deg; av_tms[i] = opt_turn_ms; }
    av_deg[3] = 0; av_tms[3] = opt_straight_ms;
    av_rk = 100;
    const char *src = "명령줄";
    FILE *f = have ? fopen(opt_conf, "r") : NULL;
    if (f) {
        char ln[96];
        while (fgets(ln, sizeof(ln), f)) {
            char key[8]; double v;
            if (ln[0] == '#' || sscanf(ln, " %7[A-Z0-9] = %lf", key, &v) != 2) continue;
            int iv = (int)(v + 0.5);
            if (!strcmp(key, "DIST"))       av_trig_cm = clampi(iv, 5, 150);
            else if (!strcmp(key, "SPEED")) av_speed = clampi(iv, 20, 255);
            else if (!strcmp(key, "S"))     av_tms[3] = clampi(iv, 0, 10000);
            else if (!strcmp(key, "RK"))    av_rk = clampi(iv, 30, 200);
            else if ((key[0] == 'A' || key[0] == 'T') && key[1] >= '1' && key[1] <= '4' && !key[2]) {
                int step = "\0\1\2\4\5"[key[1] - '0'];     /* A1/T1 -> ①, A2 -> ②, A3 -> ④, A4 -> ⑤ */
                if (key[0] == 'A') av_deg[step] = (float)clampi(iv, 0, 120);
                else               av_tms[step] = clampi(iv, 0, 5000);
            }
        }
        fclose(f);
        src = opt_conf;
    }
    if (have) { conf_mtime = st.st_mtim; conf_size = st.st_size; }
    if (!opt_avoid_cm) av_trig_cm = 0;           /* -V 0 이면 회피 끔 (obstacle 정지 거리도 회피 끈 값) */
    if (av_trig_cm) avoid_apply(src);
    return 1;
}

/* 이 단계는 할 게 없음 (시간 0, 또는 꺾기 각도 0) */
static int av_empty(int s) { return av_tms[s] <= 0 || (s != 3 && av_st[s] == 0); }
static int av_next(int from)
{
    int n = from + 1;
    while (n <= AV_STEPS && av_empty(n)) n++;
    return n > AV_STEPS ? 0 : n;
}

static int av_state(void)
{
    return av == 0 ? RB_STATE_RUN : av <= 2 ? RB_STATE_AVOID_OUT : av == 3 ? RB_STATE_AVOID_PASS : RB_STATE_AVOID_BACK;
}

/* lock 잡은 상태에서 호출 */
static void av_go(int next, const char *why)
{
    fprintf(stderr, "[decision] %6.1fs 회피 %s -> %s (%s)\n",
            run_start_ns ? rb_age_ms(run_start_ns) / 1000.0 : 0.0, av_name[av], av_name[next], why);
    av = next;
    av_ms = 0;
    if (next == 0) near_n = 0;
}

/* 회피 한 주기 (lock, 50Hz, 주행할 때만). 동작 중이면 *steer 를 정하고 1, 차선 추종이면 0 */
static int avoid_step(float *steer)
{
    uint64_t now = rb_now_ns();
    float dt_ms = av_last_ns ? (now - av_last_ns) / 1e6f : 0;
    if (dt_ms > 100) dt_ms = 100;
    av_last_ns = now;

    if (av == 0) {
        if (near_n < AVOID_NEAR_N || fabsf(lane.steer) >= AVOID_STEER_MAX)
            return 0;
        int n = av_next(0);
        if (!n) return 0;                              /* 모든 단계가 0 = 회피 안 함 (가까워지면 obstacle 정지) */
        av_go(n, "앞 장애물");
    } else {
        av_ms += dt_ms;
        if (av_ms >= av_tms[av]) {
            int n = av_next(av);                       /* 0 인 단계는 건너뜀 (예: 직진 0 -> ② 에서 바로 ④) */
            if (!n) { av_go(0, "원래 차로, 차선 추종"); return 0; }
            av_go(n, "시간");
        }
    }
    *steer = av_st[av];                                /* ③ 직진은 0 */
    return 1;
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
    if (la < 0 || la > RB_LANE_TIMEOUT_MS || (!lane.valid && av == 0))   /* 회피 동작 중엔 차선 인식 실패해도 계속 */
        return RB_STATE_STOP_NO_LANE;

    int sp = lane.speed < 0 ? 0 : lane.speed > 255 ? 255 : lane.speed;
    if (opt_final_speed > 0 && opt_target > 0 && stoplines >= opt_target - 1 && sp > opt_final_speed)
        sp = opt_final_speed;                     /* 마지막 구간 감속 */
    *steer = lane.steer;
    if (av_trig_cm && !no_obstacle && avoid_step(steer))
        sp = av_speed;                            /* 회피 동작: 고정 속도 */
    if (av == 0 && !lane.valid)                   /* 동작이 막 끝났는데 차선이 안 보이면 정지 */
        return RB_STATE_STOP_NO_LANE;
    *speed = (int16_t)sp;
    if (av != 0)
        return av_state();
    return rb_age_ms(run_start_ns) < opt_ignore_ms ? RB_STATE_START : RB_STATE_RUN;
}

/* 정지한 주기는 회피 시간에서 빼기 위해 (다음 주행 주기가 0 부터) */
static int decide(int16_t *speed, float *steer)
{
    int s = decide_inner(speed, steer);
    if (s != RB_STATE_AVOID_OUT && s != RB_STATE_AVOID_PASS && s != RB_STATE_AVOID_BACK)
        av_last_ns = 0;
    return s;
}

static void *loop_main(void *arg)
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

        pthread_mutex_lock(&lock);
        if (++conf_tick >= 1000 / RB_DECISION_PERIOD_MS) {   /* 1초마다 avoid.conf 확인 (동작 중엔 끝난 뒤 적용) */
            conf_tick = 0;
            if (av == 0 && opt_avoid_cm && !no_obstacle) avoid_conf_check(0);
        }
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
        c.mode  = (s == RB_STATE_RUN || s == RB_STATE_START || s == RB_STATE_AVOID_OUT ||
                   s == RB_STATE_AVOID_PASS || s == RB_STATE_AVOID_BACK) ? RB_DRIVE_RUN : RB_DRIVE_STOP;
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
    while ((opt = getopt(argc, argv, "aOL:I:G:T:B:A:V:W:Y:Z:X:P:")) != -1) {
        switch (opt) {
        case 'a': autostart = 1; break;
        case 'O': no_obstacle = 1; break;
        case 'L': opt_target = atoi(optarg); break;
        case 'I': opt_ignore_ms = atoi(optarg); break;
        case 'G': opt_gap_ms = atoi(optarg); break;
        case 'T': opt_min_run_s = atoi(optarg); break;
        case 'B': opt_bright = atoi(optarg); break;
        case 'A': opt_final_speed = atoi(optarg); break;
        case 'V': opt_avoid_cm = atoi(optarg); break;
        case 'W': opt_avoid_speed = atoi(optarg); break;
        case 'Y': opt_avoid_deg = (float)atof(optarg); break;
        case 'Z': opt_turn_ms = atoi(optarg); break;
        case 'X': opt_straight_ms = atoi(optarg); break;
        case 'P': opt_conf = optarg; break;
        default:
            fprintf(stderr, "사용법: %s [-a] [-O] [-L 정지선수] [-I 출발무시ms] [-G 재감지금지ms] "
                            "[-T 최소주행초] [-B 밝은센서수] [-A 마지막구간속도]\n"
                            "       [-V 회피거리cm] [-W 회피속도] [-Y 꺾는각도] [-Z 꺾는ms] [-X 직진ms] [-P avoid.conf]\n", argv[0]);
            return 1;
        }
    }
    if (no_obstacle)
        fprintf(stderr, "[decision] 경고: -O 장애물 판단을 끈 시험 모드\n");
    fprintf(stderr, "[decision] 도착: 정지선 %d개째 (출발 %dms 무시, 재감지 금지 %dms, 최소 %ds, 밝은 센서 %d개 이상)\n",
            opt_target, opt_ignore_ms, opt_gap_ms, opt_min_run_s, opt_bright);
    if (opt_avoid_cm && no_obstacle)
        fprintf(stderr, "[decision] -O 라서 장애물 회피도 꺼짐\n");
    else if (opt_avoid_cm)
        avoid_conf_check(1);      /* 설정 한 줄 출력. 이후 파일이 바뀌면 1초 안에 다시 읽음 */
    else
        fprintf(stderr, "[decision] 장애물 회피 꺼짐 (-V 없음): 장애물 앞에서 정지만\n");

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
            near_n = (av_trig_cm && obs.distance_cm > 0 && obs.distance_cm < av_trig_cm) ? near_n + 1 : 0;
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
