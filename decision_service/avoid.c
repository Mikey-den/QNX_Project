/*
 * avoid.c - 장애물 회피 (decision_service 의 loop 스레드 안에서 50Hz 로 부름)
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
 *   이 파일의 함수는 모두 dec_lock 을 잡은 상태에서 부름 (decision.h).
 */
#include <sys/stat.h>
#include "decision.h"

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


/* 회피 동작 상태 (dec_lock) */
static int      av;            /* 0 = 안 함, 1~5 단계 */
static float    av_ms;         /* 지금 단계에서 주행한 시간 (정지 중엔 안 셈) */
static uint64_t av_last_ns;    /* 직전 주행 주기 시각 (0 = 직전 주기는 정지) */
static int      near_n;        /* 초음파 근접 연속 횟수 */

void avoid_reset(void)
{
    av = 0;
    av_ms = 0;
    av_last_ns = 0;
    near_n = 0;
}

void avoid_on_obstacle(float cm)
{
    near_n = (av_trig_cm && cm > 0 && cm < av_trig_cm) ? near_n + 1 : 0;
}

void avoid_pause(void)    { av_last_ns = 0; }
int  avoid_enabled(void)  { return av_trig_cm != 0; }
int  avoid_active(void)   { return av != 0; }
int  avoid_speed(void)    { return av_speed; }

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
int avoid_conf_check(int force)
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

int avoid_state(void)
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
int avoid_step(float *steer)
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
