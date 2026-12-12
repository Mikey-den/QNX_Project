/*
 * lane_mission (팀원 A, 통합 C) - 차선 인식 + 조향 제어
 *
 * 차로 모드 (노란선은 두 차로 사이 중앙선)
 *   OUTER 바깥 차로 (기본, 대회 코스): 노란선 = 왼쪽 경계, 흰선 = 오른쪽 경계
 *   INNER 안쪽 차로 (장애물 회피용)  : 흰선 = 왼쪽 경계, 노란선 = 오른쪽 경계
 *   바뀌는 것: 검출기의 첫 탐색 위치(노랑 25%/75%), 한쪽 선 추정 방향(노란선 ± 폭/2), 차로폭 모델(차로별)
 *   전환 방법: -T outer|inner (시작 시), decision 응답의 차로 명령 (주행 중, 회피용),
 *              -T auto (시험용: 차 가까이의 노란선이 화면 왼쪽 40% 안이면 바깥, 오른쪽 40% 안이면 안쪽, 8프레임 연속일 때)
 *
 * 흐름 (카메라 프레임마다)
 *   1. camera_service 구독 -> RB_PULSE_FRAME 펄스 -> rb_cam_read() 로 640x360 바로 선 영상 복사
 *   2. lane_preview (팀원 A 의 검출기): HSV 노랑/흰색 -> 24개 띠 sliding window -> 양쪽 경계 + 중앙 경로
 *   3. 목표 경로 결정 (mode)
 *        PAIR   : A 검출기가 양쪽 선으로 경로를 냄
 *        EST    : A 검출기가 한쪽 선으로 추정 (최근 0.5초 안에 양쪽을 봤을 때)
 *        YELLOW : (통합 추가) A 검출기가 포기했지만 노란선이 보임 -> 노란선 + 차로폭/2
 *        WHITE  : (통합 추가) 흰선만 보임 -> 흰선 - 차로폭/2
 *        HOLD   : 이번 프레임은 경로 없음 -> HOLD_MS 동안 직전 조향을 감속해서 유지 (횡단보도 등)
 *        NONE   : 경로 없음 -> valid=0 -> decision 이 정지
 *      차로폭은 양쪽 선이 함께 보일 때마다 "높이에 따른 직선"(원근)으로 학습한다.
 *      곡선에서 한쪽 선만 오래 보여도 계속 주행하기 위해서다.
 *      안전장치: 화면 아래가 밝으면(검은 바닥이 아니면) 트랙 아님 -> NONE,
 *                한쪽 선 모드는 끊김 없이 이어서 따라가는 중이거나, 마지막 양쪽 선 확인 후 -S ms 안에서만.
 *                한 프레임 사이 경로가 화면 폭 30% 넘게 튀면 버림.
 *   4. 조향: 경로 점들(앞쪽 구간 우선, 모자라면 화면 아래쪽부터)에 직선을 맞춰
 *        e    = 차 가까운 쪽(-e 높이, 기본 화면 80%)에서 경로가 화면 중앙에서 벗어난 정도 (-1 왼쪽 ~ +1 오른쪽)
 *               -> 차를 차로 중앙에 두는 항. (12-07 이전: 앞쪽 점들 평균 높이 = 더 먼 곳이라 코너를 일찍 돌았음)
 *        head = 먼 쪽(-a 높이, 기본 50%) - 가까운 쪽(LOOK_NEAR) 차이 (경로가 어느 쪽으로 기울었는지 = 코너 예측)
 *        I    = 직선 구간(|조향| 작고 양쪽 선이 보일 때)에서만 e 를 누적 -> 한쪽으로 계속 치우쳐 달리면 중앙으로 복귀
 *        steer = Kp*e + Kh*head + Ki*I + Kd*de/dt   (-1 ~ +1, + 가 오른쪽)
 *   5. 속도: base * (1 - Ks*|steer|), 한쪽 선 모드/HOLD 에서 추가 감속
 *   6. RB_MSG_LANE_REQ 를 decision_service 로 전송
 *
 * 옵션
 *   -s 속도   기본 속도 0~255 (기본 0 = 바퀴 안 돌림, 안전)
 *   -p Kp  -k Kh  -d Kd  -g Ks   제어 계수 (기본 1.0 / 0.3 / 0.05 / 0.5)
 *   -i Ki     중앙 복귀 적분 계수 (기본 0.3, 0 = 끔)
 *   -e 비율   중앙 오차 e 를 재는 높이 (화면 위 0 ~ 아래 1, 기본 0.80). 작을수록 멀리 봄 = 코너를 일찍 돎
 *   -a 비율   코너 예측(head)의 먼 쪽 높이 (기본 0.50). 작을수록 멀리 봄
 *   -z 값     코너 예측(head)이 이 값 이하면 무시 (기본 0.25). 클수록 코너를 늦게 꺾기 시작
 *   -c ms     코너 진입 지연: |head| 가 0.5 에 닿은 뒤 이만큼 코너 예측을 안 씀 (기본 150, 0 = 끔)
 *   -x 값     최대 조향 SMAX (기본 0.55). 경로가 많이 벗어나면(|e| 0.2 -> 0.5) 1.0 까지 자동으로 풂
 *   ※ 실제 트랙 값은 tools/track/run_track.sh 기본값이 넘겨준다 (여기 기본값과 다를 수 있음)
 *   -o 값     카메라가 정면에서 비뚤어진 만큼 e 보정 (-1~1, 기본 0)
 *   -S ms     경로를 놓쳤다가 한쪽 선으로 다시 잡을 때, 마지막 양쪽 선 확인 후 허용 시간 (기본 4000)
 *   -F 밝기   화면 아래쪽 평균 밝기가 이보다 밝으면 트랙 아님 (기본 150, 0~255)
 *   -T 모드   outer(기본) | inner | auto
 *   -l 파일   프레임마다 CSV 기록 (튜닝·재생 분석용)
 *   -r 폴더   주행 영상 저장 (프레임번호.jpg, CSV 의 frame 과 같은 번호)   -R 장수  초당 저장 장수 (기본 10)
 *   -v        프레임마다 화면 출력
 */
#include <math.h>
#include <signal.h>
#include "rb_ipc.h"
#include "lane_preview.h"
#include "lane_rec.h"

#define LOOK_NEAR   0.85f    /* 화면 높이 비율: 가까운 쪽 */
#define FIT_FAR     0.45f    /* 경로 직선 맞추기에 쓰는 가장 먼 높이 */
#define FIT_FAR_ONE 0.37f    /* 노란선을 잃은 코너(EST/한쪽 선)에서는 더 멀리까지 맞춰 코너를 일찍 꺾음 (run09: 0.30, run12 에서 조금 이르다 -> 0.37) */
#define NEAR_BAND   0.70f    /* e: 이 높이보다 아래(차에 가까운) 띠들의 경로를 직접 평균 (2개 이상일 때) */
#define I_LIMIT     0.3f     /* 적분 누적 한계 (기본 Ki 0.3 이면 조향 보정 최대 0.09) */
#define I_STEER_MAX 0.35f    /* 조향이 이보다 작을 때(직선)만 적분 누적 */
#define MIN_POINTS  3        /* 조향 계산에 필요한 경로 점 수 */
#define MAX_POINTS  8        /* 앞쪽 구간 점이 모자랄 때 화면 아래쪽부터 이만큼 사용 */
#define HOLD_MS     300
#define HOLD_CORNER_MS 700   /* 코너 도는 중(|조향| > 0.3) HOLD 시간 (12-11 run94) */
#define MOTION_MIN  1.0f     /* 경로 점의 프레임간 평균 이동(px, 지수평균)이 이보다 작으면 정지 중으로 봄 */
#define I_HEAD_MAX  0.15f    /* 코너 예측(head)이 이보다 크면 (코너·코너 직후) 적분 안 쌓음 */
/* 코너 늦게 진입·확 꺾기 (12-07 run15, run19):
 *   head_eff = sign(head) * max(0, |head| - HEAD_DZ) * (HEAD_A + HEAD_B*|head|)
 *   |head| 0.25 이하는 무시 (코너 초입에 미리 꺾지 않음, run19: 0.5초쯤 일찍 들어가 안쪽 노란선을 넘음)
 *   |head| 0.5 -> 0.35,  0.8 -> 1.07,  1.0 -> 1.73 (급하게 휘면 바로 끝까지 꺾음) */
#define HEAD_DZ     0.25f    /* 기본값, -z 로 바꿈 */
#define HEAD_A      0.5f
#define HEAD_B      1.8f
#define STEER_RELEASE 0.05f  /* 흰선만 보고 코너 도는 중엔 조향을 프레임당 이만큼만 풀어줌 (코너 끝까지 꺾음 유지) */
#define STEER_SLEW  1.4f     /* 조향 변화 한계 (초당). 0 -> 0.5 에 0.36초 (run33: 2.5 -> 2.0, run51: 0.2초 만에 최대로 꺾어 어색함 -> 1.4) */
/* 흰선만 보이는데 그 선이 화면 위쪽(FAR_ONLY_Y 위)에만 있으면 head 를 FAR_HEAD_MAX 까지만 믿음 (12-07 run20):
 * 멀리 가로로 누운 선은 원근 때문에 기울기가 크게 나와 코너를 실제보다 급하게 봄 -> 끝까지 1.3초 꺾어 안쪽 차로로 넘어감.
 * 선이 화면 아래까지 보이던 두 번째 코너는 head 0.3~0.78 로 -0.6~-0.7 꾸준히 꺾어 잘 돎 -> 같은 세기로 맞춤 */
#define WHITE_RELIEF_MAX  0.75f  /* 흰선 모드에서 많이 벗어났을 때 풀어주는 최대 조향 (다른 모드는 1.0) */
#define WHITE_RELIEF_RATE 0.6f   /* 그때 최대 조향이 늘어나는 속도 (초당). 0.5 -> 0.75 에 0.4초 */
#define FAR_ONLY_Y   0.70f
#define FAR_HEAD_MAX 0.75f
/* 코너 진입 지연 (12-07 run27, 탑뷰 영상): 노란선이 빠지고 바깥 흰선 곡선이 보이는 순간 바로 꺾어
 * 코너 4개 모두 안쪽 노란 곡선을 밟고 돎. |head| 가 CORNER_TRIG 에 닿은(크게 꺾기 시작할) 뒤 -c ms 동안은
 * 코너 예측을 안 씀 (직선 조향 유지) -> 그만큼 바깥으로 더 가서 꺾음.
 * 무시폭 아래로 CORNER_REARM_MS 동안 있어야 다음 코너로 봄 (코너 도중에 다시 멈칫하지 않게) */
#define CORNER_DELAY_MS 150      /* 기본값, -c 로 바꿈 (0 = 끔). run30/31: 앞으로 가며 도는 방식에선 300 이면 늦어 바깥선으로 감, run33: 0 이면 코너 꼭짓점에서 노란선 밟음 */
#define CORNER_TRIG     0.5f
#define CORNER_WAIT_MS  1000
#define CORNER_REARM_MS 500
#define JUMP_MAX    0.30f    /* 한쪽 선 모드에서 직전 목표보다 이만큼(화면 폭 비율) 넘게 튀면 버림 */
/* 속도에 맞춘 시간 값 (12-11 run76·run93, SPEED 120): 위 시간 값(조향 변화 STEER_SLEW, 코너 진입 지연 -c,
 * 조향 풀기 STEER_RELEASE, 흰선 비상 조향 풀기 WHITE_RELIEF_RATE)은 SPEED 85 에서 맞춘 값(v1).
 * 120 이면 같은 시간에 1.4배 더 가서 코너를 늦게 꺾음 -> 흰선이 화면 밖으로 빠져 HOLD 뒤 차선 없음 정지(run93),
 * 또는 바깥으로 밀려 비상 조향 뒤 과회전(run76). 대시보드에서 CDELAY KS SMAX 를 바꿔도 조향 변화 한계(초당 1.4)에
 * 막혀 차이가 거의 없었음 -> 속도가 CORNER_REF_SPEED 보다 크면 "같은 거리에서 같은 만큼" 되게 속도 비율로 키움
 * (85 이하는 v1 과 똑같음) */
#define CORNER_REF_SPEED 85.0f
/* 코너 출구 감쇠 (12-12 run104): |직전 조향| > EXIT_STEER_MIN 이고 e 가 초당 EXIT_DE_MIN 넘게 0 쪽으로 줄면
 * 조향 += EXIT_KD * (de/dt - EXIT_DE_MIN), 최대 EXIT_DAMP_MAX. 이때는 흰선 모드 천천히 풀기(STEER_RELEASE)도 안 씀 */
#define EXIT_STEER_MIN 0.25f
#define EXIT_DE_MIN    0.5f
#define EXIT_KD        0.15f
#define EXIT_DAMP_MAX  0.4f
/* 코너 출구 오른쪽 치우침 (12-12 run105): 출구 감쇠 뒤 출구 e 는 +0.47 -> +0.24 로 줄었지만 탑뷰에선 거의 모든 코너 출구에서
 * 안쪽(왼쪽) 뒷바퀴가 노란선을 밟음. 차 카메라로 보면 출구에서 차가 차로 가운데보다 왼쪽으로 폭의 5~10%, 아직 비스듬함
 * (head -0.2, 무시폭 0.25 안이라 조향에 안 들어감) -> 차 폭이 차로의 절반쯤이라 안쪽 바퀴가 선에 걸림.
 * 탑뷰 확대(영상 19.0~19.8초): 코너 후반부터 출구 뒤 0.8초까지 왼쪽 바퀴가 노란선 위 = 코너 안쪽을 파고든 채 나옴.
 * 코너가 전부 왼쪽이므로, 흰선만 보고 도는 동안과 그 뒤 EXIT_BIAS_MS 동안 목표를 오른쪽으로 EXIT_BIAS (화면 반폭 비율,
 * 0.08 = 약 26px = LOOKE 높이 차로 폭의 6%, 조향으로는 KP 1.0 x 0.08) 옮김. 프레임당 0.02 씩 넣고 0.01 씩 뺌.
 * 단 꺾어 들어가는 중(흰선 모드에서 e 가 바깥쪽으로 커지는 중)엔 프레임당 0.04 씩 빨리 뺌: 직선이 짧아 앞 코너의 치우침이
 * 다음 코너 진입까지 남으면 진입 조향이 0.06~0.1 줄어 run96 처럼 늦게 꺾임 (재생 비교에서 확인) */
#define EXIT_BIAS      0.08f
/* 코너 출구 빨리 풀기 (12-12 run106): 랩마다 같은 코너(4번째) 출구에서 e +0.25~+0.68 (탑뷰 노란선 위).
 * 흰선을 0.3초 놓쳤다 다시 잡으면 e -0.76 -> 0 으로 0.35초 만에 줄어 계산한 조향(P+head+감쇠)은 0 근처인데,
 * 실제 조향은 변화 한계(초당 1.98 = 프레임당 0.07)에 막혀 0.2~0.35 늦게 풀림 -> e 0 일 때 -0.40, +0.43 까지 넘어감.
 * 출구 감쇠가 목표만 바꾸고 이 한계는 그대로라 효과가 반쯤이었음.
 * 꺾던 쪽에서 0 쪽으로 풀 때(|직전 조향| > EXIT_STEER_MIN, 출구 감쇠 중이거나 e 가 조향 반대쪽 = 차가 이미 경로 안쪽)는
 * 변화 한계를 EXIT_SLEW_X 배로, 0 까지만 (0 을 넘어 반대로 꺾는 건 원래 속도) */
#define EXIT_SLEW_X    2.0f
#define EXIT_BIAS_MS   1000
#define EXIT_BIAS_IN   0.02f
#define EXIT_BIAS_OUT  0.01f
#define EXIT_BIAS_DROP 0.04f
static float vscale = 1.0f;          /* max(1, SPEED / CORNER_REF_SPEED), 시작할 때 계산 (코너 속도 상한이 걸려도 그대로, 12-12) */
/* 코너 속도 상한 -C (12-11 run95, SPEED 120): 시간 값만 키워선 모자람 -> 늦게 들어가 바깥으로 밀리고(e -1.8)
 * 코너를 나오며 노란선 쪽으로 크게 흔들림(e +0.8, 두 번째 코너 뒤 +1.4 로 넘어가 정지). 85 에서 맞춘 코너는 잘 돌았으므로
 * 코너가 보이면(|head| > 무시폭, 흰선만/HOLD, |조향| > 0.25, |e| > 0.3) 기준 속도를 -C(기본 85)로 낮추고,
 * 이 조건이 CSLOW_CALM_MS 동안 없으면 다시 SPEED. 코너는 v1 과 같은 속도·시간 값으로 돎. 0 = 끔 */
#define CSLOW_CALM_MS 400
#define CSLOW_HEAD    0.15f   /* 이보다 휘면 감속 시작 (조향 쪽 무시폭 0.25 보다 작게, 12-12 run96) */
static int   opt_cspeed = 0;

enum { M_NONE, M_PAIR, M_EST, M_YELLOW, M_WHITE, M_HOLD };
static const char *mode_name[] = { "NONE", "PAIR", "EST", "YELLOW", "WHITE", "HOLD" };

static int   opt_speed = 0, opt_verbose;
static int   opt_single_ms = 4000, opt_floor_max = 150;
static float opt_kp = 1.0f, opt_kh = 0.3f, opt_kd = 0.05f, opt_ks = 0.5f, opt_offset = 0, opt_ki = 0.3f;
static float opt_look_e = 0.80f, opt_look_far = 0.50f, opt_head_dz = HEAD_DZ, opt_smax = 0.55f;
static const char *opt_log, *opt_rec;
static int   opt_rec_fps = 10, opt_corner_ms = CORNER_DELAY_MS;
static volatile sig_atomic_t quit;
static void on_signal(int s) { quit = s; }

/* ---------------- 차로 모드 ----------------
 *   OUTER (바깥 차로, 기본): 왼쪽 경계 = 노란선, 오른쪽 경계 = 흰선(바깥)
 *   INNER (안쪽 차로)      : 왼쪽 경계 = 흰선(안쪽), 오른쪽 경계 = 노란선
 * 노란선은 두 차로 사이 중앙선이라 어느 쪽에서든 항상 보인다. 모드에 따라 "어느 쪽 경계인지"만 뒤집는다. */
enum { LANE_OUTER = 0, LANE_INNER = 1 };
static const char *lane_name[] = { "OUTER", "INNER" };
static int lane = LANE_OUTER;      /* 지금 따라가는 차로 */

/* ---------------- 차로폭 모델: 폭(y) = wa + wb*y (픽셀), 차로마다 따로 ---------------- */
static float wa[2], wb[2];
static int   learned[2];
static int   img_h = 360;

/* 노란선 기준 반대쪽 경계까지의 방향: 바깥 차로면 흰선이 오른쪽(+), 안쪽 차로면 왼쪽(-) */
static float side(void) { return lane == LANE_OUTER ? 1.0f : -1.0f; }

/* 높이 y 에서 차로폭으로 인정할 최소값 (픽셀).
 * 12-07 실트랙 측정(카메라 상하 128~130°): 차로폭/화면폭 = 0.68(y=0.23H) 0.79(0.39H) 0.94(0.56H),
 * 그보다 아래는 차로가 화면보다 넓어 양쪽 선이 함께 안 보임.
 * 바닥 반사광을 흰선으로 잡았을 때는 0.3~0.4 로 좁게 나왔고, 그 폭으로 노란선 + 폭/2 를 따라가서
 * 차가 노란선에 붙어 달리고 코너를 안쪽으로 파고들었다 -> 실측의 약 절반보다 좁은 쌍은 차로로 보지 않음 */
static float min_width(float y, int w) { return w * (0.25f + 0.45f * y / img_h); }

static float width_at(float y, int w)
{
    float d = wa[lane] + wb[lane] * y, lo = min_width(y, w);
    return d < lo ? lo : d > w * 1.6f ? w * 1.6f : d;
}

/* 노란선 오검출 (12-07 run12): 어두운 바닥에서 카메라 색 잡음이 노란색으로 잡혀 화면 가운데에 점이 흩어짐.
 * 진짜 선은 띠마다 x 가 조금씩 변하지만, 잡음은 띠마다 크게 튄다.
 * 이웃 띠(2칸 이내) 사이 x 변화가 띠당 화면 폭 6% 를 넘는 쌍이 정상 쌍보다 많으면 (또는 2개 이상이고 절반 이상) 1 */
static int yellow_erratic(const lane_result_t *r, int w)
{
    int good = 0, bad = 0, pb = -1;
    for (int b = 0; b < LANE_BANDS; b++) {
        if (!isfinite(r->yellow_x[b])) continue;
        if (pb >= 0 && b - pb <= 2) {
            if (fabsf(r->yellow_x[b] - r->yellow_x[pb]) / (b - pb) > w * 0.06f) bad++;
            else good++;
        }
        pb = b;
    }
    return bad > good || (bad >= 2 && bad * 2 >= good);
}

/* A 검출기의 양쪽 선 쌍 중 너무 좁은(오검출) 띠가 더 많으면 1 */
static int pairs_too_narrow(const lane_result_t *r, int w)
{
    int ok = 0, bad = 0;
    for (int b = 0; b < LANE_BANDS; b++) {
        float yl = r->yellow_x[b], xr = r->white_x[b];
        if (!isfinite(yl) || !isfinite(xr)) continue;
        if (side() * (xr - yl) < min_width(r->band_y[b], w)) bad++; else ok++;
    }
    return bad > ok;
}

static void learn_width(const lane_result_t *r, int w, int h)
{
    double sy = 0, sd = 0, syy = 0, syd = 0, ymin = 1e9, ymax = -1e9;
    int n = 0;
    for (int b = 0; b < LANE_BANDS; b++) {
        float yl = r->yellow_x[b], xr = r->white_x[b], y = r->band_y[b];
        if (!isfinite(yl) || !isfinite(xr)) continue;
        float d = side() * (xr - yl);                       /* 지금 차로에서의 차로폭 (양수여야 정상) */
        if (d < min_width(y, w) || d > w * 1.3f) continue; /* 흰선이 맞는 쪽에 있고 그럴듯한 폭만 */
        sy += y; sd += d; syy += (double)y * y; syd += (double)y * d; n++;
        if (y < ymin) ymin = y;
        if (y > ymax) ymax = y;
    }
    if (n < 3 || ymax - ymin < h * 0.15) return;
    double den = n * syy - sy * sy;
    if (fabs(den) < 1e-6) return;
    float b1 = (float)((n * syd - sy * sd) / den), a1 = (float)((sd - b1 * sy) / n);
    if (b1 <= 0) return;                                    /* 아래로 갈수록 넓어야 정상 */
    if (!learned[lane]) { wa[lane] = a1; wb[lane] = b1; learned[lane] = 1; }
    else { wa[lane] = wa[lane] * 0.7f + a1 * 0.3f; wb[lane] = wb[lane] * 0.7f + b1 * 0.3f; }
}

/* 차로 모드 바꾸기: 검출기의 탐색 방향과 경로 추적을 새로 시작.
 * 새 차로의 폭을 아직 모르면 다른 차로의 폭으로 시작 (회피로 처음 넘어갈 때도 한쪽 선 추정이 되도록) */
static void set_lane(lane_preview_t *det, int new_lane, double t_s, const char *why)
{
    if (new_lane == lane)
        return;
    lane = new_lane;
    lane_preview_set_layout(det, lane == LANE_OUTER);
    if (!learned[lane] && learned[!lane]) {
        wa[lane] = wa[!lane]; wb[lane] = wb[!lane]; learned[lane] = 1;
    }
    fprintf(stderr, "[lane] %7.2fs 차로 모드 -> %s (%s)\n", t_s, lane_name[lane], why);
}

/* 자동 모드(시험용): 화면 아래쪽(차 가까이)에서 노란선이 왼쪽에 있으면 바깥, 오른쪽이면 안쪽 차로.
 * 노란선이 보일 때만 판단. -1 = 판단 불가 */
static int guess_lane(const lane_result_t *r, int w)
{
    float sum = 0;
    int n = 0;
    for (int b = 0; b < LANE_BANDS && b < 10; b++)            /* 아래쪽 10개 띠 */
        if (isfinite(r->yellow_x[b])) { sum += r->yellow_x[b]; n++; }
    if (n < 3)
        return -1;
    float x = sum / n;
    if (x < w * 0.40f) return LANE_OUTER;
    if (x > w * 0.60f) return LANE_INNER;
    return -1;
}

/* 화면 아래쪽 40% 평균 밝기 (0~255). 검은 트랙 바닥이면 낮다 */
static int floor_luma(const uint8_t *img, int w, int h, int stride)
{
    long sum = 0, n = 0;
    for (int y = h * 6 / 10; y < h; y += 4)
        for (int x = 0; x < w; x += 4) {
            const uint8_t *p = img + (size_t)y * stride + (size_t)x * 3;
            sum += (p[0] * 77 + p[1] * 150 + p[2] * 29) >> 8;
            n++;
        }
    return n ? (int)(sum / n) : 0;
}

/* ---------------- 띠별 목표 중앙 c[b] 와 mode ---------------- */
/* 직전 경로 직선 x = a + b*y 에서 후보 경로 점들까지의 평균 거리 (점 없으면 큰 값) */
static float dist_to_line(const lane_result_t *r, const float cand[LANE_BANDS], const float line[2])
{
    float s = 0;
    int n = 0;
    for (int b = 0; b < LANE_BANDS; b++)
        if (isfinite(cand[b])) { s += fabsf(cand[b] - (line[0] + line[1] * r->band_y[b])); n++; }
    return n ? s / n : 1e9f;
}

/* prev_line: 직전 프레임(HOLD_MS 안)의 경로 직선 {a, b}, 없으면 NULL */
static int build_path(const lane_result_t *r, int w, float c[LANE_BANDS], const float *prev_line)
{
    for (int b = 0; b < LANE_BANDS; b++) c[b] = NAN;
    if (!r->bands_ok)
        return M_NONE;
    if (r->valid && !pairs_too_narrow(r, w)) {
        for (int b = 0; b < LANE_BANDS; b++) c[b] = r->center_x[b];
        return r->estimated ? M_EST : M_PAIR;
    }
    if (!learned[lane])
        return M_NONE;                       /* 차로폭을 아직 모르면 한쪽 선으로 추정 불가 */
    /* 한쪽 선 모드: 노란선 우선 (중앙선이라 어느 차로에서든 보이고, 흰 무늬와 헷갈리지 않음)
     *   바깥 차로: 중앙 = 노란선 + 폭/2 (오른쪽으로),  흰선 - 폭/2
     *   안쪽 차로: 중앙 = 노란선 - 폭/2 (왼쪽으로),    흰선 + 폭/2 */
    int ny = 0, nw = 0;
    float cy[LANE_BANDS], cw[LANE_BANDS];
    for (int b = 0; b < LANE_BANDS; b++) {
        float half = side() * width_at(r->band_y[b], w) * 0.5f;
        cy[b] = cw[b] = NAN;
        if (isfinite(r->yellow_x[b])) { cy[b] = r->yellow_x[b] + half; ny++; }
        if (isfinite(r->white_x[b]))  { cw[b] = r->white_x[b]  - half; nw++; }
    }
    float *pick = NULL;
    int mode = M_NONE;
    if (ny >= MIN_POINTS)      { pick = cy; mode = M_YELLOW; }
    else if (nw >= MIN_POINTS) { pick = cw; mode = M_WHITE; }
    /* 둘 다 보이는데 노란선 경로만 직전 경로에서 크게 벗어나면 흰선을 따름 (12-07 run13 두 번째 코너:
     * 바닥의 붉은 반사광이 가지런한 노란 점으로 잡혀 오른쪽으로 꺾음 -> 바깥 흰선을 넘어 정지) */
    if (mode == M_YELLOW && nw >= MIN_POINTS && prev_line) {
        float dy = dist_to_line(r, cy, prev_line), dw = dist_to_line(r, cw, prev_line);
        if (dy > dw + w * 0.10f && dy > w * 0.15f) { pick = cw; mode = M_WHITE; }
    }
    /* 노란 점은 몇 개뿐인데 흰선은 길게 잘 보이면 흰선을 따름 (12-07 run41 두 번째 코너: 바깥으로 밀려 트랙 밖 바닥을
     * 보자 타일 반사가 노란 점 5개로 잡히고 흰선 17~19점은 무시 -> 오른쪽으로 꺾어 트랙 이탈) */
    if (mode == M_YELLOW && ny <= 6 && nw >= 9 && nw >= 3 * ny) { pick = cw; mode = M_WHITE; }
    if (!pick)
        return M_NONE;
    for (int b = 0; b < LANE_BANDS; b++)
        if (isfinite(pick[b]) && pick[b] > -w * 0.5f && pick[b] < w * 1.5f)
            c[b] = pick[b];
    return mode;
}

/* 경로 점들에 x = a + b*y 직선 맞추기. 앞쪽 구간 점이 모자라면 화면 아래(차에 가까운 쪽)부터.
 * 쓴 점 수와 그 점들의 평균 y 를 돌려준다 */
static int fit_path(const lane_result_t *r, const float c[LANE_BANDS], int h, float fit_far,
                    float *a, float *bb, float *ymean)
{
    int use[LANE_BANDS], n = 0;
    for (int b = 0; b < LANE_BANDS; b++) {
        float y = r->band_y[b];
        if (isfinite(c[b]) && y <= h * LOOK_NEAR + 1 && y >= h * fit_far - 1) use[n++] = b;
    }
    if (n < MIN_POINTS) {
        n = 0;
        for (int b = 0; b < LANE_BANDS && n < MAX_POINTS; b++)     /* b=0 이 화면 맨 아래 */
            if (isfinite(c[b])) use[n++] = b;
    }
    if (n < 2) return n;
    double sy = 0, sx = 0, syy = 0, sxy = 0;
    for (int i = 0; i < n; i++) {
        float y = r->band_y[use[i]], x = c[use[i]];
        sy += y; sx += x; syy += (double)y * y; sxy += (double)y * x;
    }
    double den = n * syy - sy * sy;
    if (fabs(den) < 1e-6) return 0;
    *bb = (float)((n * sxy - sy * sx) / den);
    *a  = (float)((sx - *bb * sy) / n);
    *ymean = (float)(sy / n);
    return n;
}

int main(int argc, char *argv[])
{
    int opt, opt_auto = 0;
    while ((opt = getopt(argc, argv, "s:p:k:d:g:o:S:F:l:vT:i:e:a:r:R:z:c:x:C:")) != -1) {
        switch (opt) {
        case 'T':
            if (!strcmp(optarg, "inner")) lane = LANE_INNER;
            else if (!strcmp(optarg, "auto")) opt_auto = 1;
            else if (strcmp(optarg, "outer")) { fprintf(stderr, "-T outer|inner|auto\n"); return 1; }
            break;
        case 's': opt_speed = atoi(optarg); break;
        case 'p': opt_kp = (float)atof(optarg); break;
        case 'k': opt_kh = (float)atof(optarg); break;
        case 'd': opt_kd = (float)atof(optarg); break;
        case 'g': opt_ks = (float)atof(optarg); break;
        case 'o': opt_offset = (float)atof(optarg); break;
        case 'S': opt_single_ms = atoi(optarg); break;
        case 'F': opt_floor_max = atoi(optarg); break;
        case 'l': opt_log = optarg; break;
        case 'v': opt_verbose = 1; break;
        case 'i': opt_ki = (float)atof(optarg); break;
        case 'e': opt_look_e = (float)atof(optarg); break;
        case 'a': opt_look_far = (float)atof(optarg); break;
        case 'r': opt_rec = optarg; break;
        case 'R': opt_rec_fps = atoi(optarg); break;
        case 'z': opt_head_dz = (float)atof(optarg); break;
        case 'c': opt_corner_ms = atoi(optarg); break;
        case 'x': opt_smax = (float)atof(optarg); break;
        case 'C': opt_cspeed = atoi(optarg); break;
        default:
            fprintf(stderr, "사용법: %s [-s 속도] [-p Kp] [-k Kh] [-d Kd] [-g Ks] [-o 중앙보정] "
                            "[-S 한쪽선ms] [-F 바닥밝기] [-T outer|inner|auto] [-l 기록.csv] [-v]\n"
                            "       [-i Ki] [-e e높이] [-a 먼쪽높이] [-r 영상폴더] [-R 초당장수] [-z 코너무시폭] [-c 코너지연ms] [-x 최대조향]\n", argv[0]);
            return 1;
        }
    }
    if (opt_look_e < 0.3f || opt_look_e > 0.98f) opt_look_e = 0.80f;
    if (opt_smax <= 0.1f || opt_smax > 1.0f) opt_smax = 1.0f;
    if (opt_look_far < 0.2f || opt_look_far > opt_look_e - 0.1f) opt_look_far = 0.50f;
    rb_set_self(RB_PRIO_LANE, "main");
    signal(SIGINT, on_signal);
    signal(SIGTERM, on_signal);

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
    int W = (int)ci.width, H = (int)ci.height;
    img_h = H;
    lane_preview_t *det = lane_preview_create(W, H);
    lane_preview_set_layout(det, lane == LANE_OUTER);
    uint8_t *img = malloc(RB_CAM_MAX_BYTES), *mask = malloc((size_t)W * H * 3), *ovl = malloc((size_t)W * H * 3);
    if (!det || !img || !mask || !ovl) {
        fprintf(stderr, "[lane] 메모리 부족\n");
        return 1;
    }
    FILE *log = opt_log ? fopen(opt_log, "w") : NULL;
    if (opt_log && !log)
        fprintf(stderr, "[lane] 기록 파일 %s 열기 실패: %s\n", opt_log, strerror(errno));
    if (log) {
        fprintf(log, "frame,t_ms,mode,valid,est,pairs,ypts,wpts,n,e,head,steer,speed,conf,proc_ms,floor,lane");
        for (int b = 0; b < LANE_BANDS; b++) fprintf(log, ",y%d", b);
        for (int b = 0; b < LANE_BANDS; b++) fprintf(log, ",w%d", b);
        for (int b = 0; b < LANE_BANDS; b++) fprintf(log, ",c%d", b);
        fprintf(log, ",integ,motion\n");
    }
    if (opt_cspeed <= 0 || opt_cspeed >= opt_speed) opt_cspeed = 0;
    vscale = opt_speed > CORNER_REF_SPEED ? opt_speed / CORNER_REF_SPEED : 1.0f;
    if (vscale > 1.0f)
        fprintf(stderr, "[lane] 속도 %d > %.0f: 시간 값 %.2f배 (조향 변화 초당 %.2f, 코너 진입 지연 %dms -> %dms)\n",
                opt_speed, CORNER_REF_SPEED, vscale, STEER_SLEW * vscale, opt_corner_ms, (int)(opt_corner_ms / vscale + 0.5f));
    if (opt_cspeed)
        fprintf(stderr, "[lane] 코너 속도 상한 %d (코너가 보이면 기준 속도 %d -> %d, %dms 조용하면 복귀)\n",
                opt_cspeed, opt_speed, opt_cspeed, CSLOW_CALM_MS);
    fprintf(stderr, "[lane] 시작: %dx%d, 차로 %s%s, speed=%d Kp=%.2f Kh=%.2f Ki=%.2f Kd=%.2f Ks=%.2f, e높이 %.2f 먼쪽 %.2f, "
                    "코너무시폭 %.2f, 코너지연 %dms, 최대조향 %.2f, 중앙보정 %+.3f, 한쪽선 %dms, 바닥밝기<=%d%s%s\n",
            W, H, lane_name[lane], opt_auto ? " (자동 전환)" : "", opt_speed, opt_kp, opt_kh, opt_ki, opt_kd, opt_ks,
            opt_look_e, opt_look_far, opt_head_dz, opt_corner_ms, opt_smax, opt_offset, opt_single_ms, opt_floor_max, log ? ", 기록 " : "", log ? opt_log : "");
    if (opt_rec)
        lane_rec_start(opt_rec, opt_rec_fps);
    int vote_lane = -1, vote_n = 0, switch_grace = 0;

    uint32_t seq = 0, last_frame = UINT32_MAX;
    uint64_t t0 = 0, last_good_ns = 0, last_pair_ns = 0, prev_stamp = 0;
    uint64_t calm_ns = 0, corner_ns = 0, entry_ns = 0; /* 코너 진입 지연 상태 */
    int cslow = 0; uint64_t cslow_calm_ns = 0;          /* 코너 속도 상한 상태 */
    int corner_armed = 0, in_entry = 0;
    float prev_e = 0, last_steer = 0, prev_mid_x = W * 0.5f, integ = 0, smax_cur = opt_smax;
    float de_f = 0;                                     /* 출구 감쇠용 de/dt (지수평균) */
    float exit_bias = 0; uint64_t last_white_ns = 0;    /* 코너 출구 오른쪽 치우침 */
    int have_steer = 0;
    int last_err = 0, last_mode = -1, have_prev_e = 0;
    /* 직전 경로 직선 (한쪽 선 고를 때 기준) 과 정지 판단 (정지 중엔 적분을 쌓지 않음: 12-07 run13 에서
     * 출발 전·장애물 정지 동안 적분이 ±0.3 까지 쌓여 첫 코너는 안쪽으로, 두 번째 코너는 덜 꺾음) */
    float prev_line[2] = { 0, 0 }, prev_c[LANE_BANDS], motion = 0;
    int have_line = 0, have_prev_c = 0;
    unsigned mode_count[6] = { 0 };

    while (!quit) {
        struct _pulse p;
        if (MsgReceivePulse(chid, &p, sizeof(p), NULL) == -1 || p.code != RB_PULSE_FRAME)
            continue;
        rb_cam_meta_t m;
        if (rb_cam_read(shm, img, RB_CAM_MAX_BYTES, &m) != 0 || m.frame_no == last_frame)
            continue;
        if ((int)m.width != W || (int)m.height != H)
            continue;
        last_frame = m.frame_no;
        if (!t0) t0 = m.stamp_ns;

        uint64_t tp = rb_now_ns();
        lane_result_t r;
        lane_preview_process_at(det, img, W, H, m.upright ? 0 : 1, mask, ovl, &r, m.stamp_ns / 1e6);
        int fl = floor_luma(img, W, H, (int)m.stride);
        int on_floor = fl <= opt_floor_max;

        /* 자동 차로 판단 (시험용 -T auto): 같은 판단이 8프레임(약 0.5초) 연속이면 전환 */
        if (opt_auto && on_floor && r.bands_ok) {
            int g = guess_lane(&r, W);
            if (g >= 0 && g != lane) {
                vote_n = (g == vote_lane) ? vote_n + 1 : 1;
                vote_lane = g;
                if (vote_n >= 8) {
                    set_lane(det, g, (m.stamp_ns - t0) / 1e9, "자동: 노란선 위치");
                    vote_n = 0;
                    switch_grace = 10;
                }
            } else {
                vote_n = 0;
            }
        }
        if (switch_grace > 0)
            switch_grace--;

        /* 흩어진 노란 점(색 잡음)은 버림 -> 양쪽 선 쌍도 무효, 흰선만으로 따라감 */
        if (r.bands_ok && yellow_erratic(&r, W)) {
            for (int b = 0; b < LANE_BANDS; b++) r.yellow_x[b] = NAN;
            r.valid = 0;
            r.yellow_points = 0;
        }
        if (r.bands_ok && on_floor) learn_width(&r, W, H);

        float c[LANE_BANDS];
        int line_ok = have_line && last_good_ns && (m.stamp_ns - last_good_ns) / 1000000ULL <= HOLD_MS;
        int mode = build_path(&r, W, c, line_ok ? prev_line : NULL);
        /* 차가 움직이는지: 경로 점이 프레임마다 얼마나 바뀌는지 (정지 0.1~0.5px, 주행 2~4px) */
        {
            float sd = 0;
            int nd = 0;
            for (int b = 0; b < LANE_BANDS; b++)
                if (have_prev_c && isfinite(c[b]) && isfinite(prev_c[b])) { sd += fabsf(c[b] - prev_c[b]); nd++; }
            if (nd) motion = 0.8f * motion + 0.2f * (sd / nd);
            if (mode != M_NONE) { memcpy(prev_c, c, sizeof(prev_c)); have_prev_c = 1; }
        }
        if (!on_floor) {
            mode = M_NONE;
            for (int b = 0; b < LANE_BANDS; b++) c[b] = NAN;
        }
        if (mode == M_PAIR || mode == M_EST)
            last_pair_ns = m.stamp_ns;
        /* 한쪽 선 모드 허용 조건 (트랙 밖 물체를 선으로 오인하는 것 방지)
         *   - 직전 프레임까지 경로를 끊김 없이 따라오는 중이면 계속 허용 (장애물로 오래 서 있어도 재출발 가능)
         *   - 경로를 놓쳤다가 다시 잡는 경우에는 최근 -S ms 안에 양쪽 선을 확인했어야 함 */
        if (mode == M_YELLOW || mode == M_WHITE) {
            int continuing = last_good_ns && (m.stamp_ns - last_good_ns) / 1000000ULL <= HOLD_MS;
            int recent_pair = last_pair_ns && (m.stamp_ns - last_pair_ns) / 1000000ULL <= (uint64_t)opt_single_ms;
            if (!continuing && !recent_pair)
                mode = M_NONE;
        }

        float a = 0, bb = 0, ym = 0, e = 0, head = 0, steer = 0, conf = 0;
        /* 양쪽 선(PAIR)일 땐 가까운 구간만 (직선에서 코너를 너무 일찍 꺾지 않게),
         * 노란선이 화면 왼쪽으로 빠져나간 코너(EST/한쪽 선)에서는 휘어지는 먼 쪽 선까지 써서 늦지 않게 꺾음 */
        float fit_far = mode == M_PAIR ? FIT_FAR : FIT_FAR_ONE;
        int n = mode != M_NONE ? fit_path(&r, c, H, fit_far, &a, &bb, &ym) : 0;
        if (mode != M_NONE && n >= MIN_POINTS) {
            float x_mid  = a + bb * ym;
            float x_near = a + bb * H * LOOK_NEAR;
            float x_far  = a + bb * H * opt_look_far;
            /* 중앙 오차를 재는 위치
             *   - 차 가까운 띠들(NEAR_BAND 아래)에 경로 점이 2개 이상이면 그 평균 (곡선에서도 정확)
             *   - 아니면 맞춘 직선의 -e 높이 값. 단 경로 점이 그 높이까지 내려오지 않으면(코너에서 선이 화면 옆으로
             *     나감) 직선을 아래로 늘리지 않고 실제 점이 있는 가장 가까운 높이에서 잰다 (늘리면 곡선에서 크게 틀림) */
            float y_low = 0, sx_e = 0;
            int nx_e = 0;
            for (int b = 0; b < LANE_BANDS; b++) {
                if (!isfinite(c[b])) continue;
                if (r.band_y[b] > y_low) y_low = r.band_y[b];
                if (r.band_y[b] >= H * NEAR_BAND) { sx_e += c[b]; nx_e++; }
            }
            float y_e = H * opt_look_e;
            if (y_e > y_low) y_e = y_low;
            float x_e = nx_e >= 2 ? sx_e / nx_e : a + bb * y_e;
            /* 한쪽 선 모드에서 경로가 갑자기 튀면 (다른 선을 잘못 잡은 것) 버림.
             * 단 HOLD_MS 동안만: 그 뒤에도 계속 버리면 옛 위치와만 비교해 영영 못 돌아옴 (12-07 run40: 코너 출구에서
             * 바깥 흰선을 비스듬히 보자 경로가 크게 옮겨져 버려지고, 흰선이 계속 보이는데도 차선 없음으로 정지) */
            if ((mode == M_YELLOW || mode == M_WHITE) && last_good_ns && !switch_grace &&
                (m.stamp_ns - last_good_ns) / 1000000ULL <= HOLD_MS &&
                fabsf(x_mid - prev_mid_x) > W * JUMP_MAX) {
                mode = M_NONE;
            } else {
                e    = (x_e - W * 0.5f) / (W * 0.5f) - opt_offset;
                head = (x_far - x_near) / (W * 0.5f);
                if (mode == M_WHITE) last_white_ns = m.stamp_ns;
                {
                    int turn_in = mode == M_WHITE && de_f < 0;   /* de_f = 직전 프레임까지의 de/dt (아래에서 갱신) */
                    float want = (!turn_in && last_white_ns &&
                                  (m.stamp_ns - last_white_ns) / 1000000ULL < EXIT_BIAS_MS) ? EXIT_BIAS : 0;
                    if (want > exit_bias)      exit_bias = fminf(want, exit_bias + EXIT_BIAS_IN);
                    else if (want < exit_bias) exit_bias = fmaxf(want, exit_bias - (turn_in ? EXIT_BIAS_DROP : EXIT_BIAS_OUT));
                    e += exit_bias;                     /* e 가 커지면 오른쪽으로 꺾음 = 목표가 오른쪽 */
                }
                if (mode == M_WHITE && y_low < H * FAR_ONLY_Y)
                    head = head > FAR_HEAD_MAX ? FAR_HEAD_MAX : head < -FAR_HEAD_MAX ? -FAR_HEAD_MAX : head;
                float dt = prev_stamp ? (m.stamp_ns - prev_stamp) / 1e9f : 0;
                if (dt > 0.2f) dt = 0.2f;
                float de = (have_prev_e && dt > 0) ? (e - prev_e) / dt : 0;
                /* 중앙 복귀 적분: 직선(조향 작음)이고 양쪽 선 기준 경로일 때만 누적, 코너에서는 그대로 유지 */
                if (opt_ki > 0 && (mode == M_PAIR || mode == M_EST) && fabsf(last_steer) < I_STEER_MAX &&
                    motion >= MOTION_MIN && fabsf(head) < I_HEAD_MAX) {
                    integ += e * dt;
                    integ = integ > I_LIMIT ? I_LIMIT : integ < -I_LIMIT ? -I_LIMIT : integ;
                }
                float ah = fabsf(head) - opt_head_dz;
                float head_eff = ah > 0 ? copysignf(ah * (HEAD_A + HEAD_B * fabsf(head)), head) : 0;
                /* 코너 진입 지연: 무시폭을 넘은 뒤 |head| 가 CORNER_TRIG 에 닿은 순간(실제로 크게 꺾기 시작하는 때)부터
                 * opt_corner_ms 동안 head_eff 를 안 씀. CORNER_TRIG 에 못 닿는 완만한 곡선은 CORNER_WAIT_MS 뒤 풀어줌 */
                if (ah <= 0) {
                    if (!calm_ns) calm_ns = m.stamp_ns;
                    if ((m.stamp_ns - calm_ns) / 1000000ULL >= CORNER_REARM_MS) corner_armed = 1;
                } else {
                    calm_ns = 0;
                    if (corner_armed && opt_corner_ms > 0) {
                        corner_armed = 0; in_entry = 1; entry_ns = m.stamp_ns; corner_ns = 0;
                    }
                    if (in_entry) {
                        if (!corner_ns && fabsf(head) >= CORNER_TRIG) corner_ns = m.stamp_ns;
                        if (corner_ns ? (m.stamp_ns - corner_ns) / 1000000ULL >= (uint64_t)(opt_corner_ms / vscale + 0.5f)
                                      : (m.stamp_ns - entry_ns) / 1000000ULL >= CORNER_WAIT_MS)
                            in_entry = 0;
                        else
                            head_eff = 0;
                    }
                }
                steer = opt_kp * e + opt_kh * head_eff + opt_ki * integ + opt_kd * de;
                /* 코너 출구 감쇠 (12-12 run104): 한 바퀴에 한 코너, 출구에서 노란선을 밟음(e +0.3~+0.47). 그 코너는 흰선을
                 * 0.3초 놓친 채 -0.75 로 꺾다가 다시 잡으면 이미 충분히 돌아 e 가 -0.77 -> 0 으로 0.3초 만에 줄어드는데,
                 * 조향은 e 만 보고(Kd 0.05) + 흰선 모드 천천히 풀기 때문에 e 가 0 일 때도 -0.35 -> 노란선으로 넘어감.
                 * 꺾는 중(|직전 조향| > EXIT_STEER_MIN)에 e 가 빠르게 0 쪽으로 줄면 그 속도만큼 미리 풂. 직선엔 안 걸림 */
                de_f = have_prev_e ? 0.5f * de_f + 0.5f * de : 0;
                float damp = 0;
                if (fabsf(last_steer) > EXIT_STEER_MIN && e * de_f < 0 && fabsf(de_f) > EXIT_DE_MIN) {
                    damp = EXIT_KD * (de_f - copysignf(EXIT_DE_MIN, de_f));
                    damp = damp > EXIT_DAMP_MAX ? EXIT_DAMP_MAX : damp < -EXIT_DAMP_MAX ? -EXIT_DAMP_MAX : damp;
                    steer += damp;
                }
                /* 최대 조향 -x (기본 0.65): 좌/우 바퀴 = 속도*(1±조향) 이라 1.0 이면 안쪽 바퀴가 0 -> 제자리 회전.
                 * 0.55 면 안쪽 바퀴가 바깥의 약 1/3 로 계속 굴러 앞으로 가면서 크게 돎 (run32: 0.75 는 0.9초 만에 급하게 돌아
                 * 안쪽 노란 곡선을 넘음) */
                /* 단 경로가 많이 벗어나면(|e| 0.2 -> 0.5) 최대 조향을 1.0 까지 풀어줌 (12-07 run30, run31: 0.65 로 묶여
                 * e -0.66 인데도 덜 돌아 바깥 흰선 위로 올라가 차선 없음 정지) */
                float smax = opt_smax;
                float ex = (fabsf(e) - 0.2f) / 0.3f;   /* |e| 0.2 부터 풀기 시작, 0.5 면 1.0 (run41: 0.3 부터면 늦어 두 번째 코너에서 밀려남) */
                /* 흰선만 보며 도는 코너 (12-11 run52): 45도쯤에서 선을 잠깐 놓쳤다가 다음 직선의 흰선을 대각선으로 보면
                 * e 가 -0.1 -> -0.5 로 한 번에 튀어 최대 조향이 0.5 -> 1.0 으로 풀려 0.3초 만에 -0.92 까지 확 꺾음
                 * (코너 후반이 어색, 끝나면 안쪽으로 파고듦) -> 흰선 모드에선 0.75 까지만, 초당 WHITE_RELIEF_RATE 로 천천히 풂 */
                float relief_max = mode == M_WHITE ? WHITE_RELIEF_MAX : 1.0f;
                if (ex > 0 && relief_max > opt_smax) smax += (relief_max - opt_smax) * (ex > 1 ? 1 : ex);
                if (mode == M_WHITE && have_steer && smax > smax_cur) {
                    float up = smax_cur + WHITE_RELIEF_RATE * vscale * (dt > 0 ? dt : 0.033f);
                    if (smax > up) smax = up;
                }
                if (smax < opt_smax) smax = opt_smax;
                smax_cur = smax;
                steer = steer > smax ? smax : steer < -smax ? -smax : steer;
                /* 흰선만 보며 코너 도는 중: 선이 대각선으로 펴져 보여 head 가 갑자기 줄어도 조향은 천천히 풂 */
                if (mode == M_WHITE && last_mode == M_WHITE && steer * last_steer > 0 &&
                    damp == 0 && e * last_steer >= 0 &&   /* 출구에서 차가 이미 경로 안쪽이면 천천히 풀지 않음 (run106) */
                    fabsf(steer) < fabsf(last_steer) - STEER_RELEASE * vscale)
                    steer = last_steer > 0 ? last_steer - STEER_RELEASE * vscale : last_steer + STEER_RELEASE * vscale;
                /* 조향 변화 속도 제한 (12-07 run32): 코너에서 0.35초 만에 -0.75 까지 꺾고, 코너 출구에서 노란선 한 프레임
                 * 오검출로 -0.54 -> +0.38 로 튀어 차가 흔들림 -> 초당 STEER_SLEW 이상 못 바꾸게 해서 부드럽게 돎 */
                if (have_steer) {
                    float ds = STEER_SLEW * vscale * (dt > 0 ? dt : 0.033f);
                    float up = ds, dn = ds;             /* 올리는 쪽(오른쪽) / 내리는 쪽(왼쪽) 한계 */
                    if (fabsf(last_steer) > EXIT_STEER_MIN && (damp != 0 || e * last_steer < 0)) {
                        float fast = ds * EXIT_SLEW_X;  /* 0 쪽으로 풀 때만, 0 까지 */
                        if (last_steer < 0) up = fminf(fast, fmaxf(ds, -last_steer));
                        else                dn = fminf(fast, fmaxf(ds, last_steer));
                    }
                    if (steer > last_steer + up) steer = last_steer + up;
                    if (steer < last_steer - dn) steer = last_steer - dn;
                }
                have_steer = 1;
                prev_e = e; have_prev_e = 1;
                prev_mid_x = x_mid;
                prev_line[0] = a; prev_line[1] = bb; have_line = 1;
                last_steer = steer;
                last_good_ns = m.stamp_ns;
                conf = (mode == M_PAIR || mode == M_EST) ? r.confidence : 0.3f;
            }
        } else {
            mode = M_NONE;
        }
        /* 코너 도는 중(|조향| > 0.3)엔 HOLD 를 HOLD_CORNER_MS 까지 (12-11 run94·88·89, SPEED 120): 코너 중간에 흰선이
         * 화면 밑으로 빠져 0.3초 HOLD 뒤 차선 없음 정지. 다시 잡힌 코너는 0.27~0.46초 뒤 흰선이 돌아옴 -> 계속 꺾고 있으면 다시 잡음 */
        if (mode == M_NONE && on_floor && last_good_ns &&
            (m.stamp_ns - last_good_ns) / 1000000ULL <= (fabsf(last_steer) > 0.3f ? HOLD_CORNER_MS : HOLD_MS)) {
            mode = M_HOLD;
            steer = last_steer;
            conf = 0.1f;
        }
        if (mode == M_NONE) {
            have_prev_e = 0;
            have_steer = 0;
            integ *= 0.9f;                       /* 경로를 잃으면 적분은 서서히 비움 */
        }
        prev_stamp = m.stamp_ns;

        /* 코너에서 너무 느려지면 안쪽 바퀴가 서서 제자리 회전처럼 됨 (12-07 run28: 코너 속도 24~28, 안쪽 바퀴 0~2)
         * -> 한쪽 선 모드 0.8배 감속은 없앰. 감속은 -g(KS) 하나로만 */
        float base = (float)opt_speed;
        if (opt_cspeed) {
            /* 12-12 run96: |head| > 무시폭(0.25) 만으론 늦음. 짧은 직선 뒤 코너는 head 가 0.15~0.2 로 0.3~0.4초 있다가
             * 갑자기 커져 꺾기 0.06~0.17초 전에야 감속 -> 120 그대로 들어가 꼭짓점에서 바깥(e -1.4~-1.7), 출구에서 노란선.
             * 감속은 |head| > CSLOW_HEAD 또는 노란선이 사라진 EST 부터 (기록상 모든 코너에서 꺾기 0.43~0.5초 전) */
            int cornering = mode == M_WHITE || (mode == M_HOLD && fabsf(steer) > 0.3f) ||
                            fabsf(head) > CSLOW_HEAD || (mode == M_EST && r.yellow_points <= 2) ||
                            fabsf(steer) > 0.25f || fabsf(e) > 0.3f;
            if (cornering) {
                if (!cslow && opt_verbose) fprintf(stderr, "[lane] %7.2fs 코너 감속 %d\n", (m.stamp_ns - t0) / 1e9, opt_cspeed);
                cslow = 1; cslow_calm_ns = 0;
            } else if (cslow && mode != M_NONE) {
                if (!cslow_calm_ns) cslow_calm_ns = m.stamp_ns;
                if ((m.stamp_ns - cslow_calm_ns) / 1000000ULL >= CSLOW_CALM_MS) cslow = 0;
            }
            if (cslow) base = (float)opt_cspeed;
        }
        /* 시간 값 배율은 SPEED 기준 그대로 (12-12 run96): 코너 상한이 걸리면 1 로 돌렸더니 조향 변화가 다시 초당 1.4 ->
         * 감속 중이라 실제로는 85 보다 빠른데 덜 꺾어 바깥으로 밀림. 코너에서도 120 이면 초당 1.98 */
        float sp = base * (1.0f - opt_ks * fabsf(steer));
        /* HOLD 감속: 코너 도는 중(|조향| > 0.3)엔 0.9배만 (12-11 run52: 코너 중간 0.3초 HOLD 에 52 -> 31 -> 51 로 덜컥거림) */
        if (mode == M_HOLD) sp *= fabsf(steer) > 0.3f ? 0.9f : 0.6f;
        if (sp < 0) sp = 0;

        rb_lane_req_t q;
        memset(&q, 0, sizeof(q));
        rb_hdr_init(&q.hdr, RB_MSG_LANE_REQ, seq++);
        q.hdr.stamp_ns = m.stamp_ns;          /* 판단에 쓴 프레임 시각 (만료 판단 기준) */
        q.valid = (int16_t)(mode != M_NONE);
        q.speed = (int16_t)(sp + 0.5f);
        q.steer = steer;
        q.error = e;
        q.confidence = conf;
        rb_reply_t rr;
        memset(&rr, 0, sizeof(rr));
        rc = rb_client_send(&dec, &q, sizeof(q), &rr, sizeof(rr));
        if (rc && !last_err)
            fprintf(stderr, "[lane] decision 전송 실패: %s\n", strerror(rc));
        last_err = rc;
        /* decision 의 차로 명령 (장애물 회피용, 응답의 reserved 칸). 0 = 명령 없음 -> 지금 차로 유지 */
        if (!rc && !opt_auto && (rr.reserved == RB_LANE_CMD_OUTER || rr.reserved == RB_LANE_CMD_INNER)) {
            int want = rr.reserved == RB_LANE_CMD_INNER ? LANE_INNER : LANE_OUTER;
            if (want != lane) {
                set_lane(det, want, (m.stamp_ns - t0) / 1e9, "decision 명령");
                switch_grace = 10;
            }
        }

        lane_rec_offer(img, W, H, (int)m.stride, m.frame_no, m.stamp_ns);
        float proc_ms = (rb_now_ns() - tp) / 1e6f;
        mode_count[mode]++;
        if (mode != last_mode) {
            if (opt_verbose || mode == M_NONE || last_mode == M_NONE)
                fprintf(stderr, "[lane] %7.2fs 모드 %s%s\n", (m.stamp_ns - t0) / 1e9, mode_name[mode],
                        on_floor ? "" : " (트랙 바닥 아님)");
            last_mode = mode;
        }
        if (opt_verbose)
            printf("[lane] #%u %-6s e=%+.2f head=%+.2f steer=%+.2f sp=%3d n=%d %.1fms\n",
                   m.frame_no, mode_name[mode], e, head, steer, q.speed, n, proc_ms);
        if (log) {
            fprintf(log, "%u,%.1f,%s,%d,%d,%d,%d,%d,%d,%.4f,%.4f,%.4f,%d,%.3f,%.2f,%d,%s", m.frame_no,
                    (m.stamp_ns - t0) / 1e6, mode_name[mode], r.valid, r.estimated, r.observed_pairs,
                    r.yellow_points, r.white_points, n, e, head, steer, q.speed, conf, proc_ms, fl,
                    lane_name[lane]);
            const float *arr[3] = { r.yellow_x, r.white_x, c };
            for (int k = 0; k < 3; k++)
                for (int b = 0; b < LANE_BANDS; b++) {
                    float v = (r.bands_ok || k == 2) ? arr[k][b] : NAN;
                    if (isfinite(v)) fprintf(log, ",%.1f", v); else fprintf(log, ",");
                }
            fprintf(log, ",%.4f,%.2f\n", integ, motion);
            if (m.frame_no % 30 == 0) fflush(log);
        }
    }
    fprintf(stderr, "[lane] 종료: PAIR %u EST %u YELLOW %u WHITE %u HOLD %u NONE %u\n",
            mode_count[M_PAIR], mode_count[M_EST], mode_count[M_YELLOW],
            mode_count[M_WHITE], mode_count[M_HOLD], mode_count[M_NONE]);
    if (log) fclose(log);
    lane_rec_stop();
    return 0;
}
