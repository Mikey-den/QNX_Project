/*
 * lane_ctrl.c - 조향·속도 계산 (설명은 lane_ctrl.h, 전체 흐름은 main.c 맨 위)
 *
 *   아래 값들의 (runNN: ...) 주석 = 그 주행 기록을 보고 바꾼 이유 (TRACK_RUN.md §4 튜닝 기록과 같은 번호)
 */
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "lane_path.h"
#include "lane_ctrl.h"

#define FIT_FAR     0.45f    /* 경로 직선 맞추기에 쓰는 가장 먼 높이 */
#define FIT_FAR_ONE 0.37f    /* 노란선을 잃은 코너(EST/한쪽 선)에서는 더 멀리까지 맞춰 코너를 일찍 꺾음 (run09: 0.30, run12 에서 조금 이르다 -> 0.37) */
#define NEAR_BAND   0.70f    /* e: 이 높이보다 아래(차에 가까운) 띠들의 경로를 직접 평균 (2개 이상일 때) */
#define I_LIMIT     0.3f     /* 적분 누적 한계 (기본 Ki 0.3 이면 조향 보정 최대 0.09) */
#define I_STEER_MAX 0.35f    /* 조향이 이보다 작을 때(직선)만 적분 누적 */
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

/* 제어 설정 (main.c 가 명령줄로 채움) */
int   opt_speed = 0, opt_cspeed = 0, opt_single_ms = 4000, opt_corner_ms = CORNER_DELAY_MS;
float opt_kp = 1.0f, opt_kh = 0.3f, opt_kd = 0.05f, opt_ks = 0.5f, opt_offset = 0, opt_ki = 0.3f;
float opt_look_e = 0.80f, opt_look_far = 0.50f, opt_head_dz = HEAD_DZ, opt_smax = 0.55f;

/* 프레임 사이에 이어지는 상태 */
static uint64_t last_good_ns, last_pair_ns, prev_stamp;
static uint64_t calm_ns, corner_ns, entry_ns;          /* 코너 진입 지연 상태 */
static int      cslow; static uint64_t cslow_calm_ns;  /* 코너 속도 상한 상태 */
static int      corner_armed, in_entry;
static float    prev_e, last_steer, prev_mid_x, integ, smax_cur;
static float    de_f;                                  /* 출구 감쇠용 de/dt (지수평균) */
static float    exit_bias; static uint64_t last_white_ns;   /* 코너 출구 오른쪽 치우침 */
static int      have_steer, have_prev_e, last_mode = -1;
/* 직전 경로 직선 (한쪽 선 고를 때 기준) 과 정지 판단 (정지 중엔 적분을 쌓지 않음: 12-07 run13 에서
 * 출발 전·장애물 정지 동안 적분이 ±0.3 까지 쌓여 첫 코너는 안쪽으로, 두 번째 코너는 덜 꺾음) */
static float    prev_line[2], prev_c[LANE_BANDS], motion;
static int      have_line, have_prev_c;

void lane_ctrl_init(int W)
{
    if (opt_cspeed <= 0 || opt_cspeed >= opt_speed) opt_cspeed = 0;
    vscale = opt_speed > CORNER_REF_SPEED ? opt_speed / CORNER_REF_SPEED : 1.0f;
    if (vscale > 1.0f)
        fprintf(stderr, "[lane] 속도 %d > %.0f: 시간 값 %.2f배 (조향 변화 초당 %.2f, 코너 진입 지연 %dms -> %dms)\n",
                opt_speed, CORNER_REF_SPEED, vscale, STEER_SLEW * vscale, opt_corner_ms, (int)(opt_corner_ms / vscale + 0.5f));
    if (opt_cspeed)
        fprintf(stderr, "[lane] 코너 속도 상한 %d (코너가 보이면 기준 속도 %d -> %d, %dms 조용하면 복귀)\n",
                opt_cspeed, opt_speed, opt_cspeed, CSLOW_CALM_MS);
    prev_mid_x = W * 0.5f;
    smax_cur = opt_smax;
}

const float *lane_ctrl_prev_line(uint64_t stamp)
{
    int line_ok = have_line && last_good_ns && (stamp - last_good_ns) / 1000000ULL <= HOLD_MS;
    return line_ok ? prev_line : NULL;
}

void lane_ctrl_step(const lane_result_t *r, float c[LANE_BANDS], int mode, int on_floor,
                    uint64_t stamp, uint64_t t0, int W, int H, int switch_grace, lane_cmd_t *out)
{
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
        last_pair_ns = stamp;
    /* 한쪽 선 모드 허용 조건 (트랙 밖 물체를 선으로 오인하는 것 방지)
     *   - 직전 프레임까지 경로를 끊김 없이 따라오는 중이면 계속 허용 (장애물로 오래 서 있어도 재출발 가능)
     *   - 경로를 놓쳤다가 다시 잡는 경우에는 최근 -S ms 안에 양쪽 선을 확인했어야 함 */
    if (mode == M_YELLOW || mode == M_WHITE) {
        int continuing = last_good_ns && (stamp - last_good_ns) / 1000000ULL <= HOLD_MS;
        int recent_pair = last_pair_ns && (stamp - last_pair_ns) / 1000000ULL <= (uint64_t)opt_single_ms;
        if (!continuing && !recent_pair)
            mode = M_NONE;
    }

    float a = 0, bb = 0, ym = 0, e = 0, head = 0, steer = 0, conf = 0;
    /* 양쪽 선(PAIR)일 땐 가까운 구간만 (직선에서 코너를 너무 일찍 꺾지 않게),
     * 노란선이 화면 왼쪽으로 빠져나간 코너(EST/한쪽 선)에서는 휘어지는 먼 쪽 선까지 써서 늦지 않게 꺾음 */
    float fit_far = mode == M_PAIR ? FIT_FAR : FIT_FAR_ONE;
    int n = mode != M_NONE ? fit_path(r, c, H, fit_far, &a, &bb, &ym) : 0;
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
            if (r->band_y[b] > y_low) y_low = r->band_y[b];
            if (r->band_y[b] >= H * NEAR_BAND) { sx_e += c[b]; nx_e++; }
        }
        float y_e = H * opt_look_e;
        if (y_e > y_low) y_e = y_low;
        float x_e = nx_e >= 2 ? sx_e / nx_e : a + bb * y_e;
        /* 한쪽 선 모드에서 경로가 갑자기 튀면 (다른 선을 잘못 잡은 것) 버림.
         * 단 HOLD_MS 동안만: 그 뒤에도 계속 버리면 옛 위치와만 비교해 영영 못 돌아옴 (12-07 run40: 코너 출구에서
         * 바깥 흰선을 비스듬히 보자 경로가 크게 옮겨져 버려지고, 흰선이 계속 보이는데도 차선 없음으로 정지) */
        if ((mode == M_YELLOW || mode == M_WHITE) && last_good_ns && !switch_grace &&
            (stamp - last_good_ns) / 1000000ULL <= HOLD_MS &&
            fabsf(x_mid - prev_mid_x) > W * JUMP_MAX) {
            mode = M_NONE;
        } else {
            e    = (x_e - W * 0.5f) / (W * 0.5f) - opt_offset;
            head = (x_far - x_near) / (W * 0.5f);
            if (mode == M_WHITE) last_white_ns = stamp;
            {
                int turn_in = mode == M_WHITE && de_f < 0;   /* de_f = 직전 프레임까지의 de/dt (아래에서 갱신) */
                float want = (!turn_in && last_white_ns &&
                              (stamp - last_white_ns) / 1000000ULL < EXIT_BIAS_MS) ? EXIT_BIAS : 0;
                if (want > exit_bias)      exit_bias = fminf(want, exit_bias + EXIT_BIAS_IN);
                else if (want < exit_bias) exit_bias = fmaxf(want, exit_bias - (turn_in ? EXIT_BIAS_DROP : EXIT_BIAS_OUT));
                e += exit_bias;                     /* e 가 커지면 오른쪽으로 꺾음 = 목표가 오른쪽 */
            }
            if (mode == M_WHITE && y_low < H * FAR_ONLY_Y)
                head = head > FAR_HEAD_MAX ? FAR_HEAD_MAX : head < -FAR_HEAD_MAX ? -FAR_HEAD_MAX : head;
            float dt = prev_stamp ? (stamp - prev_stamp) / 1e9f : 0;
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
                if (!calm_ns) calm_ns = stamp;
                if ((stamp - calm_ns) / 1000000ULL >= CORNER_REARM_MS) corner_armed = 1;
            } else {
                calm_ns = 0;
                if (corner_armed && opt_corner_ms > 0) {
                    corner_armed = 0; in_entry = 1; entry_ns = stamp; corner_ns = 0;
                }
                if (in_entry) {
                    if (!corner_ns && fabsf(head) >= CORNER_TRIG) corner_ns = stamp;
                    if (corner_ns ? (stamp - corner_ns) / 1000000ULL >= (uint64_t)(opt_corner_ms / vscale + 0.5f)
                                  : (stamp - entry_ns) / 1000000ULL >= CORNER_WAIT_MS)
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
            last_good_ns = stamp;
            conf = (mode == M_PAIR || mode == M_EST) ? r->confidence : 0.3f;
        }
    } else {
        mode = M_NONE;
    }
    /* 코너 도는 중(|조향| > 0.3)엔 HOLD 를 HOLD_CORNER_MS 까지 (12-11 run94·88·89, SPEED 120): 코너 중간에 흰선이
     * 화면 밑으로 빠져 0.3초 HOLD 뒤 차선 없음 정지. 다시 잡힌 코너는 0.27~0.46초 뒤 흰선이 돌아옴 -> 계속 꺾고 있으면 다시 잡음 */
    if (mode == M_NONE && on_floor && last_good_ns &&
        (stamp - last_good_ns) / 1000000ULL <= (fabsf(last_steer) > 0.3f ? HOLD_CORNER_MS : HOLD_MS)) {
        mode = M_HOLD;
        steer = last_steer;
        conf = 0.1f;
    }
    if (mode == M_NONE) {
        have_prev_e = 0;
        have_steer = 0;
        integ *= 0.9f;                       /* 경로를 잃으면 적분은 서서히 비움 */
    }
    prev_stamp = stamp;

    /* 코너에서 너무 느려지면 안쪽 바퀴가 서서 제자리 회전처럼 됨 (12-07 run28: 코너 속도 24~28, 안쪽 바퀴 0~2)
     * -> 한쪽 선 모드 0.8배 감속은 없앰. 감속은 -g(KS) 하나로만 */
    float base = (float)opt_speed;
    if (opt_cspeed) {
        /* 12-12 run96: |head| > 무시폭(0.25) 만으론 늦음. 짧은 직선 뒤 코너는 head 가 0.15~0.2 로 0.3~0.4초 있다가
         * 갑자기 커져 꺾기 0.06~0.17초 전에야 감속 -> 120 그대로 들어가 꼭짓점에서 바깥(e -1.4~-1.7), 출구에서 노란선.
         * 감속은 |head| > CSLOW_HEAD 또는 노란선이 사라진 EST 부터 (기록상 모든 코너에서 꺾기 0.43~0.5초 전) */
        int cornering = mode == M_WHITE || (mode == M_HOLD && fabsf(steer) > 0.3f) ||
                        fabsf(head) > CSLOW_HEAD || (mode == M_EST && r->yellow_points <= 2) ||
                        fabsf(steer) > 0.25f || fabsf(e) > 0.3f;
        if (cornering) {
            if (!cslow && opt_verbose) fprintf(stderr, "[lane] %7.2fs 코너 감속 %d\n", (stamp - t0) / 1e9, opt_cspeed);
            cslow = 1; cslow_calm_ns = 0;
        } else if (cslow && mode != M_NONE) {
            if (!cslow_calm_ns) cslow_calm_ns = stamp;
            if ((stamp - cslow_calm_ns) / 1000000ULL >= CSLOW_CALM_MS) cslow = 0;
        }
        if (cslow) base = (float)opt_cspeed;
    }
    /* 시간 값 배율은 SPEED 기준 그대로 (12-12 run96): 코너 상한이 걸리면 1 로 돌렸더니 조향 변화가 다시 초당 1.4 ->
     * 감속 중이라 실제로는 85 보다 빠른데 덜 꺾어 바깥으로 밀림. 코너에서도 120 이면 초당 1.98 */
    float sp = base * (1.0f - opt_ks * fabsf(steer));
    /* HOLD 감속: 코너 도는 중(|조향| > 0.3)엔 0.9배만 (12-11 run52: 코너 중간 0.3초 HOLD 에 52 -> 31 -> 51 로 덜컥거림) */
    if (mode == M_HOLD) sp *= fabsf(steer) > 0.3f ? 0.9f : 0.6f;
    if (sp < 0) sp = 0;
    last_mode = mode;

    out->mode = mode; out->n = n;
    out->e = e; out->head = head; out->steer = steer; out->conf = conf;
    out->speed = sp;
    out->integ = integ; out->motion = motion;
}
