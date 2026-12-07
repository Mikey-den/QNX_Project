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
#define NEAR_BAND   0.70f    /* e: 이 높이보다 아래(차에 가까운) 띠들의 경로를 직접 평균 (2개 이상일 때) */
#define I_LIMIT     0.3f     /* 적분 누적 한계 (기본 Ki 0.3 이면 조향 보정 최대 0.09) */
#define I_STEER_MAX 0.35f    /* 조향이 이보다 작을 때(직선)만 적분 누적 */
#define MIN_POINTS  3        /* 조향 계산에 필요한 경로 점 수 */
#define MAX_POINTS  8        /* 앞쪽 구간 점이 모자랄 때 화면 아래쪽부터 이만큼 사용 */
#define HOLD_MS     300
#define JUMP_MAX    0.30f    /* 한쪽 선 모드에서 직전 목표보다 이만큼(화면 폭 비율) 넘게 튀면 버림 */

enum { M_NONE, M_PAIR, M_EST, M_YELLOW, M_WHITE, M_HOLD };
static const char *mode_name[] = { "NONE", "PAIR", "EST", "YELLOW", "WHITE", "HOLD" };

static int   opt_speed = 0, opt_verbose;
static int   opt_single_ms = 4000, opt_floor_max = 150;
static float opt_kp = 1.0f, opt_kh = 0.3f, opt_kd = 0.05f, opt_ks = 0.5f, opt_offset = 0, opt_ki = 0.3f;
static float opt_look_e = 0.80f, opt_look_far = 0.50f;
static const char *opt_log, *opt_rec;
static int   opt_rec_fps = 10;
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

static float width_at(float y, int w)
{
    float d = wa[lane] + wb[lane] * y;
    return d < w * 0.12f ? w * 0.12f : d > w * 1.6f ? w * 1.6f : d;
}

/* 노란선 기준 반대쪽 경계까지의 방향: 바깥 차로면 흰선이 오른쪽(+), 안쪽 차로면 왼쪽(-) */
static float side(void) { return lane == LANE_OUTER ? 1.0f : -1.0f; }

static void learn_width(const lane_result_t *r, int w, int h)
{
    double sy = 0, sd = 0, syy = 0, syd = 0, ymin = 1e9, ymax = -1e9;
    int n = 0;
    for (int b = 0; b < LANE_BANDS; b++) {
        float yl = r->yellow_x[b], xr = r->white_x[b], y = r->band_y[b];
        if (!isfinite(yl) || !isfinite(xr)) continue;
        float d = side() * (xr - yl);                       /* 지금 차로에서의 차로폭 (양수여야 정상) */
        if (d < w * 0.15f || d > w * 0.96f) continue;      /* 흰선이 맞는 쪽에 있고 그럴듯한 폭만 */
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
static int build_path(const lane_result_t *r, int w, float c[LANE_BANDS])
{
    for (int b = 0; b < LANE_BANDS; b++) c[b] = NAN;
    if (!r->bands_ok)
        return M_NONE;
    if (r->valid) {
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
    if (!pick)
        return M_NONE;
    for (int b = 0; b < LANE_BANDS; b++)
        if (isfinite(pick[b]) && pick[b] > -w * 0.5f && pick[b] < w * 1.5f)
            c[b] = pick[b];
    return mode;
}

/* 경로 점들에 x = a + b*y 직선 맞추기. 앞쪽 구간 점이 모자라면 화면 아래(차에 가까운 쪽)부터.
 * 쓴 점 수와 그 점들의 평균 y 를 돌려준다 */
static int fit_path(const lane_result_t *r, const float c[LANE_BANDS], int h,
                    float *a, float *bb, float *ymean)
{
    int use[LANE_BANDS], n = 0;
    for (int b = 0; b < LANE_BANDS; b++) {
        float y = r->band_y[b];
        if (isfinite(c[b]) && y <= h * LOOK_NEAR + 1 && y >= h * FIT_FAR - 1) use[n++] = b;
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
    while ((opt = getopt(argc, argv, "s:p:k:d:g:o:S:F:l:vT:i:e:a:r:R:")) != -1) {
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
        default:
            fprintf(stderr, "사용법: %s [-s 속도] [-p Kp] [-k Kh] [-d Kd] [-g Ks] [-o 중앙보정] "
                            "[-S 한쪽선ms] [-F 바닥밝기] [-T outer|inner|auto] [-l 기록.csv] [-v]\n"
                            "       [-i Ki] [-e e높이] [-a 먼쪽높이] [-r 영상폴더] [-R 초당장수]\n", argv[0]);
            return 1;
        }
    }
    if (opt_look_e < 0.3f || opt_look_e > 0.98f) opt_look_e = 0.80f;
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
        fprintf(log, ",integ\n");
    }
    fprintf(stderr, "[lane] 시작: %dx%d, 차로 %s%s, speed=%d Kp=%.2f Kh=%.2f Ki=%.2f Kd=%.2f Ks=%.2f, e높이 %.2f 먼쪽 %.2f, "
                    "중앙보정 %+.3f, 한쪽선 %dms, 바닥밝기<=%d%s%s\n",
            W, H, lane_name[lane], opt_auto ? " (자동 전환)" : "", opt_speed, opt_kp, opt_kh, opt_ki, opt_kd, opt_ks,
            opt_look_e, opt_look_far, opt_offset, opt_single_ms, opt_floor_max, log ? ", 기록 " : "", log ? opt_log : "");
    if (opt_rec)
        lane_rec_start(opt_rec, opt_rec_fps);
    int vote_lane = -1, vote_n = 0, switch_grace = 0;

    uint32_t seq = 0, last_frame = UINT32_MAX;
    uint64_t t0 = 0, last_good_ns = 0, last_pair_ns = 0, prev_stamp = 0;
    float prev_e = 0, last_steer = 0, prev_mid_x = W * 0.5f, integ = 0;
    int last_err = 0, last_mode = -1, have_prev_e = 0;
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

        if (r.bands_ok && on_floor) learn_width(&r, W, H);

        float c[LANE_BANDS];
        int mode = build_path(&r, W, c);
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
        int n = mode != M_NONE ? fit_path(&r, c, H, &a, &bb, &ym) : 0;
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
            /* 한쪽 선 모드에서 경로가 갑자기 튀면 (다른 선을 잘못 잡은 것) 버림 */
            if ((mode == M_YELLOW || mode == M_WHITE) && last_good_ns && !switch_grace &&
                fabsf(x_mid - prev_mid_x) > W * JUMP_MAX) {
                mode = M_NONE;
            } else {
                e    = (x_e - W * 0.5f) / (W * 0.5f) - opt_offset;
                head = (x_far - x_near) / (W * 0.5f);
                float dt = prev_stamp ? (m.stamp_ns - prev_stamp) / 1e9f : 0;
                if (dt > 0.2f) dt = 0.2f;
                float de = (have_prev_e && dt > 0) ? (e - prev_e) / dt : 0;
                /* 중앙 복귀 적분: 직선(조향 작음)이고 양쪽 선 기준 경로일 때만 누적, 코너에서는 그대로 유지 */
                if (opt_ki > 0 && (mode == M_PAIR || mode == M_EST) && fabsf(last_steer) < I_STEER_MAX) {
                    integ += e * dt;
                    integ = integ > I_LIMIT ? I_LIMIT : integ < -I_LIMIT ? -I_LIMIT : integ;
                }
                steer = opt_kp * e + opt_kh * head + opt_ki * integ + opt_kd * de;
                steer = steer > 1 ? 1 : steer < -1 ? -1 : steer;
                prev_e = e; have_prev_e = 1;
                prev_mid_x = x_mid;
                last_steer = steer;
                last_good_ns = m.stamp_ns;
                conf = (mode == M_PAIR || mode == M_EST) ? r.confidence : 0.3f;
            }
        } else {
            mode = M_NONE;
        }
        if (mode == M_NONE && on_floor && last_good_ns &&
            (m.stamp_ns - last_good_ns) / 1000000ULL <= HOLD_MS) {
            mode = M_HOLD;
            steer = last_steer;
            conf = 0.1f;
        }
        if (mode == M_NONE) {
            have_prev_e = 0;
            integ *= 0.9f;                       /* 경로를 잃으면 적분은 서서히 비움 */
        }
        prev_stamp = m.stamp_ns;

        float sp = opt_speed * (1.0f - opt_ks * fabsf(steer));
        if (mode == M_YELLOW || mode == M_WHITE) sp *= 0.8f;
        if (mode == M_HOLD) sp *= 0.6f;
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
            fprintf(log, ",%.4f\n", integ);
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
