/*
 * lane_path.c - 차로 모델 + 목표 경로 고르기 (설명은 lane_path.h, 전체 흐름은 main.c 맨 위)
 */
#include <math.h>
#include <stdio.h>
#include "lane_path.h"

#define MAX_POINTS  8        /* 앞쪽 구간 점이 모자랄 때 화면 아래쪽부터 이만큼 사용 */

const char *mode_name[] = { "NONE", "PAIR", "EST", "YELLOW", "WHITE", "HOLD" };

/* ---------------- 차로 모드 ----------------
 *   OUTER (바깥 차로, 기본): 왼쪽 경계 = 노란선, 오른쪽 경계 = 흰선(바깥)
 *   INNER (안쪽 차로)      : 왼쪽 경계 = 흰선(안쪽), 오른쪽 경계 = 노란선
 * 노란선은 두 차로 사이 중앙선이라 어느 쪽에서든 항상 보인다. 모드에 따라 "어느 쪽 경계인지"만 뒤집는다. */
const char *lane_name[] = { "OUTER", "INNER" };
int lane = LANE_OUTER;             /* 지금 따라가는 차로 */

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
int yellow_erratic(const lane_result_t *r, int w)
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

void learn_width(const lane_result_t *r, int w, int h)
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
void set_lane(lane_preview_t *det, int new_lane, double t_s, const char *why)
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
int guess_lane(const lane_result_t *r, int w)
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
int floor_luma(const uint8_t *img, int w, int h, int stride)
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
int build_path(const lane_result_t *r, int w, float c[LANE_BANDS], const float *prev_line)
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
int fit_path(const lane_result_t *r, const float c[LANE_BANDS], int h, float fit_far,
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

void lane_path_init(int h) { img_h = h; }
