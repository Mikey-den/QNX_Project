/*
 * lane_path.h - 차로 모델 + 목표 경로 고르기 (lane_mission, 프레임마다 main 스레드에서)
 *
 *   검출기(lane_preview)가 낸 띠별 노란선/흰선 위치로
 *     - 차로 모드(바깥/안쪽)와 차로폭 모델(원근: 폭 = wa + wb*y)을 관리하고
 *     - 띠별 목표 중앙 c[b] 와 경로 출처 mode(PAIR/EST/YELLOW/WHITE)를 고르고 (build_path)
 *     - 경로 점들에 직선을 맞춘다 (fit_path).
 *   조향은 lane_ctrl.c 가 이 결과로 계산한다.
 */
#ifndef LANE_PATH_H
#define LANE_PATH_H

#include <stdint.h>
#include "lane_preview.h"

#define LOOK_NEAR   0.85f    /* 화면 높이 비율: 가까운 쪽 */
#define MIN_POINTS  3        /* 조향 계산에 필요한 경로 점 수 */

/* 경로 출처 (mode) */
enum { M_NONE, M_PAIR, M_EST, M_YELLOW, M_WHITE, M_HOLD };
extern const char *mode_name[];

/* 차로 모드 */
enum { LANE_OUTER = 0, LANE_INNER = 1 };
extern const char *lane_name[];
extern int lane;                       /* 지금 따라가는 차로 */

void lane_path_init(int img_h);
void set_lane(lane_preview_t *det, int new_lane, double t_s, const char *why);
int  guess_lane(const lane_result_t *r, int w);                 /* -T auto: -1 = 판단 불가 */
int  floor_luma(const uint8_t *img, int w, int h, int stride);  /* 화면 아래 40% 평균 밝기 */
int  yellow_erratic(const lane_result_t *r, int w);             /* 흩어진 노란 점(색 잡음)이면 1 */
void learn_width(const lane_result_t *r, int w, int h);         /* 양쪽 선이 보이면 차로폭 학습 */
int  build_path(const lane_result_t *r, int w, float c[LANE_BANDS], const float *prev_line);
int  fit_path(const lane_result_t *r, const float c[LANE_BANDS], int h, float fit_far,
              float *a, float *bb, float *ymean);

#endif
