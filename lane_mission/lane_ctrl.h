/*
 * lane_ctrl.h - 조향·속도 계산 (lane_mission, 프레임마다 main 스레드에서)
 *
 *   lane_path 가 고른 목표 경로로 e(가까운 쪽 중앙 오차) / head(코너 예측)를 재고
 *   steer = Kp*e + Kh*head_eff + Ki*적분 + Kd*de/dt 에 코너 진입 지연, 코너 출구 감쇠·치우침·빨리 풀기,
 *   최대 조향, 조향 변화 한계, HOLD(선을 잠깐 놓쳐도 직전 조향 유지), 코너 속도 상한을 적용해
 *   decision_service 로 보낼 조향·속도를 만든다. 상태는 lane_ctrl.c 안에만 있음 (프레임 사이에 유지).
 */
#ifndef LANE_CTRL_H
#define LANE_CTRL_H

#include <stdint.h>
#include "lane_preview.h"

/* 제어 설정: main.c 가 명령줄로 채운 뒤 lane_ctrl_init() (실제 트랙 값은 tools/track/run_track.sh 기본값) */
extern int   opt_speed, opt_cspeed, opt_single_ms, opt_corner_ms;
extern float opt_kp, opt_kh, opt_kd, opt_ks, opt_ki, opt_offset;
extern float opt_look_e, opt_look_far, opt_head_dz, opt_smax;
extern int   opt_verbose;                            /* main.c */

/* 한 프레임 계산 결과 */
typedef struct {
    int   mode;          /* M_* (경로 놓침 -> M_HOLD 또는 M_NONE) */
    int   n;             /* 직선 맞추기에 쓴 경로 점 수 */
    float e, head, steer, conf;
    float speed;         /* decision 으로 보낼 속도 (반올림 전) */
    float integ, motion; /* 기록용 */
} lane_cmd_t;

void lane_ctrl_init(int width);
/* 직전 경로 직선 {a, b} (HOLD 시간 안일 때만, 아니면 NULL): build_path 가 한쪽 선을 고르는 기준 */
const float *lane_ctrl_prev_line(uint64_t stamp);
/* 프레임 하나: c[] 는 build_path 결과 (트랙 바닥이 아니면 지움) */
void lane_ctrl_step(const lane_result_t *r, float c[LANE_BANDS], int mode, int on_floor,
                    uint64_t stamp, uint64_t t0, int W, int H, int switch_grace, lane_cmd_t *out);

#endif
