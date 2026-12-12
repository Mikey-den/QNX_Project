/*
 * decision.h - decision_service 안에서 파일끼리 나눠 쓰는 상태·함수
 *
 *   main.c      main 스레드: 명령줄, 요청 수신 서버 (lane/obstacle/rbctl 메시지)
 *   decide.c    loop 스레드: 50Hz 최종 판단 -> control_service 로 주행 명령
 *   stopline.c  stopline 스레드: 100Hz 라인센서 조회 -> 정지선 카운트 -> 도착
 *   avoid.c     장애물 회피 단계 ①~⑤ (loop 스레드 안에서 부름) + avoid.conf 읽기
 *
 *   아래 상태는 모두 dec_lock 으로 보호. 스레드끼리는 이 변수들로만 주고받음.
 */
#ifndef DECISION_H
#define DECISION_H

#include <math.h>
#include "rb_ipc.h"

extern pthread_mutex_t dec_lock;

/* ---- 명령줄 설정 (main.c, 시작 뒤엔 읽기만) ---- */
extern int   no_obstacle;                       /* -O */
extern int   opt_target, opt_ignore_ms, opt_gap_ms, opt_min_run_s, opt_bright, opt_final_speed;
extern int   opt_avoid_cm, opt_avoid_speed, opt_turn_ms, opt_straight_ms;
extern float opt_avoid_deg;
extern const char *opt_conf;                    /* -P avoid.conf */

/* ---- 주행 상태 (dec_lock) ---- */
extern int               running, finished;
extern uint64_t          run_start_ns;
extern int               stoplines, on_line;    /* stopline.c 가 씀 */
extern uint64_t          last_line_ns;
extern rb_lane_req_t     lane;                  /* 마지막 요청 (hdr.stamp_ns == 0 이면 아직 없음) */
extern rb_obstacle_req_t obs;
extern uint32_t          lane_count, obs_count, drive_tx, drive_err;
extern int               state;                 /* decide.c 가 씀 */
extern int16_t           cmd_speed;
extern float             cmd_steer;

/* ---- decide.c (loop 스레드) ---- */
void *loop_main(void *arg);
void  start_run(int on);                        /* dec_lock 잡고 부름 */

/* ---- stopline.c (stopline 스레드) ---- */
void *stopline_main(void *arg);

/* ---- avoid.c (모두 dec_lock 잡고 부름) ---- */
int   avoid_conf_check(int force);              /* avoid.conf 가 바뀌었으면 다시 읽음 */
void  avoid_reset(void);                        /* 새 주행: 회피 처음으로 */
void  avoid_on_obstacle(float cm);              /* 초음파 거리 받을 때마다: 근접 연속 횟수 */
int   avoid_step(float *steer);                 /* 50Hz 한 주기. 동작 중이면 *steer 정하고 1 */
void  avoid_pause(void);                        /* 정지한 주기 = 회피 시간에서 뺌 */
int   avoid_enabled(void);                      /* 시작 거리 > 0 */
int   avoid_active(void);                       /* ①~⑤ 동작 중 */
int   avoid_speed(void);
int   avoid_state(void);                        /* RB_STATE_AVOID_* (동작 중일 때) */

#endif
