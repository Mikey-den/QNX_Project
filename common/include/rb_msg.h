/*
 * rb_msg.h - team10 자율주행 공통 메시지 규격 (모든 프로세스가 include)
 *
 * ★ 이 파일을 바꾸면 모든 프로세스를 다시 빌드해야 하고, 바꾸기 전에 팀원 3명이 합의한다.
 *   바꿀 때마다 RB_PROTO_VERSION 을 1 올린다. (버전이 다른 메시지는 받는 쪽이 거절함)
 *
 * 데이터 흐름
 *
 *   camera_service ──(공유메모리 + 펄스)──▶ lane_mission ──RB_MSG_LANE_REQ──┐
 *                                                                          ▼
 *                                                                  decision_service ──RB_MSG_DRIVE_CMD──▶ control_service ─▶ 모터
 *                                                                          ▲
 *   sensor_service ──(RB_MSG_SENSOR_GET 응답)──▶ obstacle_mission ──RB_MSG_OBSTACLE_REQ──┘
 *
 * IPC 방식
 *   - 작은 메시지: QNX 메시지 전달. 서버는 name_attach(), 클라이언트는 name_open() 후 MsgSend().
 *   - 카메라 프레임: 공유 메모리(RB_SHM_CAMERA) + seqlock, 새 프레임은 펄스로 알림.
 *
 * 규칙
 *   - 모든 메시지는 rb_hdr_t 로 시작한다.
 *   - stamp_ns 는 "데이터를 만든 시각"(CLOCK_MONOTONIC). 받는 쪽은 이 값으로 만료를 판단한다.
 *   - 모든 MsgSend 는 rb_reply_t (또는 각 요청에 정해진 응답 구조체)를 응답으로 받는다.
 */
#ifndef RB_MSG_H
#define RB_MSG_H

#include <stdint.h>
#include <sys/siginfo.h>    /* struct sigevent */
#include <sys/neutrino.h>   /* _PULSE_CODE_MINAVAIL */
#include <sys/iomsg.h>      /* _IO_MAX: 이보다 작은 type 은 QNX 시스템 메시지 */

#define RB_PROTO_VERSION    2   /* v2 (2026-12-02): 주행 단계(START/FINISHED) + 정지선 카운트 추가 - 팀 합의 대기 */

/* ---------------------------------------------------------------------------
 * 채널 이름 (/dev/name/local/<이름>)
 * ------------------------------------------------------------------------- */
#define RB_NAME_CAMERA      "rb_camera"     /* camera_service  : 프레임 구독 */
#define RB_NAME_SENSOR      "rb_sensor"     /* sensor_service  : 센서값 조회 */
#define RB_NAME_DECISION    "rb_decision"   /* decision_service: 미션 요청 수신 */
#define RB_NAME_CONTROL     "rb_control"    /* control_service : 최종 구동 명령 */
#define RB_SHM_CAMERA       "/rb_camera_frame"

/* ---------------------------------------------------------------------------
 * 시간 규격 (ms)
 * ------------------------------------------------------------------------- */
#define RB_LANE_TIMEOUT_MS      200   /* 이보다 오래된 차선 요청은 무시 -> 정지 */
#define RB_OBSTACLE_TIMEOUT_MS  300   /* 장애물 미션이 이 시간 동안 조용하면 -> 정지 (안전 우선) */
#define RB_SENSOR_STALE_MS      200   /* 센서값 유효 시간 */
#define RB_CONTROL_TIMEOUT_MS   300   /* control 이 이 시간 동안 명령을 못 받으면 모터 정지 */
#define RB_DECISION_PERIOD_MS    20   /* decision 주기 (50Hz) */
#define RB_SEND_TIMEOUT_MS      100   /* MsgSend 커널 타임아웃 (서버가 멈춰도 클라이언트는 안 멈춤) */

/* ---------------------------------------------------------------------------
 * 메시지 종류
 * ------------------------------------------------------------------------- */
enum rb_msg_type {
    RB_MSG_BASE = _IO_MAX + 0x100,
    RB_MSG_LANE_REQ,          /* lane_mission     -> decision : rb_lane_req_t      / rb_reply_t */
    RB_MSG_OBSTACLE_REQ,      /* obstacle_mission -> decision : rb_obstacle_req_t  / rb_reply_t */
    RB_MSG_RUN_CTRL,          /* rbctl 등         -> decision : rb_run_ctrl_t      / rb_reply_t */
    RB_MSG_DECISION_STATUS,   /* 누구나           -> decision : rb_hdr_t           / rb_decision_status_t */
    RB_MSG_DRIVE_CMD,         /* decision(rbctl)  -> control  : rb_drive_cmd_t     / rb_reply_t */
    RB_MSG_SERVO_CMD,         /* 누구나           -> control  : rb_servo_cmd_t     / rb_reply_t */
    RB_MSG_CONTROL_STATUS,    /* 누구나           -> control  : rb_hdr_t           / rb_control_status_t */
    RB_MSG_SENSOR_GET,        /* obstacle 등      -> sensor   : rb_hdr_t           / rb_sensor_data_t */
    RB_MSG_CAMERA_SUBSCRIBE,  /* lane 등          -> camera   : rb_camera_sub_t    / rb_camera_info_t */
};

/* 펄스 코드 (camera_service -> 구독자: 새 프레임) */
#define RB_PULSE_FRAME      (_PULSE_CODE_MINAVAIL + 1)

/* ---------------------------------------------------------------------------
 * 공통 헤더 / 응답
 * ------------------------------------------------------------------------- */
typedef struct {
    uint16_t type;       /* enum rb_msg_type (반드시 첫 필드: QNX 메시지 분류에 사용) */
    uint16_t version;    /* RB_PROTO_VERSION */
    uint32_t seq;        /* 보낸 쪽 일련번호 (빠진 메시지 확인용) */
    uint64_t stamp_ns;   /* 데이터 생성 시각, CLOCK_MONOTONIC */
} rb_hdr_t;

typedef struct {
    int32_t  status;     /* EOK(0) 또는 errno */
    int32_t  reserved;   /* RB_MSG_LANE_REQ 응답에서는 차로 명령 (RB_LANE_CMD_*), 그 외 0 */
} rb_reply_t;

/* decision -> lane 차로 명령 (LANE_REQ 응답의 rb_reply_t.reserved). 장애물 회피용.
 * 0 = 명령 없음(지금 차로 유지)이라 기존 decision(항상 0)과 호환 -> 버전 그대로. 팀 합의 대기 */
#define RB_LANE_CMD_NONE    0
#define RB_LANE_CMD_OUTER   1    /* 바깥 차로: 노란선 왼쪽, 흰선 오른쪽 */
#define RB_LANE_CMD_INNER   2    /* 안쪽 차로: 흰선 왼쪽, 노란선 오른쪽 */

/* ---------------------------------------------------------------------------
 * lane_mission -> decision  (팀원 A)
 * ------------------------------------------------------------------------- */
typedef struct {
    rb_hdr_t hdr;        /* stamp_ns = 이 판단에 쓴 카메라 프레임 시각 */
    int16_t  valid;      /* 1 = 차선 인식 성공. 0 이면 decision 이 정지시킴 */
    int16_t  speed;      /* 목표 속도 0~255 */
    float    steer;      /* -1.0(최대 왼쪽) ~ 0(직진) ~ +1.0(최대 오른쪽) */
    float    error;      /* 차선 중앙 오차 (디버그/로그용, 단위는 lane 이 정함) */
    float    confidence; /* 0~1 (디버그/로그용) */
} rb_lane_req_t;

/* ---------------------------------------------------------------------------
 * obstacle_mission -> decision  (팀원 B)
 * ------------------------------------------------------------------------- */
typedef struct {
    rb_hdr_t hdr;        /* stamp_ns = 판단에 쓴 센서값 시각 */
    int16_t  stop;       /* 1 = 정지 요청, 0 = 해제(주행 허용) */
    int16_t  reason;     /* enum rb_obstacle_reason */
    float    distance_cm;/* 판단에 쓴 거리, -1 = 측정 불가 */
} rb_obstacle_req_t;

enum rb_obstacle_reason {
    RB_OBS_CLEAR = 0,
    RB_OBS_ULTRASONIC,   /* 초음파 거리 */
    RB_OBS_IR,           /* IR 장애물 센서 */
    RB_OBS_SENSOR_FAIL,  /* 센서 이상 -> 안전을 위해 정지 */
};

/* ---------------------------------------------------------------------------
 * 운행 시작/정지 (시험 도구 rbctl 등 -> decision)
 * decision 은 RB_RUN_START 를 받기 전까지 IDLE(정지) 상태로 시작한다.
 * ------------------------------------------------------------------------- */
typedef struct {
    rb_hdr_t hdr;
    int32_t  run;        /* 1 = 시작, 0 = 정지(IDLE) */
    int32_t  reserved;
} rb_run_ctrl_t;

enum rb_decision_state {
    RB_STATE_IDLE = 0,        /* 시작 전 / 수동 정지 */
    RB_STATE_RUN,             /* 차선 추종 주행 */
    RB_STATE_STOP_OBSTACLE,   /* 장애물로 정지 (해제되면 자동 재출발) */
    RB_STATE_STOP_NO_LANE,    /* 차선 요청 없음/만료/인식 실패 */
    RB_STATE_STOP_NO_OBSTACLE_DATA, /* 장애물 미션 응답 없음 -> 안전 정지 */
    RB_STATE_START,           /* v2: 출발 구간 - 주행하지만 출발 정지선은 세지 않음 */
    RB_STATE_FINISHED,        /* v2: 정해진 수의 정지선을 지나 도착 -> 정지 (rbctl start 로 새 주행) */
    /* 장애물 회피 (2026-12-11 추가, 뒤에 붙여 기존 번호 그대로) */
    RB_STATE_AVOID_OUT,       /* 앞 장애물 -> 왼쪽으로 비켜 나가는 중 */
    RB_STATE_AVOID_PASS,      /* 비켜 난 채 직진 (장애물 옆) */
    RB_STATE_AVOID_BACK,      /* 원래 차로로 돌아오는 중 */
};

typedef struct {
    rb_hdr_t hdr;
    int32_t  state;            /* enum rb_decision_state */
    int32_t  lane_age_ms;      /* -1 = 한 번도 못 받음 */
    int32_t  obstacle_age_ms;
    int16_t  lane_valid, obstacle_stop;
    int16_t  cmd_speed;
    int16_t  reserved;
    float    cmd_steer;
    float    obstacle_cm;
    uint32_t lane_count, obstacle_count, drive_tx, drive_err;
    /* v2: 주행 단계 */
    int32_t  run_ms;           /* rbctl start 이후 경과 시간, IDLE 이면 0 */
    int16_t  stopline_count;   /* 출발 이후 지난 정지선 수 */
    int16_t  stopline_target;  /* 이 수에 도달하면 도착 (0 = 도착 판단 안 함) */
    int16_t  on_line;          /* 지금 라인센서가 정지선 위에 있음 */
    int16_t  reserved2;
} rb_decision_status_t;

/* ---------------------------------------------------------------------------
 * decision -> control  (최종 구동 명령)
 * ------------------------------------------------------------------------- */
enum rb_drive_mode {
    RB_DRIVE_STOP = 0,   /* 정지 */
    RB_DRIVE_RUN,        /* speed + steer 로 주행 (control 이 좌/우 바퀴로 변환) */
    RB_DRIVE_RAW,        /* left/right 바퀴 속도 직접 지정 (시험용) */
};

typedef struct {
    rb_hdr_t hdr;
    int16_t  mode;       /* enum rb_drive_mode */
    int16_t  speed;      /* RUN: 0~255 */
    float    steer;      /* RUN: -1.0 ~ +1.0 */
    int16_t  left;       /* RAW: -255~255 (부호 = 방향) */
    int16_t  right;
} rb_drive_cmd_t;

typedef struct {
    rb_hdr_t hdr;
    int16_t  servo_id;   /* 1, 2 (팬/틸트 매핑은 control_service 에서 확인) */
    int16_t  angle;      /* 0~180 */
} rb_servo_cmd_t;

typedef struct {
    rb_hdr_t hdr;
    int16_t  left, right;      /* 실제 적용(I2C 전송 성공)된 바퀴 속도 -255~255 */
    int16_t  i2c_ok;           /* 마지막 전송 성공 */
    int16_t  timed_out;        /* 현재 명령 만료로 정지 중 */
    uint32_t cmd_count, timeout_count, i2c_err;
    int32_t  last_cmd_age_ms;
} rb_control_status_t;

/* ---------------------------------------------------------------------------
 * sensor_service 응답
 * ------------------------------------------------------------------------- */
typedef struct {
    rb_hdr_t hdr;            /* stamp_ns = 측정 시각 */
    float    ultrasonic_cm;  /* -1 = 측정 실패/범위 밖 */
    int8_t   line[4];        /* X1~X4, 1 = 검은 선, -1 = 읽기 실패 */
    int8_t   ir[2];          /* 0=왼쪽 1=오른쪽, 1 = 장애물, -1 = 사용 불가 */
    uint16_t flags;          /* RB_SENSOR_F_* */
} rb_sensor_data_t;

#define RB_SENSOR_F_US_OK     0x0001
#define RB_SENSOR_F_LINE_OK   0x0002
#define RB_SENSOR_F_IR_OK     0x0004

/* ---------------------------------------------------------------------------
 * camera_service: 구독 + 공유 메모리
 *
 * 1) 클라이언트는 펄스 sigevent 를 만들고 MsgRegisterEvent() 로 등록한 뒤
 *    RB_MSG_CAMERA_SUBSCRIBE 로 보낸다 (rb_ipc.h 의 rb_camera_subscribe()).
 * 2) 새 프레임이 공유 메모리에 써질 때마다 RB_PULSE_FRAME 펄스가 온다.
 * 3) rb_cam_read() 로 공유 메모리에서 프레임을 복사해 간다 (seqlock: 쓰는 도중이면 재시도).
 * ------------------------------------------------------------------------- */
#define RB_CAM_MAX_W        640
#define RB_CAM_MAX_H        480
#define RB_CAM_MAX_BYTES    (RB_CAM_MAX_W * RB_CAM_MAX_H * 3)
#define RB_CAM_MAGIC        0x52424346u   /* 'RBCF' */

enum rb_pix_format {
    RB_PIX_RGB888 = 1,   /* R,G,B 순서, stride = width*3 */
    RB_PIX_GRAY8  = 2,
};

typedef struct {
    rb_hdr_t hdr;
    struct sigevent event;   /* 새 프레임 때 받을 펄스 */
} rb_camera_sub_t;

typedef struct {
    rb_hdr_t hdr;
    int32_t  status;
    uint32_t width, height, format;
    char     shm_name[32];
} rb_camera_info_t;

typedef struct {
    uint32_t magic;          /* RB_CAM_MAGIC */
    uint32_t version;        /* RB_PROTO_VERSION */
    volatile uint32_t seq;   /* seqlock: 홀수 = 쓰는 중 */
    uint32_t frame_no;
    uint32_t width, height, stride, format;
    uint64_t stamp_ns;       /* 촬영 시각 */
    uint32_t upright;        /* 1 = camera_service 가 이미 바로 세움(180° 보정) */
    uint32_t reserved[7];
    uint8_t  data[RB_CAM_MAX_BYTES];
} rb_cam_shm_t;

#endif /* RB_MSG_H */
