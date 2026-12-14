/*
 * rb_config.h - 프로세스/스레드 우선순위 표 (보고서의 "스레드별 우선순위·정책" 표와 같게 유지)
 *
 * QNX: 숫자가 클수록 높음. 일반 사용자 프로세스는 1~63. 정책은 모두 SCHED_RR.
 * 메시지 전달 시 서버의 수신 스레드는 보낸 클라이언트의 우선순위를 상속받는다
 * (QNX priority inheritance) -> 서버의 "수신" 우선순위는 따로 높일 필요가 없다.
 *
 * 원칙: 안전(정지) > 구동 > 판단 > 센서 타이밍 > 미션 > 영상 > 모니터링
 */
#ifndef RB_CONFIG_H
#define RB_CONFIG_H

/* control_service */
#define RB_PRIO_CONTROL_WATCHDOG   40   /* 명령 만료 감시 -> 정지 */
#define RB_PRIO_CONTROL_I2C        35   /* 모터/서보 I2C 전송 */
#define RB_PRIO_CONTROL_MAIN       30   /* 명령 수신 */

/* decision_service */
#define RB_PRIO_DECISION_LOOP      30   /* 50Hz 판단 + control 전송 */
#define RB_PRIO_DECISION_MAIN      25   /* 미션 요청 수신 */

/* sensor_service */
#define RB_PRIO_SENSOR_MEASURE     28   /* 초음파 에코 시간 측정 (타이밍 민감) */
#define RB_PRIO_SENSOR_MAIN        24   /* 조회 요청 응답 */

/* missions */
#define RB_PRIO_OBSTACLE           26   /* 정지는 차선보다 급함 */
#define RB_PRIO_LANE               20
#define RB_PRIO_LANE_REC           10   /* 주행 영상 저장 (JPEG 인코딩 + 파일 쓰기, 가장 낮게) */

/* camera_service */
#define RB_PRIO_CAMERA_MAIN        18   /* 프레임 변환 + 공유메모리 쓰기 + 펄스 */
#define RB_PRIO_CAMERA_SUB         16   /* 구독 요청 수신 */

/* 펄스 우선순위 (펄스를 받는 스레드가 이 우선순위로 깨어남) */
#define RB_PULSE_PRIO_FRAME        RB_PRIO_LANE

/* ---------------------------------------------------------------------------
 * 하드웨어 공통 설정 (메시지 규격이 아니므로 바꿔도 RB_PROTO_VERSION 은 그대로)
 * ------------------------------------------------------------------------- */
/* 카메라 서보: 2026-12-02 실물 확인. ID 1 = 상하(tilt), ID 2 = 좌우(pan) */
#define RB_SERVO_TILT_ID           1
#define RB_SERVO_PAN_ID            2
/* 차선 녹화·튜닝에 쓴 각도. control_service 가 시작할 때 이 각도로 맞춘다 */
#define RB_CAMERA_TILT_DEG         130
#define RB_CAMERA_PAN_DEG          82

/* 카메라 출력 (camera_service -> 공유메모리). lane_mission 처리 크기와 같게 */
#define RB_CAM_OUT_W               640
#define RB_CAM_OUT_H               360
#define RB_CAMERA_UNIT             3      /* /dev/sensor/camera3 = CAM/DISP0 의 IMX708 */

#endif /* RB_CONFIG_H */
