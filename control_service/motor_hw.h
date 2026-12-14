/*
 * motor_hw.h - 확장보드 MCU(I2C 0x16) 모터/서보 출력
 *
 * I2C 전송은 전용 스레드(RB_PRIO_CONTROL_I2C)에서만 한다. 다른 스레드는 목표값만 넣고 바로 리턴.
 * I2C 장치가 응답하지 않아 드라이버가 멈춰도 명령 수신·watchdog 스레드는 계속 돈다.
 */
#ifndef MOTOR_HW_H
#define MOTOR_HW_H

typedef struct {
    int min_pwm;        /* 데드존 보정: 0 이 아닌 명령은 최소 이 값부터 (0 = 보정 없음) */
    float trim_left;    /* 직진 쏠림 보정 배율 (기본 1.0) */
    float trim_right;
} motor_cal_t;

int  motor_hw_init(int dry_run, const motor_cal_t *cal);
void motor_hw_set(int left, int right);       /* -255~255, 부호 = 방향. 바로 리턴 */
void motor_hw_servo(int id, int angle);       /* 바로 리턴 */
void motor_hw_stop_sync(int timeout_ms);      /* 정지 명령을 보내고 전송될 때까지 기다림 (종료용) */

typedef struct {
    int left, right;    /* 마지막으로 전송 성공한 값 (보정 전 명령 기준) */
    int ok;             /* 마지막 전송 성공 */
    int stuck;          /* 전송이 200ms 넘게 안 끝남 */
    unsigned tx, err;
} motor_hw_status_t;

void motor_hw_status(motor_hw_status_t *out);

#endif
