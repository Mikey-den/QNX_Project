/*
 * robot.h - team10 Raspbot 대시보드 공용 헤더
 *
 * 모듈 구성 (한 프로세스, 여러 스레드)
 *   motor.c   : I2C 워커 스레드 (모터/서보)  - 웹서버와 분리되어 I2C가 멈춰도 서버는 살아 있음
 *   sensors.c : GPIO(초음파, 라인센서 4ch, 부저) + 전원(vcgencmd)
 *   camera.c  : QNX Camera API -> 축소 RGB -> (turbojpeg 있으면) JPEG
 *   web.c     : 최소 HTTP + WebSocket 서버
 *   main.c    : 명령 처리, 10Hz 상태 방송, 500ms watchdog
 */
#ifndef ROBOT_H
#define ROBOT_H

#include <pthread.h>
#include <stdint.h>

/* ---------------------------------------------------------------------------
 * 스레드 우선순위 (QNX: 숫자가 클수록 높음, 일반 사용자는 1~63)
 * 보고서의 "스레드별 우선순위/스케줄링" 표에 그대로 쓰면 됨.
 * ------------------------------------------------------------------------- */
#define PRIO_WATCHDOG   22   /* 안전: 가장 높게 */
#define PRIO_I2C        21   /* 모터/서보 명령 전송 */
#define PRIO_SENSORS    18   /* 초음파 타이밍이 민감 */
#define PRIO_STATUS     12   /* 10Hz 상태 방송 */
#define PRIO_WEB        10   /* HTTP/WebSocket 클라이언트 */
#define PRIO_CAMERA      8   /* 영상 인코딩 (가장 무거움, 가장 낮게) */
#define PRIO_POWER       5   /* vcgencmd 폴링 */

/* 공용 유틸 (main.c) */
double now_ms(void);   /* CLOCK_MONOTONIC, ms */
int    start_thread(pthread_t *t, int prio, void *(*fn)(void *), void *arg,
                    const char *name);
struct timespec;
void   cond_init_mono(pthread_cond_t *c);              /* CLOCK_MONOTONIC 조건변수 */
void   ts_after_ms(struct timespec *ts, int ms);        /* 지금(MONOTONIC)+ms */

/* ---------------------------------------------------------------------------
 * motor.c
 * ------------------------------------------------------------------------- */
typedef struct {
    int l_dir, l_spd;   /* dir: 1 전진, 0 후진 / spd 0~255 */
    int r_dir, r_spd;
} motor_state_t;

typedef struct {
    motor_state_t cmd;      /* 마지막으로 요청된 값 */
    motor_state_t applied;  /* I2C로 실제 전송 성공한 값 */
    int pan, tilt;          /* 마지막 서보 각도 (전송 성공 기준) */
    int i2c_open;           /* /dev/i2c1 열림 */
    int i2c_ok;             /* 마지막 전송 성공 */
    int i2c_stuck;          /* 전송이 200ms 이상 안 끝남 (드라이버 REPLY 블록 의심) */
    unsigned tx_count, err_count;
    char last_err[64];
} motor_status_t;

int  motor_init(int dry_run);
void motor_set(int left, int right);     /* -255 ~ 255 (부호 = 방향) */
void motor_stop(void);
void servo_set(int id, int angle);       /* id 1=팬, 2=틸트, angle 0~180 */
void motor_get_status(motor_status_t *out);
void motor_shutdown(void);               /* 종료 시: 정지 명령 동기 전송 */

/* ---------------------------------------------------------------------------
 * sensors.c
 * ------------------------------------------------------------------------- */
typedef struct {
    double ultrasonic_cm;    /* -1 = 측정 실패/범위 밖 */
    int    line[4];          /* 1 = 검은 선 감지 (LINE_BLACK_LEVEL 기준) */
    int    line_raw[4];      /* GPIO 원본 값, -1 = 읽기 실패 */
    int    buzzer;
    int    gpio_ok;
    /* 전원 (vcgencmd) */
    int    power_ok;
    unsigned throttled;      /* get_throttled 비트 */
    double ext5v;            /* pmic_read_adc EXT5V_V, <0 = 모름 */
    double core_v;           /* measure_volts core */
    double temp_c;           /* measure_temp */
} sensor_status_t;

int  sensors_init(void);
void buzzer_set(int on);
void sensors_get_status(sensor_status_t *out);
void sensors_shutdown(void);

/* ---------------------------------------------------------------------------
 * camera.c
 * ------------------------------------------------------------------------- */
typedef struct {
    int  ok;            /* 최근 2초 안에 프레임이 들어왔음 */
    int  unit;          /* 사용 중인 카메라 유닛 (1 = 컬러바 시뮬레이터) */
    int  opened;
    int  jpeg;          /* turbojpeg 사용 중 */
    int  width, height; /* 전송 해상도 */
    int  src_w, src_h, src_type;
    double fps;
    int vision_valid, vision_points, vision_estimated, vision_observed_pairs;
    float vision_history_age_ms;
    float vision_confidence, vision_offset;
    double vision_ms, vision_frame_ms;
    float vision_roi[8];
    char err[96];
} camera_status_t;

int  camera_init(int enable, int unit);   /* unit <= 0 이면 기본값 */
void camera_get_status(camera_status_t *out);
void camera_shutdown(void);
int camera_set_vision_roi(const float corners[8]);

/* ---------------------------------------------------------------------------
 * web.c
 * ------------------------------------------------------------------------- */
typedef void (*ws_text_handler_t)(const char *msg, int len);
typedef void (*ws_empty_handler_t)(void);

int  web_start(int port, const char *html_path,
               ws_text_handler_t on_text, ws_empty_handler_t on_all_closed);
int  web_client_count(void);
void web_broadcast_text(const char *s, int len);
void web_broadcast_binary(const void *data, int len);
/* /status (HTTP GET) 용: main.c 가 채움 */
int  build_status_json(char *buf, int size);

#endif
