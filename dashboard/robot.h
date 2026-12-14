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

int  sensors_init(int use_gpio);          /* use_gpio=0: 전원 정보(vcgencmd)만 (모니터 모드) */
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
    char err[128];
} camera_status_t;

int  camera_init(int enable, int unit);   /* unit <= 0 이면 기본값 */
int  camera_init_shm(void);               /* 모니터 모드: camera_service 공유메모리에서 읽기 */
void camera_get_status(camera_status_t *out);
void camera_shutdown(void);

/* ---------------------------------------------------------------------------
 * monitor.c  (모니터 모드 -M: 자율주행 프로세스 상태 보기 + 켜기/출발/정지/끄기)
 * ------------------------------------------------------------------------- */
typedef struct {
    int    active;                       /* 모니터 모드로 실행 중 */
    int    busy;                         /* 켜기/끄기 스크립트 실행 중 */
    int    stack;                        /* 자율주행 프로세스가 하나라도 떠 있음 */
    int    dec_ok, ctl_ok, sen_ok;       /* 이번 조회 응답 받음 */
    char   state[24];                    /* decision 상태 이름 */
    double run_s;
    int    stoplines, stopline_target, on_line;
    int    cmd_speed;
    float  cmd_steer;
    int    lane_valid, lane_age_ms, obs_stop, obs_age_ms;
    float  obs_cm;
    int    left, right, ctl_timeout, i2c_ok;
    float  us_cm;
    int    line[4];
    char   msg[288];                     /* 마지막 버튼 동작 결과 */
    int    cam_tilt, cam_pan;            /* 지금 카메라 서보 각도 (ID1 상하, ID2 좌우) */
    int    saved_tilt, saved_pan;        /* camera.conf 에 저장된 고정값 (켜기 때 적용) */
    float  saved_offset;                 /* camera.conf 의 OFFSET (중앙 보정) */
    int    av[12];                       /* avoid.conf: DIST SPEED A1 T1 A2 T2 S A3 T3 A4 T4 RK */
    float  ln[5];                        /* lane.conf: CDELAY KS LOOKF SMAX CSPEED (자율주행 켤 때 적용) */
} monitor_view_t;

int  monitor_init(const char *rb_dir);   /* NULL 이면 $HOME/rb */
void monitor_get(monitor_view_t *out);
void monitor_command(const char *cmd, int speed, int lines, int obs);
void monitor_servo(int id, int angle);   /* 카메라 서보 (control_service 경유, 자율주행이 켜져 있어야 함) */
void monitor_cam_save(void);             /* 지금 각도를 camera.conf 에 저장 */
void monitor_avoid_save(const int v[12]); /* 장애물 회피 단계 설정을 avoid.conf 에 저장 (decision 이 1초 안에 적용) */
extern const char *const AVOID_KEYS[12];
void monitor_lane_save(const float v[5]);  /* 코너 값을 lane.conf 에 저장 (다음 '자율주행 켜기'부터) */
extern const char *const LANE_KEYS[5];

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
