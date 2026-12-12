/*
 * main.c - team10 Raspbot 웹 대시보드 서버 (QNX 8.0 / RPi5)
 *
 *   ./raspbot_dash [-p 포트] [-w dashboard.html 경로] [-n] [-c] [-u 카메라유닛]
 *     -n  dry-run: I2C 사용 안 함 (모터/서보 명령은 화면에만 반영)
 *     -c  카메라 사용 안 함
 *     -u  카메라 유닛 (기본 3 = CAM/DISP0 의 IMX708, 1 = 컬러바 시뮬레이터)
 *
 * 스레드 구성 (우선순위는 robot.h)
 *   main        : 시그널 대기 (Ctrl+C -> 모터 정지 후 종료)
 *   watchdog    : 50ms 주기, 500ms 동안 move 명령 없으면 정지
 *   status      : 100ms 주기, 상태 JSON 을 모든 WebSocket 에 방송
 *   i2c         : motor.c
 *   sensors     : sensors.c (초음파/라인), power: vcgencmd
 *   camera      : camera.c
 *   web-*       : web.c (accept + 클라이언트별)
 */
#include <errno.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#include <sched.h>

#include "robot.h"

#define WATCHDOG_MS       500
#define WATCHDOG_PERIOD    50
#define STATUS_PERIOD     100

static volatile double last_move_ms;
static volatile int    wd_tripped;     /* 마지막 정지가 watchdog 때문이었음 */
static volatile unsigned wd_trips;
static int dry_run;
static int monitor_mode;     /* -M: 자율주행 프로세스 모니터 + 켜기/출발/정지/끄기 */

/* ============================== 공용 유틸 ================================ */
double now_ms(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec * 1000.0 + ts.tv_nsec / 1e6;
}

void ts_after_ms(struct timespec *ts, int ms)
{
    clock_gettime(CLOCK_MONOTONIC, ts);
    ts->tv_sec  += ms / 1000;
    ts->tv_nsec += (long)(ms % 1000) * 1000000L;
    if (ts->tv_nsec >= 1000000000L) { ts->tv_sec++; ts->tv_nsec -= 1000000000L; }
}

void cond_init_mono(pthread_cond_t *c)
{
    pthread_condattr_t a;
    pthread_condattr_init(&a);
    pthread_condattr_setclock(&a, CLOCK_MONOTONIC);
    pthread_cond_init(c, &a);
    pthread_condattr_destroy(&a);
}

int start_thread(pthread_t *t, int prio, void *(*fn)(void *), void *arg, const char *name)
{
    pthread_attr_t a;
    struct sched_param sp;
    pthread_attr_init(&a);
    pthread_attr_setinheritsched(&a, PTHREAD_EXPLICIT_SCHED);
    pthread_attr_setschedpolicy(&a, SCHED_RR);
    memset(&sp, 0, sizeof(sp));
    sp.sched_priority = prio;
    pthread_attr_setschedparam(&a, &sp);
    int rc = pthread_create(t, &a, fn, arg);
    pthread_attr_destroy(&a);
    if (rc != 0) {
        fprintf(stderr, "[main] %s 우선순위 %d 설정 실패(%s) - 기본값으로 생성\n",
                name, prio, strerror(rc));
        rc = pthread_create(t, NULL, fn, arg);
    }
    if (rc != 0) {
        fprintf(stderr, "[main] %s 스레드 생성 실패: %s\n", name, strerror(rc));
        return -1;
    }
    pthread_setname_np(*t, name);   /* pidin 에서 스레드 이름 보임 */
    return 0;
}

/* ============================ JSON 파싱 (최소) ============================ */
static const char *json_find(const char *m, const char *key)
{
    char pat[32];
    snprintf(pat, sizeof(pat), "\"%s\"", key);
    const char *p = strstr(m, pat);
    if (!p) return NULL;
    p += strlen(pat);
    while (*p == ' ' || *p == '\t') p++;
    if (*p != ':') return NULL;
    p++;
    while (*p == ' ' || *p == '\t') p++;
    return p;
}

static int json_str(const char *m, const char *key, char *out, int size)
{
    const char *p = json_find(m, key);
    if (!p || *p != '"') return 0;
    p++;
    int i = 0;
    while (*p && *p != '"' && i < size - 1) out[i++] = *p++;
    out[i] = 0;
    return 1;
}

static int json_num(const char *m, const char *key, double *v)
{
    const char *p = json_find(m, key);
    if (!p) return 0;
    char *end;
    double d = strtod(p, &end);
    if (end == p) return 0;
    *v = d;
    return 1;
}

static int json_bool(const char *m, const char *key, int *v)
{
    const char *p = json_find(m, key);
    if (!p) return 0;
    if (strncmp(p, "true", 4) == 0)  { *v = 1; return 1; }
    if (strncmp(p, "false", 5) == 0) { *v = 0; return 1; }
    double d;
    if (json_num(m, key, &d)) { *v = d != 0; return 1; }
    return 0;
}

/* ============================== 명령 처리 ================================ */
static void on_ws_text(const char *msg, int len)
{
    (void)len;
    char cmd[24];
    if (!json_str(msg, "cmd", cmd, sizeof(cmd)))
        return;

    if (monitor_mode) {
        /* 모니터 모드: 수동 조작(move/servo/buzzer)은 받지 않음 - 하드웨어는 자율주행 프로세스 것 */
        double sp = 70, ln = 0;      /* 정지선 도착 판단 기본 끔 (대회에서 정지 불필요) */
        int obs = 1;
        json_num(msg, "speed", &sp);
        json_num(msg, "lines", &ln);
        json_bool(msg, "obs", &obs);
        /* 일반 "stop"(창 포커스 잃음 등)은 무시. 비상정지 버튼/스페이스는 화면에서 auto_stop 을 직접 보냄 */
        if (strcmp(cmd, "servo") == 0) {          /* 카메라 각도 맞추기 (control_service 경유) */
            double id = 0, ang = 90;
            if (json_num(msg, "id", &id) && json_num(msg, "angle", &ang))
                monitor_servo((int)id, (int)ang);
            return;
        }
        if (strcmp(cmd, "cam_save") == 0) { monitor_cam_save(); return; }
        if (strcmp(cmd, "avoid_save") == 0) {     /* 장애물 회피 단계 설정 -> avoid.conf */
            monitor_view_t cur;
            monitor_get(&cur);
            int v[12];
            for (int i = 0; i < 12; i++) {
                double d;
                v[i] = json_num(msg, AVOID_KEYS[i], &d) ? (int)(d + 0.5) : cur.av[i];
            }
            monitor_avoid_save(v);
            return;
        }
        if (strcmp(cmd, "lane_save") == 0) {      /* 코너 값 -> lane.conf (켤 때 적용) */
            monitor_view_t cur;
            monitor_get(&cur);
            float v[5];
            for (int i = 0; i < 5; i++) {
                double d;
                v[i] = json_num(msg, LANE_KEYS[i], &d) ? (float)d : cur.ln[i];
            }
            monitor_lane_save(v);
            return;
        }
        monitor_command(cmd, (int)sp, (int)ln, obs);
        return;
    }

    if (strcmp(cmd, "move") == 0) {
        double l = 0, r = 0;
        json_num(msg, "l", &l);
        json_num(msg, "r", &r);
        last_move_ms = now_ms();
        wd_tripped = 0;
        motor_set((int)l, (int)r);
    } else if (strcmp(cmd, "stop") == 0) {
        motor_stop();
    } else if (strcmp(cmd, "servo") == 0) {
        double id = 0, ang = 90;
        if (json_num(msg, "id", &id) && json_num(msg, "angle", &ang))
            servo_set((int)id, (int)ang);
    } else if (strcmp(cmd, "buzzer") == 0) {
        int on = 0;
        json_bool(msg, "on", &on);
        buzzer_set(on);
    }
    /* "hb" 등 그 외는 무시 */
}

static void on_all_closed(void)
{
    if (monitor_mode)       /* 모니터 모드: 브라우저가 닫혀도 자율주행은 계속 (Wi-Fi 끊김에 차가 서지 않게) */
        return;
    fprintf(stderr, "[main] 모든 브라우저 연결 끊김 -> 정지\n");
    motor_stop();
    buzzer_set(0);
}

/* ============================== 상태 JSON ================================ */
static int json_escape(char *dst, int size, const char *src)
{
    int o = 0;
    for (; *src && o < size - 2; src++) {
        unsigned char ch = (unsigned char)*src;
        if (ch == '"' || ch == '\\') { dst[o++] = '\\'; dst[o++] = (char)ch; }
        else if (ch < 0x20)          { dst[o++] = ' '; }
        else                         { dst[o++] = (char)ch; }
    }
    dst[o] = 0;
    return o;
}

int build_status_json(char *buf, int size)
{
    motor_status_t  m;
    sensor_status_t s;
    camera_status_t c;
    motor_get_status(&m);
    sensors_get_status(&s);
    camera_get_status(&c);

    /* 모니터 모드: 센서·모터 값은 자율주행 프로세스(sensor/control_service)에서 받은 것으로 채움 */
    char autoj[1000] = "";
    if (monitor_mode) {
        monitor_view_t v;
        monitor_get(&v);
        s.ultrasonic_cm = v.sen_ok ? v.us_cm : -1;
        s.gpio_ok = v.sen_ok;
        for (int i = 0; i < 4; i++) { s.line_raw[i] = v.sen_ok ? v.line[i] : -1; s.line[i] = v.line[i] == 1; }
        m.applied.l_dir = v.left >= 0;  m.applied.l_spd = abs(v.left);
        m.applied.r_dir = v.right >= 0; m.applied.r_spd = abs(v.right);
        m.cmd = m.applied;
        m.i2c_open = v.ctl_ok; m.i2c_ok = v.ctl_ok && v.i2c_ok;
        m.pan = m.tilt = -1;
        char st_esc[48], msg_esc[320];
        json_escape(st_esc, sizeof(st_esc), v.state);
        json_escape(msg_esc, sizeof(msg_esc), v.msg);
        snprintf(autoj, sizeof(autoj),
                 ",\"mode\":\"monitor\",\"auto\":{\"stack\":%s,\"busy\":%s,\"dec_ok\":%s,\"state\":\"%s\","
                 "\"run_s\":%.1f,\"stoplines\":%d,\"target\":%d,\"on_line\":%s,\"speed\":%d,\"steer\":%.2f,"
                 "\"lane_valid\":%s,\"lane_age_ms\":%d,\"obs_stop\":%s,\"obs_cm\":%.0f,\"ctl_timeout\":%s,"
                 "\"msg\":\"%s\",\"cam\":{\"tilt\":%d,\"pan\":%d,\"saved_tilt\":%d,\"saved_pan\":%d,\"offset\":%.3f},"
                 "\"avoid\":[%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d],\"lane\":[%.0f,%.2f,%.2f,%.2f,%.0f]}",
                 v.stack ? "true" : "false", v.busy ? "true" : "false", v.dec_ok ? "true" : "false", st_esc,
                 v.run_s, v.stoplines, v.stopline_target, v.on_line ? "true" : "false", v.cmd_speed, v.cmd_steer,
                 v.lane_valid ? "true" : "false", v.lane_age_ms, v.obs_stop ? "true" : "false", v.obs_cm,
                 v.ctl_timeout ? "true" : "false", msg_esc,
                 v.cam_tilt, v.cam_pan, v.saved_tilt, v.saved_pan, v.saved_offset,
                 v.av[0], v.av[1], v.av[2], v.av[3], v.av[4], v.av[5], v.av[6], v.av[7], v.av[8], v.av[9], v.av[10], v.av[11],
                 v.ln[0], v.ln[1], v.ln[2], v.ln[3], v.ln[4]);
    }

    char us[16], e5[16], cv[16], tc[16], i2c_err[96], cam_err[288];
    if (s.ultrasonic_cm > 0) snprintf(us, sizeof(us), "%.1f", s.ultrasonic_cm);
    else                     strcpy(us, "null");
    if (s.ext5v > 0)  snprintf(e5, sizeof(e5), "%.3f", s.ext5v);  else strcpy(e5, "null");
    if (s.core_v > 0) snprintf(cv, sizeof(cv), "%.4f", s.core_v); else strcpy(cv, "null");
    if (s.temp_c > -100) snprintf(tc, sizeof(tc), "%.1f", s.temp_c); else strcpy(tc, "null");
    json_escape(i2c_err, sizeof(i2c_err), m.last_err);
    json_escape(cam_err, sizeof(cam_err), c.err);

    return snprintf(buf, size,
        "{\"t\":%.0f,"
        "\"ultrasonic_cm\":%s,"
        "\"line\":[%d,%d,%d,%d],\"line_raw\":[%d,%d,%d,%d],"
        "\"motor\":{\"l_dir\":%d,\"l_spd\":%d,\"r_dir\":%d,\"r_spd\":%d},"
        "\"motor_cmd\":{\"l_dir\":%d,\"l_spd\":%d,\"r_dir\":%d,\"r_spd\":%d},"
        "\"servo\":{\"pan\":%d,\"tilt\":%d},"
        "\"buzzer\":%s,\"gpio_ok\":%s,"
        "\"power\":{\"ok\":%s,\"throttled\":\"0x%x\",\"under_voltage\":%s,"
        "\"freq_capped\":%s,\"throttling\":%s,\"under_voltage_seen\":%s,"
        "\"ext5v\":%s,\"core_v\":%s,\"temp_c\":%s},"
        "\"camera_ok\":%s,"
        "\"camera\":{\"unit\":%d,\"opened\":%s,\"jpeg\":%s,\"w\":%d,\"h\":%d,\"src_w\":%d,\"src_h\":%d,"
        "\"src_type\":%d,\"fps\":%.1f,\"err\":\"%s\"},"
        "\"i2c\":{\"open\":%s,\"ok\":%s,\"stuck\":%s,\"tx\":%u,\"errors\":%u,"
        "\"dry_run\":%s,\"last_err\":\"%s\"},"
        "\"watchdog\":{\"timeout_ms\":%d,\"tripped\":%s,\"trips\":%u},"
        "\"clients\":%d%s}",
        now_ms(),
        us,
        s.line[0], s.line[1], s.line[2], s.line[3],
        s.line_raw[0], s.line_raw[1], s.line_raw[2], s.line_raw[3],
        m.applied.l_dir, m.applied.l_spd, m.applied.r_dir, m.applied.r_spd,
        m.cmd.l_dir, m.cmd.l_spd, m.cmd.r_dir, m.cmd.r_spd,
        m.pan, m.tilt,
        s.buzzer ? "true" : "false", s.gpio_ok ? "true" : "false",
        s.power_ok ? "true" : "false", s.throttled,
        (s.throttled & 0x1) ? "true" : "false",
        (s.throttled & 0x2) ? "true" : "false",
        (s.throttled & 0x4) ? "true" : "false",
        (s.throttled & 0x10000) ? "true" : "false",
        e5, cv, tc,
        c.ok ? "true" : "false",
        c.unit, c.opened ? "true" : "false", c.jpeg ? "true" : "false", c.width, c.height,
        c.src_w, c.src_h, c.src_type, c.fps, cam_err,
        m.i2c_open ? "true" : "false", m.i2c_ok ? "true" : "false",
        m.i2c_stuck ? "true" : "false", m.tx_count, m.err_count,
        dry_run ? "true" : "false", i2c_err,
        WATCHDOG_MS, wd_tripped ? "true" : "false", wd_trips,
        web_client_count(), autoj);
}

/* =============================== 스레드 ================================== */
static void *watchdog_main(void *arg)
{
    (void)arg;
    struct timespec next;
    clock_gettime(CLOCK_MONOTONIC, &next);
    for (;;) {
        motor_status_t m;
        motor_get_status(&m);
        int moving = m.cmd.l_spd || m.cmd.r_spd;
        if (moving && now_ms() - last_move_ms > WATCHDOG_MS) {
            motor_stop();
            wd_tripped = 1;
            wd_trips++;
            fprintf(stderr, "[watchdog] %dms 동안 명령 없음 -> 정지\n", WATCHDOG_MS);
        }
        next.tv_nsec += WATCHDOG_PERIOD * 1000000L;
        while (next.tv_nsec >= 1000000000L) { next.tv_sec++; next.tv_nsec -= 1000000000L; }
        clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next, NULL);
    }
    return NULL;
}

static void *status_main(void *arg)
{
    (void)arg;
    char buf[3072];
    struct timespec next;
    clock_gettime(CLOCK_MONOTONIC, &next);
    for (;;) {
        if (web_client_count() > 0) {
            int n = build_status_json(buf, sizeof(buf));
            if (n > 0 && n < (int)sizeof(buf))
                web_broadcast_text(buf, n);
        }
        next.tv_nsec += STATUS_PERIOD * 1000000L;
        while (next.tv_nsec >= 1000000000L) { next.tv_sec++; next.tv_nsec -= 1000000000L; }
        clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next, NULL);
    }
    return NULL;
}

/* ================================ main =================================== */
static void usage(const char *p)
{
    fprintf(stderr,
            "사용법: %s [-p 포트] [-w dashboard.html] [-n] [-c] [-u 유닛]\n"
            "  -p  HTTP 포트 (기본 8080)\n"
            "  -w  대시보드 HTML 경로 (기본: 실행파일과 같은 폴더의 dashboard.html)\n"
            "  -n  dry-run: I2C 안 씀\n"
            "  -c  카메라 끔\n"
            "  -u  카메라 유닛 (기본 3 = CAM/DISP0, 4 = CAM/DISP1, 1 = 컬러바 시뮬레이터)\n"
            "  -M  모니터 모드: 하드웨어를 직접 쓰지 않고 자율주행 프로세스 상태 보기 + 켜기/출발/정지/끄기 버튼\n"
            "  -R  (모니터 모드) run_track.sh 가 있는 폴더 (기본 $HOME/rb)\n", p);
}

int main(int argc, char *argv[])
{
    int port = 8080, cam = 1, cam_unit = 0, opt;
    static char html[512];

    /* 기본 HTML 경로 = 실행파일 폴더/dashboard.html */
    const char *slash = strrchr(argv[0], '/');
    if (slash)
        snprintf(html, sizeof(html), "%.*s/dashboard.html", (int)(slash - argv[0]), argv[0]);
    else
        snprintf(html, sizeof(html), "dashboard.html");

    const char *rb_dir = NULL;
    while ((opt = getopt(argc, argv, "p:w:ncu:MR:h")) != -1) {
        switch (opt) {
        case 'M': monitor_mode = 1; break;
        case 'R': rb_dir = optarg; break;
        case 'p': port = atoi(optarg); break;
        case 'w': snprintf(html, sizeof(html), "%s", optarg); break;
        case 'n': dry_run = 1; break;
        case 'c': cam = 0; break;
        case 'u': cam_unit = atoi(optarg); break;
        default:  usage(argv[0]); return 1;
        }
    }

    /* SIGINT/SIGTERM 은 main 스레드의 sigwait 로만 받는다 (모든 스레드에서 차단) */
    sigset_t sigs;
    sigemptyset(&sigs);
    sigaddset(&sigs, SIGINT);
    sigaddset(&sigs, SIGTERM);
    pthread_sigmask(SIG_BLOCK, &sigs, NULL);
    signal(SIGPIPE, SIG_IGN);

    fprintf(stderr, "=== team10 Raspbot dashboard ===\n");
    last_move_ms = now_ms();

    if (monitor_mode) {
        /* 모터·GPIO·카메라는 자율주행 프로세스가 쓰므로 건드리지 않음 */
        sensors_init(0);               /* 전원 정보(vcgencmd)만 */
        camera_init_shm();             /* camera_service 공유메모리 영상 */
        monitor_init(rb_dir);
    } else {
        motor_init(dry_run);
        sensors_init(1);
        camera_init(cam, cam_unit);
    }
    if (web_start(port, html, on_ws_text, on_all_closed) != 0) {
        fprintf(stderr, "[main] 웹서버 시작 실패 (포트 %d 사용 중?)\n", port);
        if (!monitor_mode) motor_shutdown();
        return 1;
    }

    pthread_t wd, stt;
    if (!monitor_mode)
        start_thread(&wd, PRIO_WATCHDOG, watchdog_main, NULL, "watchdog");
    start_thread(&stt, PRIO_STATUS, status_main, NULL, "status");

    int sig = 0;
    sigwait(&sigs, &sig);
    fprintf(stderr, "\n[main] 시그널 %d - %s 종료\n", sig, monitor_mode ? "모니터" : "정지 후");
    if (!monitor_mode) {
        motor_shutdown();
        sensors_shutdown();
    }
    camera_shutdown();
    usleep(100000);
    return 0;
}
