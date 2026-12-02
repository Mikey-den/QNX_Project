/*
 * sensors.c - GPIO 센서(초음파, 라인 4ch), 부저, 전원 상태(vcgencmd)
 *
 * ── QNX RPi5 GPIO 접근 방법 (확인 완료 2026-11-25) ─────────────────────────
 *  QNX Quick Start 이미지에는 /usr/bin/rpi_gpio 리소스 매니저가 떠 있고
 *  /dev/gpio/<BCM번호> 파일과 /dev/gpio/msg 를 제공한다.
 *    방향 설정 : write "in" | "out"      (예: echo -n in  > /dev/gpio/22)
 *    출력      : write "on" | "off"      (예: echo -n on  > /dev/gpio/12)
 *    입력      : read  -> "0" | "1"      (예: cat /dev/gpio/22)
 *  * "in"/"out"을 한 번도 안 쓴 핀을 읽으면 ENXIO(No such device or address).
 *  * 풀업/풀다운은 이 인터페이스로 못 바꿈 -> 필요하면 sudo gpio-rp1 set <핀> pu|pd
 *  * 확인 도구: sudo gpio-rp1 get <핀>   (현재 func/level/pull 출력)
 *  * 같은 fd 로 다시 읽을 때는 lseek(fd,0,SEEK_SET) 필수 (pread offset 무시됨).
 *  * /dev/gpio/msg + rpi_gpio_msg_t(MsgSend) 방식도 있지만 헤더가 SDK에 없어 텍스트 방식 사용.
 *  * 이 코드는 Linux sysfs(/sys/class/gpio)를 쓰지 않는다.
 *
 * ── 핀 번호 ── RPI_SETUP_NOTES.md §7 (확장보드 실크스크린) 기준. 다르면 아래 #define만 수정.
 */
#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#include <sys/neutrino.h>
#include <sys/syspage.h>

#include "robot.h"

/* ---- 핀 설정 (BCM 번호) ------------------------------------------------------ */
#define PIN_US_TRIG        23     /* 40핀 16번 */
#define PIN_US_ECHO        24     /* 40핀 18번 */
#define PIN_LINE_X1        22     /* 40핀 15번 */
#define PIN_LINE_X2        27     /* 40핀 13번 */
#define PIN_LINE_X3        17     /* 40핀 11번 */
#define PIN_LINE_X4         4     /* 40핀  7번 */
#define PIN_BUZZER         12     /* 40핀 32번 (FM) */

#define LINE_BLACK_LEVEL    1     /* 검은 선 위에서 GPIO 값. 반대로 나오면 0 으로 */
#define BUZZER_ON_LEVEL     1     /* 액티브-하이 부저 가정 */
#define BUZZER_MAX_MS    3000     /* 안전: 이 시간 지나면 자동 OFF */

#define SENSOR_PERIOD_MS   50     /* 라인센서 20Hz, 초음파는 2회에 1번(10Hz) */
#define US_RISE_TIMEOUT_US 5000   /* TRIG 후 ECHO 상승까지 */
#define US_ECHO_TIMEOUT_US 30000  /* ECHO 폭 최대 (~5m) */
#define US_MIN_CM          2.0
#define US_MAX_CM        400.0

#define POWER_PERIOD_MS  2000

/* ---- 상태 ------------------------------------------------------------------- */
static pthread_mutex_t lock = PTHREAD_MUTEX_INITIALIZER;
static sensor_status_t st;
static double buzzer_on_since;

static int fd_trig = -1, fd_echo = -1, fd_buzz = -1;
static int fd_line[4] = { -1, -1, -1, -1 };
static const int line_pins[4] = { PIN_LINE_X1, PIN_LINE_X2, PIN_LINE_X3, PIN_LINE_X4 };

static volatile int quit;
static pthread_t sensor_thread, power_thread;
static uint64_t cps;   /* ClockCycles() 초당 사이클 */

/* ---- GPIO (rpi_gpio 텍스트 인터페이스) ------------------------------------- */
static int gpio_open(int pin, const char *dir)
{
    char path[32];
    snprintf(path, sizeof(path), "/dev/gpio/%d", pin);
    int fd = open(path, O_RDWR);
    if (fd < 0) {
        fprintf(stderr, "[gpio] open %s: %s\n", path, strerror(errno));
        return -1;
    }
    if (write(fd, dir, strlen(dir)) < 0) {
        fprintf(stderr, "[gpio] %s <- \"%s\": %s\n", path, dir, strerror(errno));
        close(fd);
        return -1;
    }
    return fd;
}

static inline int gpio_read(int fd)
{
    char c[4];
    if (fd < 0)
        return -1;
    /* rpi_gpio 는 pread 의 offset 을 무시하고 OCB 위치를 쓰므로 (두 번째부터 EOF)
       매번 lseek(0) 후 read 해야 한다. (2026-11-25 파이에서 확인) */
    if (lseek(fd, 0, SEEK_SET) < 0 || read(fd, c, sizeof(c)) <= 0)
        return -1;
    return c[0] == '1';
}

static inline int gpio_write(int fd, int v)
{
    if (fd < 0)
        return -1;
    const char *s = v ? "on" : "off";
    lseek(fd, 0, SEEK_SET);
    return write(fd, s, strlen(s)) < 0 ? -1 : 0;
}

/* ---- 초음파 (HC-SR04 계열) -------------------------------------------------- */
static inline double cyc_to_us(uint64_t c) { return (double)c * 1e6 / (double)cps; }

static double ultrasonic_measure(void)
{
    if (fd_trig < 0 || fd_echo < 0)
        return -1;

    /* 이전 에코가 아직 HIGH 면 잠깐 기다림 */
    uint64_t t0 = ClockCycles();
    while (gpio_read(fd_echo) == 1)
        if (cyc_to_us(ClockCycles() - t0) > US_ECHO_TIMEOUT_US)
            return -1;

    /* 10us 이상 TRIG 펄스 (메시지 왕복 시간이 있어 실제로는 더 김 -> 문제 없음) */
    gpio_write(fd_trig, 1);
    nanospin_ns(10000);
    gpio_write(fd_trig, 0);

    t0 = ClockCycles();
    int v;
    while ((v = gpio_read(fd_echo)) == 0)
        if (cyc_to_us(ClockCycles() - t0) > US_RISE_TIMEOUT_US)
            return -1;
    if (v < 0)
        return -1;

    uint64_t rise = ClockCycles();
    while ((v = gpio_read(fd_echo)) == 1)
        if (cyc_to_us(ClockCycles() - rise) > US_ECHO_TIMEOUT_US)
            return -1;
    uint64_t fall = ClockCycles();

    double cm = cyc_to_us(fall - rise) / 58.0;   /* 음속 343m/s 왕복 */
    if (cm < US_MIN_CM || cm > US_MAX_CM)
        return -1;
    return cm;
}

static double median3(double a, double b, double c)
{
    if (a > b) { double t = a; a = b; b = t; }
    if (b > c) { double t = b; b = c; c = t; }
    if (a > b) { double t = a; a = b; b = t; }
    return b;
}

static void *sensor_main(void *arg)
{
    (void)arg;
    struct timespec next;
    clock_gettime(CLOCK_MONOTONIC, &next);
    double hist[3] = { -1, -1, -1 };
    int hi = 0, tick = 0, fails = 0;

    while (!quit) {
        int raw[4], line[4];
        for (int i = 0; i < 4; i++) {
            raw[i]  = gpio_read(fd_line[i]);
            line[i] = raw[i] < 0 ? 0 : (raw[i] == LINE_BLACK_LEVEL);
        }

        double us = -2;   /* -2 = 이번 주기엔 측정 안 함 */
        if ((tick++ & 1) == 0) {
            double m = ultrasonic_measure();
            if (m > 0) {
                hist[hi++ % 3] = m;
                fails = 0;
                us = (hist[0] > 0 && hist[1] > 0 && hist[2] > 0)
                         ? median3(hist[0], hist[1], hist[2]) : m;
            } else if (++fails >= 3) {
                us = -1;  /* 3번 연속 실패해야 "측정 불가" */
            }
        }

        pthread_mutex_lock(&lock);
        memcpy(st.line_raw, raw, sizeof(raw));
        memcpy(st.line, line, sizeof(line));
        if (us > -2)
            st.ultrasonic_cm = us;
        if (st.buzzer && now_ms() - buzzer_on_since > BUZZER_MAX_MS) {
            gpio_write(fd_buzz, !BUZZER_ON_LEVEL);
            st.buzzer = 0;
        }
        pthread_mutex_unlock(&lock);

        next.tv_nsec += SENSOR_PERIOD_MS * 1000000L;
        while (next.tv_nsec >= 1000000000L) { next.tv_sec++; next.tv_nsec -= 1000000000L; }
        clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next, NULL);
    }
    return NULL;
}

/* ---- 전원 (vcgencmd) -------------------------------------------------------- */
static int run_cmd(const char *cmd, char *out, int size)
{
    FILE *p = popen(cmd, "r");
    if (!p)
        return -1;
    int n = (int)fread(out, 1, size - 1, p);
    out[n < 0 ? 0 : n] = 0;
    return pclose(p) == 0 && n > 0 ? 0 : -1;
}

static void *power_main(void *arg)
{
    (void)arg;
    char buf[256];
    while (!quit) {
        unsigned thr = 0;
        double ext5v = -1, core = -1, temp = -1000;
        int ok = 0;

        if (run_cmd("vcgencmd get_throttled 2>/dev/null", buf, sizeof(buf)) == 0) {
            char *p = strstr(buf, "throttled=");
            if (p) { thr = (unsigned)strtoul(p + 10, NULL, 0); ok = 1; }
        }
        if (run_cmd("vcgencmd pmic_read_adc EXT5V_V 2>/dev/null", buf, sizeof(buf)) == 0) {
            char *p = strchr(buf, '=');   /* "EXT5V_V volt(24)=5.13220000V" */
            if (p) ext5v = atof(p + 1);
        }
        if (run_cmd("vcgencmd measure_volts core 2>/dev/null", buf, sizeof(buf)) == 0) {
            char *p = strstr(buf, "volt=");
            if (p) core = atof(p + 5);
        }
        if (run_cmd("vcgencmd measure_temp 2>/dev/null", buf, sizeof(buf)) == 0) {
            char *p = strstr(buf, "temp=");
            if (p) temp = atof(p + 5);
        }

        pthread_mutex_lock(&lock);
        st.power_ok  = ok;
        st.throttled = thr;
        st.ext5v     = ext5v;
        st.core_v    = core;
        st.temp_c    = temp;
        pthread_mutex_unlock(&lock);

        for (int i = 0; i < POWER_PERIOD_MS / 100 && !quit; i++)
            usleep(100000);
    }
    return NULL;
}

/* ---- 공개 API --------------------------------------------------------------- */
int sensors_init(int use_gpio)
{
    cps = SYSPAGE_ENTRY(qtime)->cycles_per_sec;
    memset(&st, 0, sizeof(st));
    st.ultrasonic_cm = -1;
    st.ext5v = st.core_v = -1;
    st.temp_c = -1000;

    if (!use_gpio) {       /* 모니터 모드: GPIO 는 sensor_service 가 쓰므로 전원 정보만 */
        start_thread(&power_thread, PRIO_POWER, power_main, NULL, "power");
        return 0;
    }

    fd_trig = gpio_open(PIN_US_TRIG, "out");
    fd_echo = gpio_open(PIN_US_ECHO, "in");
    fd_buzz = gpio_open(PIN_BUZZER, "out");
    gpio_write(fd_trig, 0);
    gpio_write(fd_buzz, !BUZZER_ON_LEVEL);
    int ok = fd_trig >= 0 && fd_echo >= 0 && fd_buzz >= 0;
    for (int i = 0; i < 4; i++) {
        fd_line[i] = gpio_open(line_pins[i], "in");
        ok = ok && fd_line[i] >= 0;
    }
    st.gpio_ok = ok;
    if (!ok)
        fprintf(stderr, "[sensors] 일부 GPIO 열기 실패 - 해당 값은 -1/0 으로 표시됨\n");

    start_thread(&sensor_thread, PRIO_SENSORS, sensor_main, NULL, "sensors");
    start_thread(&power_thread, PRIO_POWER, power_main, NULL, "power");
    return 0;
}

void buzzer_set(int on)
{
    pthread_mutex_lock(&lock);
    if (gpio_write(fd_buzz, on ? BUZZER_ON_LEVEL : !BUZZER_ON_LEVEL) == 0) {
        st.buzzer = on ? 1 : 0;
        if (on)
            buzzer_on_since = now_ms();
    }
    pthread_mutex_unlock(&lock);
}

void sensors_get_status(sensor_status_t *out)
{
    pthread_mutex_lock(&lock);
    *out = st;
    pthread_mutex_unlock(&lock);
}

void sensors_shutdown(void)
{
    buzzer_set(0);
    quit = 1;
}
