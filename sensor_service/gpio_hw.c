/*
 * gpio_hw.c - GPIO 센서 읽기 (dashboard/sensors.c 에서 옮겨 옴)
 *
 * QNX RPi5 GPIO: /usr/bin/rpi_gpio 리소스 매니저의 /dev/gpio/<BCM번호>
 *   방향: write "in" | "out"   출력: write "on" | "off"   입력: read -> "0" | "1"
 *   같은 fd 로 다시 읽을 때는 lseek(fd, 0, SEEK_SET) 필수 (pread 의 offset 을 무시함)
 */
#include <sys/syspage.h>
#include "rb_ipc.h"
#include "gpio_hw.h"

#define US_RISE_TIMEOUT_US   5000
#define US_ECHO_TIMEOUT_US  30000
#define US_MIN_CM             2.0
#define US_MAX_CM           400.0

static int fd_trig = -1, fd_echo = -1;
static int fd_line[4] = { -1, -1, -1, -1 };
static int fd_ir[2] = { -1, -1 };
static uint64_t cps;

static int gpio_open(int pin, const char *dir)
{
    char path[32];
    snprintf(path, sizeof(path), "/dev/gpio/%d", pin);
    int fd = open(path, O_RDWR);
    if (fd < 0) {
        fprintf(stderr, "[gpio] %s 열기 실패: %s\n", path, strerror(errno));
        return -1;
    }
    if (write(fd, dir, strlen(dir)) < 0) {
        fprintf(stderr, "[gpio] %s <- %s 실패: %s\n", path, dir, strerror(errno));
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
    if (lseek(fd, 0, SEEK_SET) < 0 || read(fd, c, sizeof(c)) <= 0)
        return -1;
    return c[0] == '1';
}

static inline void gpio_write(int fd, int v)
{
    if (fd < 0) return;
    lseek(fd, 0, SEEK_SET);
    write(fd, v ? "on" : "off", v ? 2 : 3);
}

int gpio_hw_init(int use_ir)
{
    static const int pins[4] = { PIN_LINE_X1, PIN_LINE_X2, PIN_LINE_X3, PIN_LINE_X4 };
    cps = SYSPAGE_ENTRY(qtime)->cycles_per_sec;
    fd_trig = gpio_open(PIN_US_TRIG, "out");
    fd_echo = gpio_open(PIN_US_ECHO, "in");
    gpio_write(fd_trig, 0);
    int ok = fd_trig >= 0 && fd_echo >= 0;
    for (int i = 0; i < 4; i++) {
        fd_line[i] = gpio_open(pins[i], "in");
        ok = ok && fd_line[i] >= 0;
    }
    if (use_ir) {
        fd_ir[0] = gpio_open(PIN_IR_LEFT, "in");
        fd_ir[1] = gpio_open(PIN_IR_RIGHT, "in");
    }
    return ok ? 0 : -1;
}

static inline double cyc_us(uint64_t c) { return (double)c * 1e6 / (double)cps; }

double gpio_hw_ultrasonic_cm(void)
{
    if (fd_trig < 0 || fd_echo < 0)
        return -1;
    uint64_t t0 = ClockCycles();
    while (gpio_read(fd_echo) == 1)                 /* 이전 에코가 남아 있으면 기다림 */
        if (cyc_us(ClockCycles() - t0) > US_ECHO_TIMEOUT_US)
            return -1;

    gpio_write(fd_trig, 1);
    nanospin_ns(10000);
    gpio_write(fd_trig, 0);

    int v;
    t0 = ClockCycles();
    while ((v = gpio_read(fd_echo)) == 0)
        if (cyc_us(ClockCycles() - t0) > US_RISE_TIMEOUT_US)
            return -1;
    if (v < 0)
        return -1;
    uint64_t rise = ClockCycles();
    while ((v = gpio_read(fd_echo)) == 1)
        if (cyc_us(ClockCycles() - rise) > US_ECHO_TIMEOUT_US)
            return US_MAX_CM;          /* 반사가 안 돌아옴 = 앞이 멀리 비어 있음 (고장 아님) */
    double cm = cyc_us(ClockCycles() - rise) / 58.0;
    if (cm > US_MAX_CM) return US_MAX_CM;
    return cm < US_MIN_CM ? -1 : cm;   /* ECHO 가 아예 안 올라오는 경우만 -1 (센서 이상) */
}

int gpio_hw_line_raw(int idx)
{
    return (idx < 0 || idx > 3) ? -1 : gpio_read(fd_line[idx]);
}

int gpio_hw_ir(int idx)
{
    if (idx < 0 || idx > 1 || fd_ir[idx] < 0)
        return -1;
    int v = gpio_read(fd_ir[idx]);
    return v < 0 ? -1 : (v == IR_ACTIVE_LEVEL);
}
