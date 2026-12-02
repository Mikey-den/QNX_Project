/*
 * motor_hw.c - 확장보드 MCU(0x16) I2C 출력 (dashboard/motor.c 에서 옮겨 옴)
 *
 * 프로토콜 (Yahboom Raspbot)
 *   모터 : [0x01, L방향(1전진/0후진), L속도 0~255, R방향, R속도]
 *   정지 : [0x02, 0x00]
 *   서보 : [0x03, 서보ID, 각도 0~180]   (ID 1 = 상하, ID 2 = 좌우, 2026-12-02 확인)
 */
#include <devctl.h>
#include <hw/i2c.h>
#include "rb_ipc.h"
#include "motor_hw.h"

#define I2C_DEV          "/dev/i2c1"
#define MCU_ADDR         0x16
#define I2C_TIMEOUT_NS   100000000ULL     /* devctl 커널 타임아웃 100ms */
#define REFRESH_MS       200              /* 같은 값이라도 이 주기로 재전송 (MCU 쪽 유실 대비) */
#define STUCK_MS         200

static pthread_mutex_t lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t  cond;
static int  want_l, want_r, motor_dirty = 1;
static int  servo_angle[3], servo_dirty[3];
static motor_hw_status_t st;
static uint64_t busy_since, last_tx_ns;
static int  fd = -1, dry;
static motor_cal_t cal = { 0, 1.0f, 1.0f };

static int i2c_write(const unsigned char *data, int len)
{
    struct { i2c_send_t hdr; unsigned char buf[8]; } msg;
    if (dry)
        return 0;
    if (fd < 0)
        return ENODEV;
    memset(&msg, 0, sizeof(msg));
    msg.hdr.slave.addr = MCU_ADDR;
    msg.hdr.slave.fmt  = I2C_ADDRFMT_7BIT;
    msg.hdr.len        = len;
    msg.hdr.stop       = 1;
    memcpy(msg.buf, data, len);
    uint64_t to = I2C_TIMEOUT_NS;
    TimerTimeout(CLOCK_MONOTONIC, _NTO_TIMEOUT_SEND | _NTO_TIMEOUT_REPLY, NULL, &to, NULL);
    return devctl(fd, DCMD_I2C_SEND, &msg, sizeof(i2c_send_t) + len, NULL);
}

/* 명령값(-255~255) -> 보정된 PWM 크기(0~255) */
static int calibrate(int v, float trim)
{
    int a = v < 0 ? -v : v;
    if (a == 0)
        return 0;
    float f = a * trim;
    if (cal.min_pwm > 0)
        f = cal.min_pwm + f * (255 - cal.min_pwm) / 255.0f;
    if (f > 255) f = 255;
    return (int)(f + 0.5f);
}

/* lock 잡은 상태에서 호출. 전송하는 동안만 잠시 푼다 */
static int locked_tx(const unsigned char *b, int len)
{
    busy_since = rb_now_ns();
    pthread_mutex_unlock(&lock);
    int rc = i2c_write(b, len);
    pthread_mutex_lock(&lock);
    busy_since = 0;
    st.tx++;
    st.ok = (rc == EOK);
    if (rc != EOK) {
        st.err++;
        if (st.err < 5 || st.err % 100 == 0)
            fprintf(stderr, "[motor_hw] I2C 0x%02x 전송 실패: %s (누적 %u)\n", b[0], strerror(rc), st.err);
    }
    pthread_cond_broadcast(&cond);
    return rc;
}

static void *i2c_main(void *arg)
{
    (void)arg;
    pthread_mutex_lock(&lock);
    for (;;) {
        int refresh = (want_l || want_r) && rb_age_ms(last_tx_ns) > REFRESH_MS;
        if (motor_dirty || refresh) {
            int l = want_l, r = want_r;
            motor_dirty = 0;
            unsigned char b[5];
            int len;
            if (l == 0 && r == 0) {
                b[0] = 0x02; b[1] = 0x00; len = 2;
            } else {
                b[0] = 0x01;
                b[1] = l >= 0 ? 1 : 0; b[2] = (unsigned char)calibrate(l, cal.trim_left);
                b[3] = r >= 0 ? 1 : 0; b[4] = (unsigned char)calibrate(r, cal.trim_right);
                len = 5;
            }
            last_tx_ns = rb_now_ns();
            if (locked_tx(b, len) == EOK) { st.left = l; st.right = r; }
            continue;                       /* 모터가 서보보다 우선 */
        }
        int did = 0;
        for (int id = 1; id <= 2; id++) {
            if (!servo_dirty[id]) continue;
            servo_dirty[id] = 0;
            unsigned char b[3] = { 0x03, (unsigned char)id, (unsigned char)servo_angle[id] };
            locked_tx(b, 3);
            did = 1;
        }
        if (did)
            continue;
        struct timespec ts;
        clock_gettime(CLOCK_MONOTONIC, &ts);
        ts.tv_nsec += 50 * 1000000L;
        if (ts.tv_nsec >= 1000000000L) { ts.tv_sec++; ts.tv_nsec -= 1000000000L; }
        pthread_cond_timedwait(&cond, &lock, &ts);
    }
    return NULL;
}

int motor_hw_init(int dry_run, const motor_cal_t *c)
{
    pthread_condattr_t a;
    pthread_condattr_init(&a);
    pthread_condattr_setclock(&a, CLOCK_MONOTONIC);
    pthread_cond_init(&cond, &a);

    dry = dry_run;
    if (c) cal = *c;
    if (!dry) {
        fd = open(I2C_DEV, O_RDWR);
        if (fd < 0) {
            fprintf(stderr, "[motor_hw] %s 열기 실패: %s\n", I2C_DEV, strerror(errno));
            return -1;
        }
    }
    fprintf(stderr, "[motor_hw] %s, 최소PWM=%d, 보정 L=%.2f R=%.2f\n",
            dry ? "dry-run (I2C 안 씀)" : I2C_DEV, cal.min_pwm, cal.trim_left, cal.trim_right);
    pthread_t t;
    return rb_thread_start(&t, RB_PRIO_CONTROL_I2C, i2c_main, NULL, "i2c");
}

void motor_hw_set(int left, int right)
{
    pthread_mutex_lock(&lock);
    if (left != want_l || right != want_r || !st.ok) {
        want_l = left; want_r = right;
        motor_dirty = 1;
        pthread_cond_broadcast(&cond);
    }
    pthread_mutex_unlock(&lock);
}

void motor_hw_servo(int id, int angle)
{
    if (id < 1 || id > 2) return;
    pthread_mutex_lock(&lock);
    servo_angle[id] = angle < 0 ? 0 : angle > 180 ? 180 : angle;
    servo_dirty[id] = 1;
    pthread_cond_broadcast(&cond);
    pthread_mutex_unlock(&lock);
}

void motor_hw_stop_sync(int timeout_ms)
{
    pthread_mutex_lock(&lock);
    want_l = want_r = 0;
    motor_dirty = 1;
    pthread_cond_broadcast(&cond);
    uint64_t end = rb_now_ns() + (uint64_t)timeout_ms * 1000000ULL;
    while ((motor_dirty || busy_since) && rb_now_ns() < end) {
        struct timespec ts;
        clock_gettime(CLOCK_MONOTONIC, &ts);
        ts.tv_nsec += 10 * 1000000L;
        if (ts.tv_nsec >= 1000000000L) { ts.tv_sec++; ts.tv_nsec -= 1000000000L; }
        pthread_cond_timedwait(&cond, &lock, &ts);
    }
    pthread_mutex_unlock(&lock);
}

void motor_hw_status(motor_hw_status_t *out)
{
    pthread_mutex_lock(&lock);
    *out = st;
    out->stuck = busy_since && rb_age_ms(busy_since) > STUCK_MS;
    pthread_mutex_unlock(&lock);
}
