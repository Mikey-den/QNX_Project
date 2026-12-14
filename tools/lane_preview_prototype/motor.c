/*
 * motor.c - 확장보드 MCU(0x16) I2C 제어: 모터 + 카메라 서보
 *
 * 구조
 *   웹/워치독 스레드는 motor_set()/servo_set()으로 "우편함(mailbox)"에 값만 넣고 바로 리턴.
 *   실제 devctl(DCMD_I2C_SEND)은 전용 I2C 스레드만 호출한다.
 *   -> I2C 장치가 응답 안 해서 드라이버가 멈춰도(REPLY 블록) 웹서버는 계속 동작하고,
 *      상태 JSON에 i2c_stuck=true 로 표시된다.
 *
 * 추가 안전장치: QNX TimerTimeout()으로 devctl(MsgSend)에 커널 타임아웃(100ms)을 건다.
 *   드라이버가 unblock 을 처리하면 ETIMEDOUT 으로 돌아오고, 처리 못 하면 이 스레드만 멈춘다.
 *
 * 프로토콜 (Yahboom Raspbot, smbus write_i2c_block_data(addr, reg, data) 와 같은 바이트열)
 *   모터 : [0x01, L방향(1전진/0후진), L속도 0~255, R방향, R속도]
 *   정지 : [0x02, 0x00]
 *   서보 : [0x03, 서보ID(1|2), 각도 0~180]     <- 미검증
 */
#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#include <devctl.h>
#include <hw/i2c.h>
#include <sys/neutrino.h>

#include "robot.h"

/* ---- 설정 ---------------------------------------------------------------- */
#define I2C_DEV            "/dev/i2c1"
#define MCU_ADDR           0x16
#define REG_MOTOR          0x01
#define REG_STOP           0x02
#define REG_SERVO          0x03
#define SERVO_PAN_ID       1      /* 미검증: 팬/틸트가 반대면 바꿀 것 */
#define SERVO_TILT_ID      2
#define I2C_TIMEOUT_NS     100000000ULL   /* devctl 커널 타임아웃 100ms */
#define STUCK_MS           200            /* 이 시간 넘게 전송 중이면 stuck 표시 */
#define MOTOR_REFRESH_MS   300            /* 같은 값이라도 이 주기로 재전송 */

/* ---- 우편함 --------------------------------------------------------------- */
static pthread_mutex_t mb_lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t  mb_cond;   /* 새 명령 도착 (CLOCK_MONOTONIC) */
static pthread_cond_t  tx_cond;   /* 전송 1회 끝날 때마다 */

static int           mb_quit;
static int           mb_motor_dirty;
static motor_state_t mb_motor;
static int           mb_servo_dirty[3];
static int           mb_servo_angle[3];

static motor_status_t st;           /* mb_lock 으로 보호 */
static double         busy_since;   /* 0 = 전송 중 아님 */
static double         last_motor_tx;

static int       i2c_fd = -1;
static int       dry;               /* 1 = I2C 안 씀 (화면 테스트용) */
static pthread_t i2c_thread;

/* ---- I2C 전송 (I2C 스레드에서만 호출) ------------------------------------ */
static int i2c_write(const unsigned char *data, int len)
{
    struct {
        i2c_send_t    hdr;
        unsigned char buf[8];
    } msg;

    if (dry)
        return 0;
    if (i2c_fd < 0)
        return ENODEV;

    memset(&msg, 0, sizeof(msg));
    msg.hdr.slave.addr = MCU_ADDR;
    msg.hdr.slave.fmt  = I2C_ADDRFMT_7BIT;
    msg.hdr.len        = len;
    msg.hdr.stop       = 1;
    memcpy(msg.buf, data, len);

    /* 다음 커널 호출(devctl 내부 MsgSend)에 타임아웃 */
    uint64_t to = I2C_TIMEOUT_NS;
    TimerTimeout(CLOCK_MONOTONIC, _NTO_TIMEOUT_SEND | _NTO_TIMEOUT_REPLY,
                 NULL, &to, NULL);
    return devctl(i2c_fd, DCMD_I2C_SEND, &msg, sizeof(i2c_send_t) + len, NULL);
}

/* mb_lock 잡은 상태로 호출. 전송하는 동안만 잠시 풀어 준다. */
static int locked_tx(const unsigned char *data, int len)
{
    busy_since = now_ms();
    pthread_mutex_unlock(&mb_lock);
    int rc = i2c_write(data, len);
    pthread_mutex_lock(&mb_lock);
    busy_since = 0;

    st.tx_count++;
    if (rc == EOK) {
        st.i2c_ok = 1;
    } else {
        st.i2c_ok = 0;
        st.err_count++;
        snprintf(st.last_err, sizeof(st.last_err), "%s (0x%02x)",
                 strerror(rc), data[0]);
    }
    pthread_cond_broadcast(&tx_cond);
    return rc;
}

static void *i2c_main(void *arg)
{
    (void)arg;
    pthread_mutex_lock(&mb_lock);
    while (!mb_quit) {
        int work = mb_motor_dirty || mb_servo_dirty[1] || mb_servo_dirty[2];
        int refresh = (st.applied.l_spd || st.applied.r_spd) &&
                      now_ms() - last_motor_tx > MOTOR_REFRESH_MS;

        if (!work && !refresh) {
            struct timespec ts;
            ts_after_ms(&ts, 50);
            pthread_cond_timedwait(&mb_cond, &mb_lock, &ts);
            continue;
        }

        if (mb_motor_dirty || refresh) {
            motor_state_t m = mb_motor;
            mb_motor_dirty = 0;
            unsigned char b[5];
            int len;
            if (m.l_spd == 0 && m.r_spd == 0) {
                b[0] = REG_STOP; b[1] = 0x00; len = 2;
            } else {
                b[0] = REG_MOTOR;
                b[1] = (unsigned char)m.l_dir; b[2] = (unsigned char)m.l_spd;
                b[3] = (unsigned char)m.r_dir; b[4] = (unsigned char)m.r_spd;
                len = 5;
            }
            last_motor_tx = now_ms();
            if (locked_tx(b, len) == EOK)
                st.applied = m;
            continue;   /* 모터 우선: 새 모터 명령이 왔으면 서보보다 먼저 */
        }

        for (int id = 1; id <= 2; id++) {
            if (!mb_servo_dirty[id])
                continue;
            mb_servo_dirty[id] = 0;
            int ang = mb_servo_angle[id];
            unsigned char b[3] = { REG_SERVO, (unsigned char)id, (unsigned char)ang };
            if (locked_tx(b, 3) == EOK) {
                if (id == SERVO_PAN_ID) st.pan = ang;
                else                    st.tilt = ang;
            }
        }
    }
    pthread_mutex_unlock(&mb_lock);
    return NULL;
}

/* ---- 공개 API --------------------------------------------------------------- */
int motor_init(int dry_run)
{
    dry = dry_run;
    cond_init_mono(&mb_cond);
    cond_init_mono(&tx_cond);
    memset(&st, 0, sizeof(st));
    st.pan = st.tilt = -1;   /* 아직 한 번도 안 보냄 */
    st.applied.l_dir = st.applied.r_dir = 1;
    st.cmd = st.applied;
    mb_motor = st.applied;

    if (dry) {
        st.i2c_open = 0;
        snprintf(st.last_err, sizeof(st.last_err), "dry-run (I2C 사용 안 함)");
    } else {
        i2c_fd = open(I2C_DEV, O_RDWR);
        if (i2c_fd < 0) {
            snprintf(st.last_err, sizeof(st.last_err), "open %s: %s", I2C_DEV,
                     strerror(errno));
            fprintf(stderr, "[motor] %s\n", st.last_err);
        } else {
            st.i2c_open = 1;
        }
    }

    /* 시작하자마자 정지 명령 한 번 (이전 실행에서 돌던 모터 정지) */
    mb_motor_dirty = 1;

    return start_thread(&i2c_thread, PRIO_I2C, i2c_main, NULL, "i2c");
}

void motor_set(int left, int right)
{
    if (left  >  255) left  =  255;
    if (left  < -255) left  = -255;
    if (right >  255) right =  255;
    if (right < -255) right = -255;

    motor_state_t m;
    m.l_dir = left  >= 0 ? 1 : 0;  m.l_spd = abs(left);
    m.r_dir = right >= 0 ? 1 : 0;  m.r_spd = abs(right);

    pthread_mutex_lock(&mb_lock);
    if (memcmp(&m, &mb_motor, sizeof(m)) != 0 || !st.i2c_ok) {
        mb_motor = m;
        mb_motor_dirty = 1;
        pthread_cond_signal(&mb_cond);
    }
    st.cmd = m;
    pthread_mutex_unlock(&mb_lock);
}

void motor_stop(void)
{
    pthread_mutex_lock(&mb_lock);
    mb_motor.l_spd = mb_motor.r_spd = 0;
    mb_motor_dirty = 1;           /* 정지는 항상 다시 보낸다 */
    st.cmd = mb_motor;
    pthread_cond_signal(&mb_cond);
    pthread_mutex_unlock(&mb_lock);
}

void servo_set(int id, int angle)
{
    if (id != 1 && id != 2)
        return;
    if (angle < 0)   angle = 0;
    if (angle > 180) angle = 180;
    pthread_mutex_lock(&mb_lock);
    mb_servo_angle[id] = angle;
    mb_servo_dirty[id] = 1;
    pthread_cond_signal(&mb_cond);
    pthread_mutex_unlock(&mb_lock);
}

void motor_get_status(motor_status_t *out)
{
    pthread_mutex_lock(&mb_lock);
    *out = st;
    out->i2c_stuck = busy_since > 0 && now_ms() - busy_since > STUCK_MS;
    pthread_mutex_unlock(&mb_lock);
}

void motor_shutdown(void)
{
    /* 정지 명령을 넣고 I2C 스레드가 보낼 때까지 최대 300ms 기다림 */
    motor_stop();
    pthread_mutex_lock(&mb_lock);
    double until = now_ms() + 300;
    while ((mb_motor_dirty || busy_since > 0) && now_ms() < until) {
        struct timespec ts;
        ts_after_ms(&ts, 20);
        pthread_cond_timedwait(&tx_cond, &mb_lock, &ts);
    }
    mb_quit = 1;
    pthread_cond_signal(&mb_cond);
    pthread_mutex_unlock(&mb_lock);
}
