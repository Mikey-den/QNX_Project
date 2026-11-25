/*
 * control_service (팀원 C) - 최종 구동 명령 적용
 *
 *   서버 이름 RB_NAME_CONTROL. decision_service 가 20ms 마다 RB_MSG_DRIVE_CMD 를 보낸다.
 *   RB_CONTROL_TIMEOUT_MS 동안 명령이 없으면 (decision 이 죽거나 멈추면) 스스로 정지한다.
 *
 * 스레드
 *   main      (RB_PRIO_CONTROL_MAIN)     : 명령 수신 -> 목표값 갱신
 *   watchdog  (RB_PRIO_CONTROL_WATCHDOG) : 10ms 주기, 만료 검사 + 출력
 *   signal                               : Ctrl+C / kill -> 정지 후 종료
 *
 * [0단계] 모터 출력은 스텁(로그만). 1단계에서 dashboard/motor.c 의 I2C 스레드를 옮겨 온다.
 */
#include <signal.h>
#include "rb_ipc.h"

#define WATCHDOG_PERIOD_MS  10

static pthread_mutex_t lock = PTHREAD_MUTEX_INITIALIZER;
static int      tgt_left, tgt_right;      /* 마지막 명령으로 계산한 목표 */
static int      out_left, out_right;      /* 실제 출력 중인 값 */
static uint64_t last_cmd_ns;
static int      timed_out = 1;
static uint32_t cmd_count, timeout_count, hw_err;
static int      hw_ok = 1;

/* ---------------- 하드웨어 출력 (0단계: 스텁) ---------------- */
static int hw_motor_set(int left, int right)
{
    /* TODO(1단계, C): I2C [0x01, Ldir, Lspd, Rdir, Rspd] / 정지 [0x02, 0x00] */
    printf("[control] motor L=%4d R=%4d\n", left, right);
    return 0;
}

static int hw_servo_set(int id, int angle)
{
    /* TODO(1단계, C): I2C [0x03, id, angle] */
    printf("[control] servo %d = %d\n", id, angle);
    return 0;
}

/* speed + steer -> 좌/우 바퀴. steer>0 이면 오른쪽으로 (왼쪽 바퀴가 빠름) */
static void mix(int speed, float steer, int *l, int *r)
{
    if (steer > 1.0f)  steer = 1.0f;
    if (steer < -1.0f) steer = -1.0f;
    float lf = speed * (1.0f + steer);
    float rf = speed * (1.0f - steer);
    /* 한쪽이 255 를 넘으면 비율 유지하며 줄임 */
    float m = lf > rf ? lf : rf;
    if (m > 255.0f) { lf = lf * 255.0f / m; rf = rf * 255.0f / m; }
    *l = (int)lf;
    *r = (int)rf;
}

static int clamp255(int v) { return v > 255 ? 255 : v < -255 ? -255 : v; }

/* ---------------- watchdog + 출력 ---------------- */
static void *watchdog_main(void *arg)
{
    (void)arg;
    struct timespec next;
    rb_period_init(&next);
    for (;;) {
        pthread_mutex_lock(&lock);
        int l = tgt_left, r = tgt_right;
        int32_t age = rb_age_ms(last_cmd_ns);
        if (age < 0 || age > RB_CONTROL_TIMEOUT_MS) {
            if (!timed_out && age >= 0) {
                timeout_count++;
                fprintf(stderr, "[control] %dms 동안 명령 없음 -> 정지\n", age);
            }
            timed_out = 1;
            l = r = 0;
        } else {
            timed_out = 0;
        }
        int changed = (l != out_left || r != out_right);
        pthread_mutex_unlock(&lock);

        if (changed) {
            int rc = hw_motor_set(l, r);
            pthread_mutex_lock(&lock);
            hw_ok = (rc == 0);
            if (rc == 0) { out_left = l; out_right = r; }
            else hw_err++;
            pthread_mutex_unlock(&lock);
        }
        rb_period_wait(&next, WATCHDOG_PERIOD_MS);
    }
    return NULL;
}

static void *signal_main(void *arg)
{
    sigset_t *set = arg;
    int sig;
    sigwait(set, &sig);
    fprintf(stderr, "[control] 시그널 %d -> 정지 후 종료\n", sig);
    hw_motor_set(0, 0);
    exit(0);
}

int main(int argc, char *argv[])
{
    (void)argc; (void)argv;
    sigset_t set;
    sigemptyset(&set);
    sigaddset(&set, SIGINT);
    sigaddset(&set, SIGTERM);
    pthread_sigmask(SIG_BLOCK, &set, NULL);   /* 이후 만드는 스레드 모두 차단 상태 상속 */

    rb_set_self(RB_PRIO_CONTROL_MAIN, "main");
    hw_motor_set(0, 0);

    name_attach_t *att = rb_server_attach(RB_NAME_CONTROL);
    if (!att)
        return 1;

    pthread_t t;
    rb_thread_start(&t, RB_PRIO_CONTROL_WATCHDOG, watchdog_main, NULL, "watchdog");
    rb_thread_start(&t, RB_PRIO_CONTROL_MAIN, signal_main, &set, "signal");
    fprintf(stderr, "[control] 시작 (/dev/name/local/%s)\n", RB_NAME_CONTROL);

    rb_msgbuf_t buf;
    struct _msg_info info;
    int rcvid;
    for (;;) {
        int k = rb_server_receive(att, &buf, &info, &rcvid);
        if (k != RB_RX_MSG)
            continue;

        switch (buf.hdr.type) {
        case RB_MSG_DRIVE_CMD: {
            if (!rb_check_len(rcvid, &info, sizeof(rb_drive_cmd_t))) break;
            const rb_drive_cmd_t *c = &buf.drive;
            int l = 0, r = 0;
            if (c->mode == RB_DRIVE_RUN)
                mix(c->speed < 0 ? 0 : c->speed > 255 ? 255 : c->speed, c->steer, &l, &r);
            else if (c->mode == RB_DRIVE_RAW) {
                l = clamp255(c->left); r = clamp255(c->right);
            }
            pthread_mutex_lock(&lock);
            tgt_left = l; tgt_right = r;
            last_cmd_ns = rb_now_ns();
            cmd_count++;
            pthread_mutex_unlock(&lock);
            rb_reply_status(rcvid, EOK);
            break;
        }
        case RB_MSG_SERVO_CMD: {
            if (!rb_check_len(rcvid, &info, sizeof(rb_servo_cmd_t))) break;
            int a = buf.servo.angle < 0 ? 0 : buf.servo.angle > 180 ? 180 : buf.servo.angle;
            int rc = (buf.servo.servo_id == 1 || buf.servo.servo_id == 2)
                         ? hw_servo_set(buf.servo.servo_id, a) : EINVAL;
            rb_reply_status(rcvid, rc);
            break;
        }
        case RB_MSG_CONTROL_STATUS: {
            rb_control_status_t s;
            memset(&s, 0, sizeof(s));
            rb_hdr_init(&s.hdr, RB_MSG_CONTROL_STATUS, 0);
            pthread_mutex_lock(&lock);
            s.left = (int16_t)out_left; s.right = (int16_t)out_right;
            s.i2c_ok = (int16_t)hw_ok; s.timed_out = (int16_t)timed_out;
            s.cmd_count = cmd_count; s.timeout_count = timeout_count; s.i2c_err = hw_err;
            s.last_cmd_age_ms = rb_age_ms(last_cmd_ns);
            pthread_mutex_unlock(&lock);
            MsgReply(rcvid, EOK, &s, sizeof(s));
            break;
        }
        default:
            MsgError(rcvid, ENOSYS);
        }
    }
}
