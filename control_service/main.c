/*
 * control_service (팀원 C) - 최종 구동 명령 적용
 *
 *   서버 이름 RB_NAME_CONTROL. decision_service 가 20ms 마다 RB_MSG_DRIVE_CMD 를 보낸다.
 *   RB_CONTROL_TIMEOUT_MS 동안 명령이 없으면 (decision 이 죽거나 멈추면) 스스로 정지한다.
 *   시작할 때 카메라 서보를 차선 튜닝 각도(상하 RB_CAMERA_TILT_DEG / 좌우 RB_CAMERA_PAN_DEG)로 맞춘다.
 *
 * 옵션
 *   -n          dry-run: I2C 를 쓰지 않음 (모터·서보 안 움직임)
 *   -m 값       데드존 보정: 0 이 아닌 명령의 최소 PWM (기본 0)
 *   -t L,R      직진 쏠림 보정 배율 (예: -t 1.0,0.95)
 *   -c 상하,좌우 시작 시 카메라 각도 (기본 130,82)
 *   -C          시작 시 카메라 서보를 건드리지 않음
 *
 * 스레드
 *   main      (RB_PRIO_CONTROL_MAIN)     : 명령 수신 -> 목표값 갱신
 *   watchdog  (RB_PRIO_CONTROL_WATCHDOG) : 10ms 주기, 만료 검사 -> 출력값 결정
 *   i2c       (RB_PRIO_CONTROL_I2C)      : 실제 I2C 전송 (motor_hw.c)
 *   signal                               : Ctrl+C / kill -> 정지 전송 후 종료
 */
#include <signal.h>
#include "rb_ipc.h"
#include "motor_hw.h"

#define WATCHDOG_PERIOD_MS  10

static pthread_mutex_t lock = PTHREAD_MUTEX_INITIALIZER;
static int      tgt_left, tgt_right;      /* 마지막 명령으로 계산한 목표 */
static uint64_t last_cmd_ns;
static int      timed_out = 1;
static uint32_t cmd_count, timeout_count;

/* speed + steer -> 좌/우 바퀴. steer>0 이면 오른쪽으로 (왼쪽 바퀴가 빠름) */
static void mix(int speed, float steer, int *l, int *r)
{
    if (steer > 1.0f)  steer = 1.0f;
    if (steer < -1.0f) steer = -1.0f;
    float lf = speed * (1.0f + steer);
    float rf = speed * (1.0f - steer);
    float m = lf > rf ? lf : rf;           /* 한쪽이 255 를 넘으면 비율 유지하며 줄임 */
    if (m > 255.0f) { lf = lf * 255.0f / m; rf = rf * 255.0f / m; }
    *l = (int)lf;
    *r = (int)rf;
}

static int clamp255(int v) { return v > 255 ? 255 : v < -255 ? -255 : v; }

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
        pthread_mutex_unlock(&lock);
        motor_hw_set(l, r);                /* 값이 바뀔 때만 I2C 스레드가 전송 */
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
    motor_hw_stop_sync(300);
    exit(0);
}

int main(int argc, char *argv[])
{
    int dry = 0, set_cam = 1, tilt = RB_CAMERA_TILT_DEG, pan = RB_CAMERA_PAN_DEG, opt;
    motor_cal_t cal = { 0, 1.0f, 1.0f };
    while ((opt = getopt(argc, argv, "nm:t:c:C")) != -1) {
        switch (opt) {
        case 'n': dry = 1; break;
        case 'm': cal.min_pwm = atoi(optarg); break;
        case 't': sscanf(optarg, "%f,%f", &cal.trim_left, &cal.trim_right); break;
        case 'c': sscanf(optarg, "%d,%d", &tilt, &pan); break;
        case 'C': set_cam = 0; break;
        default:
            fprintf(stderr, "사용법: %s [-n] [-m 최소PWM] [-t L,R] [-c 상하,좌우] [-C]\n", argv[0]);
            return 1;
        }
    }

    sigset_t set;
    sigemptyset(&set);
    sigaddset(&set, SIGINT);
    sigaddset(&set, SIGTERM);
    pthread_sigmask(SIG_BLOCK, &set, NULL);   /* 이후 만드는 스레드 모두 차단 상태 상속 */

    rb_set_self(RB_PRIO_CONTROL_MAIN, "main");
    if (motor_hw_init(dry, &cal) != 0)
        return 1;                              /* 시작하자마자 정지 명령 1회 전송됨 */
    if (set_cam) {
        motor_hw_servo(RB_SERVO_TILT_ID, tilt);
        motor_hw_servo(RB_SERVO_PAN_ID, pan);
        fprintf(stderr, "[control] 카메라 각도: 상하 %d° / 좌우 %d°\n", tilt, pan);
    }

    name_attach_t *att = rb_server_attach(RB_NAME_CONTROL);
    if (!att) {
        motor_hw_stop_sync(300);
        return 1;
    }

    pthread_t t;
    rb_thread_start(&t, RB_PRIO_CONTROL_WATCHDOG, watchdog_main, NULL, "watchdog");
    rb_thread_start(&t, RB_PRIO_CONTROL_MAIN, signal_main, &set, "signal");
    fprintf(stderr, "[control] 시작 (/dev/name/local/%s)\n", RB_NAME_CONTROL);

    rb_msgbuf_t buf;
    struct _msg_info info;
    int rcvid;
    for (;;) {
        if (rb_server_receive(att, &buf, &info, &rcvid) != RB_RX_MSG)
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
            int id = buf.servo.servo_id;
            if (id != 1 && id != 2) { rb_reply_status(rcvid, EINVAL); break; }
            motor_hw_servo(id, buf.servo.angle);
            rb_reply_status(rcvid, EOK);
            break;
        }
        case RB_MSG_CONTROL_STATUS: {
            rb_control_status_t s;
            motor_hw_status_t h;
            memset(&s, 0, sizeof(s));
            rb_hdr_init(&s.hdr, RB_MSG_CONTROL_STATUS, 0);
            motor_hw_status(&h);
            pthread_mutex_lock(&lock);
            s.left = (int16_t)h.left; s.right = (int16_t)h.right;
            s.i2c_ok = (int16_t)(h.ok && !h.stuck);
            s.timed_out = (int16_t)timed_out;
            s.cmd_count = cmd_count; s.timeout_count = timeout_count; s.i2c_err = h.err;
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
