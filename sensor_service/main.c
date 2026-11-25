/*
 * sensor_service (팀원 C) - 초음파 / 라인센서 / IR 측정값 제공
 *
 *   서버 이름 RB_NAME_SENSOR. RB_MSG_SENSOR_GET 을 받으면 최신 측정값(rb_sensor_data_t)으로 응답.
 *   측정은 별도 스레드가 주기적으로 하고, 응답은 저장된 최신값을 바로 돌려준다 (요청이 측정을 기다리지 않음).
 *
 * 스레드
 *   main     (RB_PRIO_SENSOR_MAIN)    : 조회 요청 응답
 *   measure  (RB_PRIO_SENSOR_MEASURE) : 20Hz 측정
 *
 * [0단계] 가짜 데이터: 초음파가 10초 주기로 100cm -> 10cm -> 100cm 를 오간다 (장애물 시험용).
 *          1단계에서 dashboard/sensors.c 의 GPIO 측정을 옮겨 오고, -f 옵션일 때만 가짜 데이터.
 */
#include <math.h>
#include "rb_ipc.h"

#define MEASURE_PERIOD_MS   50

static pthread_mutex_t  lock = PTHREAD_MUTEX_INITIALIZER;
static rb_sensor_data_t latest;

static void measure_fake(rb_sensor_data_t *d)
{
    double t = rb_now_ns() / 1e9;
    double ph = fmod(t, 10.0) / 10.0;                 /* 0~1 */
    d->ultrasonic_cm = (float)(10.0 + 90.0 * fabs(1.0 - 2.0 * ph));
    for (int i = 0; i < 4; i++) d->line[i] = 0;
    d->ir[0] = d->ir[1] = -1;
    d->flags = RB_SENSOR_F_US_OK | RB_SENSOR_F_LINE_OK;
}

static void *measure_main(void *arg)
{
    (void)arg;
    uint32_t seq = 0;
    struct timespec next;
    rb_period_init(&next);
    for (;;) {
        rb_sensor_data_t d;
        memset(&d, 0, sizeof(d));
        measure_fake(&d);                     /* TODO(1단계, C): 실제 GPIO 측정 */
        rb_hdr_init(&d.hdr, RB_MSG_SENSOR_GET, seq++);   /* stamp = 측정 완료 시각 */
        pthread_mutex_lock(&lock);
        latest = d;
        pthread_mutex_unlock(&lock);
        rb_period_wait(&next, MEASURE_PERIOD_MS);
    }
    return NULL;
}

int main(void)
{
    rb_set_self(RB_PRIO_SENSOR_MAIN, "main");
    name_attach_t *att = rb_server_attach(RB_NAME_SENSOR);
    if (!att)
        return 1;

    pthread_t t;
    rb_thread_start(&t, RB_PRIO_SENSOR_MEASURE, measure_main, NULL, "measure");
    fprintf(stderr, "[sensor] 시작 (0단계: 가짜 데이터)\n");

    rb_msgbuf_t buf;
    struct _msg_info info;
    int rcvid;
    for (;;) {
        if (rb_server_receive(att, &buf, &info, &rcvid) != RB_RX_MSG)
            continue;
        if (buf.hdr.type == RB_MSG_SENSOR_GET) {
            rb_sensor_data_t d;
            pthread_mutex_lock(&lock);
            d = latest;
            pthread_mutex_unlock(&lock);
            if (d.hdr.stamp_ns == 0)
                MsgError(rcvid, EAGAIN);      /* 아직 첫 측정 전 */
            else
                MsgReply(rcvid, EOK, &d, sizeof(d));
        } else {
            MsgError(rcvid, ENOSYS);
        }
    }
}
