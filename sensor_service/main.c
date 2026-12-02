/*
 * sensor_service (팀원 C) - 초음파 / 라인센서 / IR 측정값 제공
 *
 *   서버 이름 RB_NAME_SENSOR. RB_MSG_SENSOR_GET 을 받으면 최신 측정값(rb_sensor_data_t)으로 응답.
 *   측정은 별도 스레드가 하고, 응답은 저장된 최신값을 바로 돌려준다 (요청이 측정을 기다리지 않음).
 *   hdr.stamp_ns = 초음파 측정 시각 (라인센서는 그보다 항상 최신)
 *
 * 옵션
 *   -f   가짜 데이터 (하드웨어 안 씀): 초음파가 10초 주기로 100->10->100cm,
 *        라인센서는 10초마다 정지선(0.15초) + 0.6초 뒤 횡단보도 줄무늬(0.1초)
 *   -i   IR 장애물 센서(GPIO 9/10) 사용. 부팅 때 SPI 로 잡힌 핀을 입력으로 바꾼다
 *
 * 스레드
 *   main  (RB_PRIO_SENSOR_MAIN)    : 조회 요청 응답
 *   us    (RB_PRIO_SENSOR_MEASURE) : 초음파 60ms 주기 (HC-SR04 최소 간격) + 3회 중앙값
 *   line  (RB_PRIO_SENSOR_MEASURE) : 라인센서·IR 10ms 주기 (정지선을 빠르게 지나가도 잡히게)
 *
 * line[] 의미: 현재 규격(rb_msg.h)대로 1 = 검은색(반사 없음). 이 트랙은 바닥이 검고 선이 흰/노랑이라
 *             바닥 = 1, 선 위 = 0 이 된다. (규격 v2 에서 의미를 바꿀지 합의 필요)
 */
#include <math.h>
#include "rb_ipc.h"
#include "gpio_hw.h"

#define US_PERIOD_MS     60
#define LINE_PERIOD_MS   10
#define US_FAIL_LIMIT     3      /* 연속 실패 이 횟수부터 -1 보고 */

static pthread_mutex_t  lock = PTHREAD_MUTEX_INITIALIZER;
static rb_sensor_data_t latest;
static int fake, use_ir;

static double median3(double a, double b, double c)
{
    if (a > b) { double t = a; a = b; b = t; }
    if (b > c) { double t = b; b = c; c = t; }
    if (a > b) { double t = a; a = b; b = t; }
    return b;
}

static void *us_main(void *arg)
{
    (void)arg;
    double h[3] = { -1, -1, -1 };
    int hi = 0, fails = 0;
    float last_cm = -1;
    uint32_t seq = 0;
    struct timespec next;
    rb_period_init(&next);
    for (;;) {
        float cm;
        if (fake) {
            double ph = fmod(rb_now_ns() / 1e9, 10.0) / 10.0;
            cm = (float)(10.0 + 90.0 * fabs(1.0 - 2.0 * ph));
        } else {
            double m = gpio_hw_ultrasonic_cm();
            if (m > 0) {
                h[hi++ % 3] = m;
                fails = 0;
                cm = (float)((h[0] > 0 && h[1] > 0 && h[2] > 0) ? median3(h[0], h[1], h[2]) : m);
            } else {
                cm = ++fails >= US_FAIL_LIMIT ? -1.0f : last_cm;   /* 잠깐 실패는 직전 값 유지 */
            }
        }
        last_cm = cm;
        pthread_mutex_lock(&lock);
        rb_hdr_init(&latest.hdr, RB_MSG_SENSOR_GET, seq++);
        latest.ultrasonic_cm = cm;
        if (cm >= 0) latest.flags |= RB_SENSOR_F_US_OK;
        else         latest.flags &= (uint16_t)~RB_SENSOR_F_US_OK;
        pthread_mutex_unlock(&lock);
        rb_period_wait(&next, US_PERIOD_MS);
    }
    return NULL;
}

static void *line_main(void *arg)
{
    (void)arg;
    struct timespec next;
    rb_period_init(&next);
    for (;;) {
        int8_t line[4], ir[2];
        int ok = 1, irok = 1;
        /* 가짜 모드: 10초마다 5.00~5.15초에 정지선, 5.60~5.70초에 횡단보도 줄무늬 (4개 모두 밝음=0) */
        double ph = fake ? fmod(rb_now_ns() / 1e9, 10.0) : 0;
        int fake_bright = (ph >= 5.0 && ph < 5.15) || (ph >= 5.6 && ph < 5.7);
        for (int i = 0; i < 4; i++) {
            int v = fake ? !fake_bright : gpio_hw_line_raw(i);
            line[i] = (int8_t)(v < 0 ? -1 : v);       /* 1 = 검은색(반사 없음) */
            if (v < 0) ok = 0;
        }
        for (int i = 0; i < 2; i++) {
            ir[i] = (int8_t)((fake || !use_ir) ? -1 : gpio_hw_ir(i));
            if (ir[i] < 0) irok = 0;
        }
        pthread_mutex_lock(&lock);
        memcpy(latest.line, line, sizeof(line));
        memcpy(latest.ir, ir, sizeof(ir));
        latest.flags = (uint16_t)((latest.flags & RB_SENSOR_F_US_OK) |
                                  (ok ? RB_SENSOR_F_LINE_OK : 0) | (irok ? RB_SENSOR_F_IR_OK : 0));
        pthread_mutex_unlock(&lock);
        rb_period_wait(&next, LINE_PERIOD_MS);
    }
    return NULL;
}

int main(int argc, char *argv[])
{
    int opt;
    while ((opt = getopt(argc, argv, "fi")) != -1) {
        if (opt == 'f') fake = 1;
        else if (opt == 'i') use_ir = 1;
        else { fprintf(stderr, "사용법: %s [-f 가짜데이터] [-i IR사용]\n", argv[0]); return 1; }
    }
    rb_set_self(RB_PRIO_SENSOR_MAIN, "main");
    if (!fake && gpio_hw_init(use_ir) != 0)
        fprintf(stderr, "[sensor] 일부 GPIO 열기 실패 - 해당 값은 -1 로 보고\n");

    name_attach_t *att = rb_server_attach(RB_NAME_SENSOR);
    if (!att)
        return 1;
    latest.ultrasonic_cm = -1;
    latest.ir[0] = latest.ir[1] = -1;

    pthread_t t;
    rb_thread_start(&t, RB_PRIO_SENSOR_MEASURE, us_main, NULL, "us");
    rb_thread_start(&t, RB_PRIO_SENSOR_MEASURE, line_main, NULL, "line");
    fprintf(stderr, "[sensor] 시작 (%s%s)\n", fake ? "가짜 데이터" : "GPIO", use_ir ? ", IR 사용" : "");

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
