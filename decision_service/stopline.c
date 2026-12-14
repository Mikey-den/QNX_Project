/*
 * stopline.c - stopline 스레드 (RB_PRIO_DECISION_LOOP, 100Hz): 바닥 라인센서 -> 정지선 카운트 -> 도착
 *
 * 정지선 감지 (stopline 스레드, 10ms 마다 sensor_service 조회)
 *   - 바닥 라인센서 중 -B 개 이상이 동시에 밝은 색(흰선) = "정지선 위". 바닥이 검으므로 line[i]==0 이 밝은 색.
 *   - 2회 연속(약 20ms) 밝아야 인정 (잡음 무시)
 *   - 한 번 센 뒤 -G ms 동안은 다시 세지 않음: 정지선 바로 뒤 횡단보도를 같은 사건으로 묶음
 *   - START 구간(출발 후 -I ms)에는 세지 않음: 출발할 때 밟고 있던 정지선·바로 앞 횡단보도
 *   - 출발 후 -T 초가 지나야 도착 인정 (잘못 세서 일찍 멈추는 것 방지)
 */
#include "decision.h"

#define STOPLINE_PERIOD_MS   10
#define STOPLINE_CONFIRM      2     /* 연속 밝음 횟수 */

void *stopline_main(void *arg)
{
    (void)arg;
    rb_client_t sen = RB_CLIENT_INIT(RB_NAME_SENSOR);
    int streak = 0, last_err = 0;
    struct timespec next;
    rb_period_init(&next);

    for (;;) {
        rb_hdr_t q;
        rb_sensor_data_t d;
        rb_hdr_init(&q, RB_MSG_SENSOR_GET, 0);
        int rc = rb_client_send(&sen, &q, sizeof(q), &d, sizeof(d));
        if (rc && !last_err)
            fprintf(stderr, "[decision] sensor 조회 실패: %s - 정지선 감지 안 됨\n", strerror(rc));
        last_err = rc;

        int bright = 0;
        if (!rc && (d.flags & RB_SENSOR_F_LINE_OK))
            for (int i = 0; i < 4; i++)
                if (d.line[i] == 0)               /* 0 = 반사 있음 = 밝은 선 (바닥은 검정) */
                    bright++;
        streak = bright >= opt_bright ? streak + 1 : 0;

        pthread_mutex_lock(&dec_lock);
        on_line = streak >= STOPLINE_CONFIRM;
        if (on_line && streak == STOPLINE_CONFIRM && running && !finished) {
            int32_t t = rb_age_ms(run_start_ns);
            int in_start = t < opt_ignore_ms;
            int in_gap = last_line_ns && rb_age_ms(last_line_ns) < opt_gap_ms;
            if (!in_start && !in_gap) {
                stoplines++;
                last_line_ns = rb_now_ns();
                fprintf(stderr, "[decision] %6.1fs 정지선 %d번째 (목표 %d)\n", t / 1000.0, stoplines, opt_target);
                if (opt_target > 0 && stoplines >= opt_target) {
                    if (t >= opt_min_run_s * 1000) {
                        finished = 1;
                        fprintf(stderr, "[decision] %6.1fs 도착! 정지\n", t / 1000.0);
                    } else {
                        fprintf(stderr, "[decision] 최소 주행 시간 %ds 전이라 도착으로 보지 않음\n", opt_min_run_s);
                    }
                }
            }
        }
        pthread_mutex_unlock(&dec_lock);
        rb_period_wait(&next, STOPLINE_PERIOD_MS);
    }
    return NULL;
}
