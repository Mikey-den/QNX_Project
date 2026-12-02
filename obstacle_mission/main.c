/*
 * obstacle_mission (팀원 B) - 장애물 검출 + 정지/해제 판단
 *
 * ★ 이 파일은 C 가 만든 "틀"이다. 구조(센서 조회 -> 판단 -> decision 전송)는 그대로 두고
 *   judge() 안쪽을 팀원 B 가 채운다/개선한다.
 *
 * 흐름 (20Hz)
 *   1. sensor_service 에 RB_MSG_SENSOR_GET -> rb_sensor_data_t
 *   2. judge() : 정지/해제 판단
 *   3. RB_MSG_OBSTACLE_REQ 를 decision_service 로 "매 주기" 전송
 *      (decision 은 RB_OBSTACLE_TIMEOUT_MS 동안 이 메시지가 없으면 안전 정지한다)
 *
 * 옵션: -s 정지거리cm(기본 25)  -r 해제거리cm(기본 35)  -v
 *
 * 초음파 값: 400 = 반사 없음(앞이 비어 있음, 정상), -1 = 센서 이상 -> 3회 연속이면 안전 정지
 * ⚠ 트랙에서 확인: 모서리에서 바깥 칸막이/보드를 장애물로 잘못 보고 서는지. 서면 -s 를 줄일 것.
 */
#include "rb_ipc.h"

#define PERIOD_MS          50
#define RELEASE_HOLD_MS   800     /* 해제 거리 이상이 이 시간 동안 유지돼야 재출발 (손·상자를 치우는 중 출발 방지) */
#define FAIL_LIMIT          3     /* 연속 실패 횟수 -> 센서 이상 정지 */

static float opt_stop_cm = 25, opt_release_cm = 35;   /* 반응 지연(약 0.15초)만큼 여유 */
static int   opt_verbose;

/*
 * TODO(B): 판단 로직 개선 (필터, IR 센서 사용, 재출발 조건 등)
 * 지금 예시: 히스테리시스 + 해제 유지 시간 + 센서 실패 시 정지
 */
static int judge(const rb_sensor_data_t *d, int sensor_ok, int16_t *reason)
{
    static int stopped = 1;            /* 처음엔 정지 상태에서 시작 (안전) */
    static uint64_t clear_since = 0;
    static int fails = 0;

    if (!sensor_ok || !(d->flags & RB_SENSOR_F_US_OK) || d->ultrasonic_cm < 0) {
        if (++fails >= FAIL_LIMIT) {
            stopped = 1; clear_since = 0;
            *reason = RB_OBS_SENSOR_FAIL;
            return 1;
        }
        *reason = stopped ? RB_OBS_ULTRASONIC : RB_OBS_CLEAR;
        return stopped;                /* 잠깐 실패는 이전 상태 유지 */
    }
    fails = 0;

    float cm = d->ultrasonic_cm;
    if (cm < opt_stop_cm) {
        stopped = 1;
        clear_since = 0;
    } else if (stopped && cm > opt_release_cm) {
        if (!clear_since)
            clear_since = rb_now_ns();
        if (rb_age_ms(clear_since) >= RELEASE_HOLD_MS)
            stopped = 0;
    } else if (stopped) {
        clear_since = 0;               /* 정지거리~해제거리 사이: 정지 유지 */
    }
    *reason = stopped ? RB_OBS_ULTRASONIC : RB_OBS_CLEAR;
    return stopped;
}

int main(int argc, char *argv[])
{
    int opt;
    while ((opt = getopt(argc, argv, "s:r:v")) != -1) {
        switch (opt) {
        case 's': opt_stop_cm = (float)atof(optarg); break;
        case 'r': opt_release_cm = (float)atof(optarg); break;
        case 'v': opt_verbose = 1; break;
        default:
            fprintf(stderr, "사용법: %s [-s 정지거리cm] [-r 해제거리cm] [-v]\n", argv[0]);
            return 1;
        }
    }
    rb_set_self(RB_PRIO_OBSTACLE, "main");
    fprintf(stderr, "[obstacle] 시작: 정지 < %.0fcm, 해제 > %.0fcm (%dms 유지)\n",
            opt_stop_cm, opt_release_cm, RELEASE_HOLD_MS);

    rb_client_t sen = RB_CLIENT_INIT(RB_NAME_SENSOR);
    rb_client_t dec = RB_CLIENT_INIT(RB_NAME_DECISION);
    uint32_t seq = 0;
    int last_stop = -1, last_err = 0;
    struct timespec next;
    rb_period_init(&next);

    for (;;) {
        rb_hdr_t q;
        rb_sensor_data_t d;
        memset(&d, 0, sizeof(d));
        rb_hdr_init(&q, RB_MSG_SENSOR_GET, seq);
        int rc = rb_client_send(&sen, &q, sizeof(q), &d, sizeof(d));
        int ok = rc == 0 && rb_age_ms(d.hdr.stamp_ns) <= RB_SENSOR_STALE_MS;

        int16_t reason = RB_OBS_CLEAR;
        int stop = judge(&d, ok, &reason);

        rb_obstacle_req_t m;
        memset(&m, 0, sizeof(m));
        rb_hdr_init(&m.hdr, RB_MSG_OBSTACLE_REQ, seq++);
        if (ok) m.hdr.stamp_ns = d.hdr.stamp_ns;    /* 판단에 쓴 측정 시각 */
        m.stop = (int16_t)stop;
        m.reason = reason;
        m.distance_cm = ok ? d.ultrasonic_cm : -1;

        rb_reply_t r;
        rc = rb_client_send(&dec, &m, sizeof(m), &r, sizeof(r));
        if (rc && !last_err)
            fprintf(stderr, "[obstacle] decision 전송 실패: %s\n", strerror(rc));
        last_err = rc;

        if (stop != last_stop || opt_verbose) {
            printf("[obstacle] %s  %.1f cm  (reason %d)\n", stop ? "정지" : "해제",
                   m.distance_cm, reason);
            last_stop = stop;
        }
        rb_period_wait(&next, PERIOD_MS);
    }
}
