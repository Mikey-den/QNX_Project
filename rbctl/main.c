/*
 * rbctl - 시험/운영 도구 (팀 공용)
 *
 *   rbctl start              decision RUN 시작
 *   rbctl stop               decision IDLE (정지)
 *   rbctl status             decision + control 상태 1회 출력
 *   rbctl watch              상태를 0.2초마다 출력 (Ctrl+C 로 끝)
 *   rbctl sensor             센서값 1회
 *   rbctl drive L R [초]     control 에 RAW 명령을 직접 보냄 (decision 을 끄고 쓸 것!)
 *                            -255~255, 기본 1초. 끝나면 정지 명령.
 *   rbctl servo ID 각도      서보 (ID 1 = 상하, 2 = 좌우, 0~180)
 *   rbctl snap 파일.ppm      최신 카메라 프레임을 그림 파일로 저장 (트랙 영상 수집용)
 */
#include "rb_ipc.h"

static const char *st_name(int s)
{
    static const char *n[] = { "IDLE", "RUN", "STOP_OBSTACLE", "STOP_NO_LANE", "STOP_NO_OBSTACLE_DATA",
                               "START", "FINISHED", "AVOID_OUT", "AVOID_PASS", "AVOID_BACK" };
    return s >= 0 && s < 10 ? n[s] : "?";
}

static int run_ctrl(int on)
{
    rb_client_t c = RB_CLIENT_INIT(RB_NAME_DECISION);
    rb_run_ctrl_t m;
    memset(&m, 0, sizeof(m));
    rb_hdr_init(&m.hdr, RB_MSG_RUN_CTRL, 0);
    m.run = on;
    rb_reply_t r;
    int rc = rb_client_send(&c, &m, sizeof(m), &r, sizeof(r));
    if (rc) fprintf(stderr, "decision 연결 실패: %s\n", strerror(rc));
    else    printf("%s\n", on ? "START" : "STOP");
    return rc ? 1 : 0;
}

static void print_status(rb_client_t *dec, rb_client_t *ctl)
{
    rb_hdr_t q;
    rb_decision_status_t ds;
    rb_control_status_t cs;

    rb_hdr_init(&q, RB_MSG_DECISION_STATUS, 0);
    if (rb_client_send(dec, &q, sizeof(q), &ds, sizeof(ds)) == 0) {
        printf("주행    : %6.1fs  정지선 %d/%d%s\n", ds.run_ms / 1000.0,
               ds.stopline_count, ds.stopline_target, ds.on_line ? "  (지금 정지선 위)" : "");
        printf("decision: %-22s cmd sp=%3d st=%+.2f | lane age=%4dms valid=%d (n=%u) | "
               "obs age=%4dms stop=%d %.0fcm (n=%u) | tx=%u err=%u\n",
               st_name(ds.state), ds.cmd_speed, ds.cmd_steer,
               ds.lane_age_ms, ds.lane_valid, ds.lane_count,
               ds.obstacle_age_ms, ds.obstacle_stop, ds.obstacle_cm, ds.obstacle_count,
               ds.drive_tx, ds.drive_err);
    } else {
        printf("decision: (응답 없음)\n");
    }

    rb_hdr_init(&q, RB_MSG_CONTROL_STATUS, 0);
    if (rb_client_send(ctl, &q, sizeof(q), &cs, sizeof(cs)) == 0)
        printf("control : L=%4d R=%4d  hw_ok=%d  timeout=%d (총 %u)  cmd=%u age=%dms  hw_err=%u\n",
               cs.left, cs.right, cs.i2c_ok, cs.timed_out, cs.timeout_count,
               cs.cmd_count, cs.last_cmd_age_ms, cs.i2c_err);
    else
        printf("control : (응답 없음)\n");
}

int main(int argc, char *argv[])
{
    if (argc < 2) {
        fprintf(stderr, "사용법: rbctl start|stop|status|watch|sensor|drive L R [초]|servo ID 각도|snap 파일.ppm\n");
        return 1;
    }
    const char *cmd = argv[1];
    rb_client_t dec = RB_CLIENT_INIT(RB_NAME_DECISION);
    rb_client_t ctl = RB_CLIENT_INIT(RB_NAME_CONTROL);

    if (!strcmp(cmd, "start")) return run_ctrl(1);
    if (!strcmp(cmd, "stop"))  return run_ctrl(0);
    if (!strcmp(cmd, "status")) { print_status(&dec, &ctl); return 0; }
    if (!strcmp(cmd, "watch")) {
        for (;;) { print_status(&dec, &ctl); printf("\n"); usleep(200000); }
    }
    if (!strcmp(cmd, "sensor")) {
        rb_client_t s = RB_CLIENT_INIT(RB_NAME_SENSOR);
        rb_hdr_t q;
        rb_sensor_data_t d;
        rb_hdr_init(&q, RB_MSG_SENSOR_GET, 0);
        int rc = rb_client_send(&s, &q, sizeof(q), &d, sizeof(d));
        if (rc) { fprintf(stderr, "sensor 실패: %s\n", strerror(rc)); return 1; }
        printf("ultrasonic=%.1fcm line=[%d %d %d %d] ir=[%d %d] flags=0x%x age=%dms\n",
               d.ultrasonic_cm, d.line[0], d.line[1], d.line[2], d.line[3],
               d.ir[0], d.ir[1], d.flags, rb_age_ms(d.hdr.stamp_ns));
        return 0;
    }
    if (!strcmp(cmd, "drive") && argc >= 4) {
        double secs = argc >= 5 ? atof(argv[4]) : 1.0;
        rb_drive_cmd_t m;
        memset(&m, 0, sizeof(m));
        m.mode = RB_DRIVE_RAW;
        m.left = (int16_t)atoi(argv[2]);
        m.right = (int16_t)atoi(argv[3]);
        rb_reply_t r;
        uint64_t end = rb_now_ns() + (uint64_t)(secs * 1e9);
        uint32_t seq = 0;
        while (rb_now_ns() < end) {           /* control 만료(300ms)보다 자주 보냄 */
            rb_hdr_init(&m.hdr, RB_MSG_DRIVE_CMD, seq++);
            int rc = rb_client_send(&ctl, &m, sizeof(m), &r, sizeof(r));
            if (rc) { fprintf(stderr, "control 실패: %s\n", strerror(rc)); return 1; }
            usleep(50000);
        }
        m.mode = RB_DRIVE_STOP;
        rb_hdr_init(&m.hdr, RB_MSG_DRIVE_CMD, seq++);
        rb_client_send(&ctl, &m, sizeof(m), &r, sizeof(r));
        printf("drive L=%d R=%d %.1fs 완료\n", m.left, m.right, secs);
        return 0;
    }
    if (!strcmp(cmd, "servo") && argc >= 4) {
        rb_servo_cmd_t m;
        memset(&m, 0, sizeof(m));
        rb_hdr_init(&m.hdr, RB_MSG_SERVO_CMD, 0);
        m.servo_id = (int16_t)atoi(argv[2]);
        m.angle = (int16_t)atoi(argv[3]);
        rb_reply_t r;
        int rc = rb_client_send(&ctl, &m, sizeof(m), &r, sizeof(r));
        if (rc || r.status) { fprintf(stderr, "servo 실패: %s\n", strerror(rc ? rc : r.status)); return 1; }
        printf("servo %d -> %d\n", m.servo_id, m.angle);
        return 0;
    }
    if (!strcmp(cmd, "snap") && argc >= 3) {
        /* 공유 메모리의 최신 카메라 프레임을 PPM 그림 파일로 저장 (camera_service 실행 중이어야 함) */
        const rb_cam_shm_t *shm = rb_cam_shm_open();
        if (!shm) { fprintf(stderr, "카메라 공유메모리 없음 (camera_service 실행 중?)\n"); return 1; }
        static uint8_t img[RB_CAM_MAX_BYTES];
        rb_cam_meta_t m;
        int rc = rb_cam_read(shm, img, sizeof(img), &m);
        if (rc) { fprintf(stderr, "프레임 읽기 실패: %s\n", strerror(rc)); return 1; }
        FILE *f = fopen(argv[2], "wb");
        if (!f) { perror(argv[2]); return 1; }
        fprintf(f, "P6\n%u %u\n255\n", m.width, m.height);
        for (uint32_t y = 0; y < m.height; y++)
            fwrite(img + (size_t)y * m.stride, 1, (size_t)m.width * 3, f);
        fclose(f);
        printf("저장: %s (%ux%u, 프레임 #%u, %dms 전, upright=%u)\n", argv[2], m.width, m.height,
               m.frame_no, rb_age_ms(m.stamp_ns), m.upright);
        return 0;
    }
    fprintf(stderr, "알 수 없는 명령: %s\n", cmd);
    return 1;
}
