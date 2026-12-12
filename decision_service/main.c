/*
 * decision_service (팀원 C) - 최종 판단 + 주행 단계
 *
 *   서버 이름 RB_NAME_DECISION. 미션들(lane_mission, obstacle_mission)의 요청을 받아 두고,
 *   50Hz 루프에서 최종 명령을 만들어 control_service 로 보낸다.
 *
 * 스레드 (우선순위는 common/include/rb_config.h, 모두 SCHED_RR)
 *   main      (RB_PRIO_DECISION_MAIN 25) : 요청 수신 서버 (이 파일)        - 받은 요청을 저장만 하고 바로 응답
 *   loop      (RB_PRIO_DECISION_LOOP 30) : 50Hz 판단 + control 전송 (decide.c, 회피 단계는 avoid.c)
 *   stopline  (RB_PRIO_DECISION_LOOP 30) : 100Hz 라인센서 조회 -> 정지선 카운트 (stopline.c)
 *   스레드끼리는 decision.h 의 상태를 dec_lock 으로 보호해 주고받음.
 *   판단(loop)이 수신(main)보다 높아서, 요청이 몰려도 50Hz 명령 주기가 밀리지 않음.
 *
 * 옵션
 *   -a        시작하자마자 주행 (기본: rbctl start 를 받아야 주행)
 *   -O        장애물 미션 없이 시험 (규칙 2·3 끔) - 통합 시험 단계에서만!
 *   -L N      도착으로 볼 정지선 수 (기본 2, 0 = 도착 판단 안 함 = 계속 주행)
 *   -I ms     출발 무시 시간 (기본 3000)
 *   -G ms     정지선 한 번 센 뒤 다시 세지 않는 시간 (기본 2500)
 *   -T s      최소 주행 시간: 이보다 일찍 N개째를 만나도 도착으로 보지 않음 (기본 20)
 *   -B k      정지선으로 볼 밝은 센서 개수 (기본 4 = 4개 모두)
 *   -A speed  마지막 구간(N-1개째 이후) 최고 속도 제한, 도착 때 덜 밀리게 (기본 0 = 제한 없음)
 *   -V cm     회피 시작 거리 (기본 0 = 회피 끔, run_track 기본 30). 0 이면 avoid.conf 가 있어도 회피 안 함
 *   -W speed  회피 동작 속도 (기본 70)
 *   -Y deg    꺾는 각도 기본값 (기본 55)
 *   -Z ms     꺾는 시간 기본값 (기본 1000)
 *   -X ms     직진 시간 기본값 (기본 0)
 *   -P 파일   단계별 설정 파일 (run_track: ~/rb/avoid.conf)
 */
#include "decision.h"

pthread_mutex_t dec_lock = PTHREAD_MUTEX_INITIALIZER;

/* 설정 */
int   no_obstacle;
int   opt_target = 2, opt_ignore_ms = 3000, opt_gap_ms = 2500, opt_min_run_s = 20;
int   opt_bright = 4, opt_final_speed;
int   opt_avoid_cm, opt_avoid_speed = 70, opt_turn_ms = 1000, opt_straight_ms = 0;
const char *opt_conf;
float opt_avoid_deg = 55.0f;

/* 상태 (dec_lock) */
int               running;       /* rbctl start ~ stop/FINISHED */
int               finished;
uint64_t          run_start_ns;
int               stoplines, on_line;
uint64_t          last_line_ns;
rb_lane_req_t     lane;
rb_obstacle_req_t obs;
uint32_t          lane_count, obs_count, drive_tx, drive_err;
int               state = RB_STATE_IDLE;
int16_t           cmd_speed;
float             cmd_steer;

int main(int argc, char *argv[])
{
    int opt, autostart = 0;
    while ((opt = getopt(argc, argv, "aOL:I:G:T:B:A:V:W:Y:Z:X:P:")) != -1) {
        switch (opt) {
        case 'a': autostart = 1; break;
        case 'O': no_obstacle = 1; break;
        case 'L': opt_target = atoi(optarg); break;
        case 'I': opt_ignore_ms = atoi(optarg); break;
        case 'G': opt_gap_ms = atoi(optarg); break;
        case 'T': opt_min_run_s = atoi(optarg); break;
        case 'B': opt_bright = atoi(optarg); break;
        case 'A': opt_final_speed = atoi(optarg); break;
        case 'V': opt_avoid_cm = atoi(optarg); break;
        case 'W': opt_avoid_speed = atoi(optarg); break;
        case 'Y': opt_avoid_deg = (float)atof(optarg); break;
        case 'Z': opt_turn_ms = atoi(optarg); break;
        case 'X': opt_straight_ms = atoi(optarg); break;
        case 'P': opt_conf = optarg; break;
        default:
            fprintf(stderr, "사용법: %s [-a] [-O] [-L 정지선수] [-I 출발무시ms] [-G 재감지금지ms] "
                            "[-T 최소주행초] [-B 밝은센서수] [-A 마지막구간속도]\n"
                            "       [-V 회피거리cm] [-W 회피속도] [-Y 꺾는각도] [-Z 꺾는ms] [-X 직진ms] [-P avoid.conf]\n", argv[0]);
            return 1;
        }
    }
    if (no_obstacle)
        fprintf(stderr, "[decision] 경고: -O 장애물 판단을 끈 시험 모드\n");
    fprintf(stderr, "[decision] 도착: 정지선 %d개째 (출발 %dms 무시, 재감지 금지 %dms, 최소 %ds, 밝은 센서 %d개 이상)\n",
            opt_target, opt_ignore_ms, opt_gap_ms, opt_min_run_s, opt_bright);
    if (opt_avoid_cm && no_obstacle)
        fprintf(stderr, "[decision] -O 라서 장애물 회피도 꺼짐\n");
    else if (opt_avoid_cm)
        avoid_conf_check(1);      /* 설정 한 줄 출력. 이후 파일이 바뀌면 1초 안에 다시 읽음 */
    else
        fprintf(stderr, "[decision] 장애물 회피 꺼짐 (-V 없음): 장애물 앞에서 정지만\n");

    rb_set_self(RB_PRIO_DECISION_MAIN, "main");
    name_attach_t *att = rb_server_attach(RB_NAME_DECISION);
    if (!att)
        return 1;
    if (autostart)
        start_run(1);

    pthread_t t;
    rb_thread_start(&t, RB_PRIO_DECISION_LOOP, loop_main, NULL, "loop");
    rb_thread_start(&t, RB_PRIO_DECISION_LOOP, stopline_main, NULL, "stopline");
    fprintf(stderr, "[decision] 시작 (%s)\n", autostart ? "자동 주행" : "IDLE, 'rbctl start' 로 시작");

    rb_msgbuf_t buf;
    struct _msg_info info;
    int rcvid;
    for (;;) {
        if (rb_server_receive(att, &buf, &info, &rcvid) != RB_RX_MSG)
            continue;

        switch (buf.hdr.type) {
        case RB_MSG_LANE_REQ:
            if (!rb_check_len(rcvid, &info, sizeof(rb_lane_req_t))) break;
            pthread_mutex_lock(&dec_lock);
            lane = buf.lane;
            lane_count++;
            pthread_mutex_unlock(&dec_lock);
            rb_reply_status(rcvid, EOK);
            break;

        case RB_MSG_OBSTACLE_REQ:
            if (!rb_check_len(rcvid, &info, sizeof(rb_obstacle_req_t))) break;
            pthread_mutex_lock(&dec_lock);
            if (obs.stop != buf.obstacle.stop || obs.hdr.stamp_ns == 0)
                fprintf(stderr, "[decision] 장애물 %s (%.1f cm)\n",
                        buf.obstacle.stop ? "정지 요청" : "해제", buf.obstacle.distance_cm);
            obs = buf.obstacle;
            obs_count++;
            avoid_on_obstacle(obs.distance_cm);
            pthread_mutex_unlock(&dec_lock);
            rb_reply_status(rcvid, EOK);
            break;

        case RB_MSG_RUN_CTRL:
            if (!rb_check_len(rcvid, &info, sizeof(rb_run_ctrl_t))) break;
            pthread_mutex_lock(&dec_lock);
            start_run(buf.run.run ? 1 : 0);
            pthread_mutex_unlock(&dec_lock);
            fprintf(stderr, "[decision] %s\n", buf.run.run ? "START (새 주행)" : "STOP (IDLE)");
            rb_reply_status(rcvid, EOK);
            break;

        case RB_MSG_DECISION_STATUS: {
            rb_decision_status_t s;
            memset(&s, 0, sizeof(s));
            rb_hdr_init(&s.hdr, RB_MSG_DECISION_STATUS, 0);
            pthread_mutex_lock(&dec_lock);
            s.state = state;
            s.lane_age_ms = rb_age_ms(lane.hdr.stamp_ns);
            s.obstacle_age_ms = rb_age_ms(obs.hdr.stamp_ns);
            s.lane_valid = lane.valid; s.obstacle_stop = obs.stop;
            s.cmd_speed = cmd_speed; s.cmd_steer = cmd_steer;
            s.obstacle_cm = obs.distance_cm;
            s.lane_count = lane_count; s.obstacle_count = obs_count;
            s.drive_tx = drive_tx; s.drive_err = drive_err;
            s.run_ms = (running || finished) ? rb_age_ms(run_start_ns) : 0;
            s.stopline_count = (int16_t)stoplines;
            s.stopline_target = (int16_t)opt_target;
            s.on_line = (int16_t)on_line;
            pthread_mutex_unlock(&dec_lock);
            MsgReply(rcvid, EOK, &s, sizeof(s));
            break;
        }
        default:
            MsgError(rcvid, ENOSYS);
        }
    }
}
