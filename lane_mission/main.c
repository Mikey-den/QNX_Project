/*
 * lane_mission (팀원 A, 통합 C) - 차선 인식 + 조향 제어
 *
 * 차로 모드 (노란선은 두 차로 사이 중앙선)
 *   OUTER 바깥 차로 (기본, 대회 코스): 노란선 = 왼쪽 경계, 흰선 = 오른쪽 경계
 *   INNER 안쪽 차로 (장애물 회피용)  : 흰선 = 왼쪽 경계, 노란선 = 오른쪽 경계
 *   바뀌는 것: 검출기의 첫 탐색 위치(노랑 25%/75%), 한쪽 선 추정 방향(노란선 ± 폭/2), 차로폭 모델(차로별)
 *   전환 방법: -T outer|inner (시작 시), decision 응답의 차로 명령 (주행 중, 회피용),
 *              -T auto (시험용: 차 가까이의 노란선이 화면 왼쪽 40% 안이면 바깥, 오른쪽 40% 안이면 안쪽, 8프레임 연속일 때)
 *
 * 스레드 (우선순위는 common/include/rb_config.h, SCHED_RR)
 *   main (RB_PRIO_LANE 20)     : 프레임 펄스를 기다렸다가 아래 흐름 1~6 을 한 번에 (이 파일)
 *   rec  (RB_PRIO_LANE_REC 10) : 주행 영상 JPEG 저장 (lane_rec.c). 가장 낮게 두어 조향 계산을 밀어내지 않음
 *
 * 파일 (역할별)
 *   main.c          명령줄, 카메라 구독(펄스 + 공유메모리), 프레임 루프, decision 으로 전송
 *   lane_preview.c  팀원 A 의 검출기: HSV 노랑/흰색 -> 24개 띠 sliding window
 *   lane_path.c     차로 모드·차로폭 모델, 목표 경로 고르기(build_path), 직선 맞추기(fit_path)  = 흐름 3
 *   lane_ctrl.c     조향·속도 (코너 진입 지연, 출구 감쇠, 최대 조향, 변화 한계, HOLD, 코너 감속) = 흐름 4~5
 *   lane_log.c      프레임마다 CSV 한 줄 (-l)
 *   lane_rec.c      주행 영상 저장 스레드 (-r)
 *
 * 흐름 (카메라 프레임마다)
 *   1. camera_service 구독 -> RB_PULSE_FRAME 펄스 -> rb_cam_read() 로 640x360 바로 선 영상 복사
 *   2. lane_preview (팀원 A 의 검출기): HSV 노랑/흰색 -> 24개 띠 sliding window -> 양쪽 경계 + 중앙 경로
 *   3. 목표 경로 결정 (mode)
 *        PAIR   : A 검출기가 양쪽 선으로 경로를 냄
 *        EST    : A 검출기가 한쪽 선으로 추정 (최근 0.5초 안에 양쪽을 봤을 때)
 *        YELLOW : (통합 추가) A 검출기가 포기했지만 노란선이 보임 -> 노란선 + 차로폭/2
 *        WHITE  : (통합 추가) 흰선만 보임 -> 흰선 - 차로폭/2
 *        HOLD   : 이번 프레임은 경로 없음 -> HOLD_MS 동안 직전 조향을 감속해서 유지 (횡단보도 등)
 *        NONE   : 경로 없음 -> valid=0 -> decision 이 정지
 *      차로폭은 양쪽 선이 함께 보일 때마다 "높이에 따른 직선"(원근)으로 학습한다.
 *      곡선에서 한쪽 선만 오래 보여도 계속 주행하기 위해서다.
 *      안전장치: 화면 아래가 밝으면(검은 바닥이 아니면) 트랙 아님 -> NONE,
 *                한쪽 선 모드는 끊김 없이 이어서 따라가는 중이거나, 마지막 양쪽 선 확인 후 -S ms 안에서만.
 *                한 프레임 사이 경로가 화면 폭 30% 넘게 튀면 버림.
 *   4. 조향: 경로 점들(앞쪽 구간 우선, 모자라면 화면 아래쪽부터)에 직선을 맞춰
 *        e    = 차 가까운 쪽(-e 높이, 기본 화면 80%)에서 경로가 화면 중앙에서 벗어난 정도 (-1 왼쪽 ~ +1 오른쪽)
 *               -> 차를 차로 중앙에 두는 항. (12-07 이전: 앞쪽 점들 평균 높이 = 더 먼 곳이라 코너를 일찍 돌았음)
 *        head = 먼 쪽(-a 높이, 기본 50%) - 가까운 쪽(LOOK_NEAR) 차이 (경로가 어느 쪽으로 기울었는지 = 코너 예측)
 *        I    = 직선 구간(|조향| 작고 양쪽 선이 보일 때)에서만 e 를 누적 -> 한쪽으로 계속 치우쳐 달리면 중앙으로 복귀
 *        steer = Kp*e + Kh*head + Ki*I + Kd*de/dt   (-1 ~ +1, + 가 오른쪽)
 *   5. 속도: base * (1 - Ks*|steer|), 한쪽 선 모드/HOLD 에서 추가 감속
 *   6. RB_MSG_LANE_REQ 를 decision_service 로 전송
 *
 * 옵션
 *   -s 속도   기본 속도 0~255 (기본 0 = 바퀴 안 돌림, 안전)
 *   -p Kp  -k Kh  -d Kd  -g Ks   제어 계수 (기본 1.0 / 0.3 / 0.05 / 0.5)
 *   -i Ki     중앙 복귀 적분 계수 (기본 0.3, 0 = 끔)
 *   -e 비율   중앙 오차 e 를 재는 높이 (화면 위 0 ~ 아래 1, 기본 0.80). 작을수록 멀리 봄 = 코너를 일찍 돎
 *   -a 비율   코너 예측(head)의 먼 쪽 높이 (기본 0.50). 작을수록 멀리 봄
 *   -z 값     코너 예측(head)이 이 값 이하면 무시 (기본 0.25). 클수록 코너를 늦게 꺾기 시작
 *   -c ms     코너 진입 지연: |head| 가 0.5 에 닿은 뒤 이만큼 코너 예측을 안 씀 (기본 150, 0 = 끔)
 *   -x 값     최대 조향 SMAX (기본 0.55). 경로가 많이 벗어나면(|e| 0.2 -> 0.5) 1.0 까지 자동으로 풂
 *   ※ 실제 트랙 값은 tools/track/run_track.sh 기본값이 넘겨준다 (여기 기본값과 다를 수 있음)
 *   -o 값     카메라가 정면에서 비뚤어진 만큼 e 보정 (-1~1, 기본 0)
 *   -S ms     경로를 놓쳤다가 한쪽 선으로 다시 잡을 때, 마지막 양쪽 선 확인 후 허용 시간 (기본 4000)
 *   -F 밝기   화면 아래쪽 평균 밝기가 이보다 밝으면 트랙 아님 (기본 150, 0~255)
 *   -T 모드   outer(기본) | inner | auto
 *   -l 파일   프레임마다 CSV 기록 (튜닝·재생 분석용)
 *   -r 폴더   주행 영상 저장 (프레임번호.jpg, CSV 의 frame 과 같은 번호)   -R 장수  초당 저장 장수 (기본 10)
 *   -v        프레임마다 화면 출력
 */
#include <math.h>
#include <signal.h>
#include "rb_ipc.h"
#include "lane_preview.h"
#include "lane_path.h"
#include "lane_ctrl.h"
#include "lane_log.h"
#include "lane_rec.h"

int   opt_verbose;
static int   opt_floor_max = 150;
static const char *opt_log, *opt_rec;
static int   opt_rec_fps = 10;
static volatile sig_atomic_t quit;
static void on_signal(int s) { quit = s; }

int main(int argc, char *argv[])
{
    int opt, opt_auto = 0;
    while ((opt = getopt(argc, argv, "s:p:k:d:g:o:S:F:l:vT:i:e:a:r:R:z:c:x:C:")) != -1) {
        switch (opt) {
        case 'T':
            if (!strcmp(optarg, "inner")) lane = LANE_INNER;
            else if (!strcmp(optarg, "auto")) opt_auto = 1;
            else if (strcmp(optarg, "outer")) { fprintf(stderr, "-T outer|inner|auto\n"); return 1; }
            break;
        case 's': opt_speed = atoi(optarg); break;
        case 'p': opt_kp = (float)atof(optarg); break;
        case 'k': opt_kh = (float)atof(optarg); break;
        case 'd': opt_kd = (float)atof(optarg); break;
        case 'g': opt_ks = (float)atof(optarg); break;
        case 'o': opt_offset = (float)atof(optarg); break;
        case 'S': opt_single_ms = atoi(optarg); break;
        case 'F': opt_floor_max = atoi(optarg); break;
        case 'l': opt_log = optarg; break;
        case 'v': opt_verbose = 1; break;
        case 'i': opt_ki = (float)atof(optarg); break;
        case 'e': opt_look_e = (float)atof(optarg); break;
        case 'a': opt_look_far = (float)atof(optarg); break;
        case 'r': opt_rec = optarg; break;
        case 'R': opt_rec_fps = atoi(optarg); break;
        case 'z': opt_head_dz = (float)atof(optarg); break;
        case 'c': opt_corner_ms = atoi(optarg); break;
        case 'x': opt_smax = (float)atof(optarg); break;
        case 'C': opt_cspeed = atoi(optarg); break;
        default:
            fprintf(stderr, "사용법: %s [-s 속도] [-p Kp] [-k Kh] [-d Kd] [-g Ks] [-o 중앙보정] "
                            "[-S 한쪽선ms] [-F 바닥밝기] [-T outer|inner|auto] [-l 기록.csv] [-v]\n"
                            "       [-i Ki] [-e e높이] [-a 먼쪽높이] [-r 영상폴더] [-R 초당장수] [-z 코너무시폭] [-c 코너지연ms] [-x 최대조향]\n", argv[0]);
            return 1;
        }
    }
    if (opt_look_e < 0.3f || opt_look_e > 0.98f) opt_look_e = 0.80f;
    if (opt_smax <= 0.1f || opt_smax > 1.0f) opt_smax = 1.0f;
    if (opt_look_far < 0.2f || opt_look_far > opt_look_e - 0.1f) opt_look_far = 0.50f;
    rb_set_self(RB_PRIO_LANE, "main");
    signal(SIGINT, on_signal);
    signal(SIGTERM, on_signal);

    int chid = ChannelCreate(_NTO_CHF_PRIVATE);
    rb_client_t cam = RB_CLIENT_INIT(RB_NAME_CAMERA);
    rb_client_t dec = RB_CLIENT_INIT(RB_NAME_DECISION);
    rb_camera_info_t ci;
    int rc = rb_camera_subscribe(&cam, chid, &ci);
    if (rc || ci.status) {
        fprintf(stderr, "[lane] 카메라 구독 실패: %s\n", strerror(rc ? rc : ci.status));
        return 1;
    }
    const rb_cam_shm_t *shm = rb_cam_shm_open();
    if (!shm) {
        fprintf(stderr, "[lane] 공유메모리 %s 열기 실패\n", RB_SHM_CAMERA);
        return 1;
    }
    int W = (int)ci.width, H = (int)ci.height;
    lane_path_init(H);
    lane_preview_t *det = lane_preview_create(W, H);
    lane_preview_set_layout(det, lane == LANE_OUTER);
    uint8_t *img = malloc(RB_CAM_MAX_BYTES), *mask = malloc((size_t)W * H * 3), *ovl = malloc((size_t)W * H * 3);
    if (!det || !img || !mask || !ovl) {
        fprintf(stderr, "[lane] 메모리 부족\n");
        return 1;
    }
    FILE *log = opt_log ? lane_log_open(opt_log) : NULL;
    lane_ctrl_init(W);
    fprintf(stderr, "[lane] 시작: %dx%d, 차로 %s%s, speed=%d Kp=%.2f Kh=%.2f Ki=%.2f Kd=%.2f Ks=%.2f, e높이 %.2f 먼쪽 %.2f, "
                    "코너무시폭 %.2f, 코너지연 %dms, 최대조향 %.2f, 중앙보정 %+.3f, 한쪽선 %dms, 바닥밝기<=%d%s%s\n",
            W, H, lane_name[lane], opt_auto ? " (자동 전환)" : "", opt_speed, opt_kp, opt_kh, opt_ki, opt_kd, opt_ks,
            opt_look_e, opt_look_far, opt_head_dz, opt_corner_ms, opt_smax, opt_offset, opt_single_ms, opt_floor_max, log ? ", 기록 " : "", log ? opt_log : "");
    if (opt_rec)
        lane_rec_start(opt_rec, opt_rec_fps);
    int vote_lane = -1, vote_n = 0, switch_grace = 0;

    uint32_t seq = 0, last_frame = UINT32_MAX;
    uint64_t t0 = 0;
    int last_err = 0, last_mode = -1;
    unsigned mode_count[6] = { 0 };

    while (!quit) {
        struct _pulse p;
        if (MsgReceivePulse(chid, &p, sizeof(p), NULL) == -1 || p.code != RB_PULSE_FRAME)
            continue;
        rb_cam_meta_t m;
        if (rb_cam_read(shm, img, RB_CAM_MAX_BYTES, &m) != 0 || m.frame_no == last_frame)
            continue;
        if ((int)m.width != W || (int)m.height != H)
            continue;
        last_frame = m.frame_no;
        if (!t0) t0 = m.stamp_ns;

        uint64_t tp = rb_now_ns();
        lane_result_t r;
        lane_preview_process_at(det, img, W, H, m.upright ? 0 : 1, mask, ovl, &r, m.stamp_ns / 1e6);
        int fl = floor_luma(img, W, H, (int)m.stride);
        int on_floor = fl <= opt_floor_max;

        /* 자동 차로 판단 (시험용 -T auto): 같은 판단이 8프레임(약 0.5초) 연속이면 전환 */
        if (opt_auto && on_floor && r.bands_ok) {
            int g = guess_lane(&r, W);
            if (g >= 0 && g != lane) {
                vote_n = (g == vote_lane) ? vote_n + 1 : 1;
                vote_lane = g;
                if (vote_n >= 8) {
                    set_lane(det, g, (m.stamp_ns - t0) / 1e9, "자동: 노란선 위치");
                    vote_n = 0;
                    switch_grace = 10;
                }
            } else {
                vote_n = 0;
            }
        }
        if (switch_grace > 0)
            switch_grace--;

        /* 흩어진 노란 점(색 잡음)은 버림 -> 양쪽 선 쌍도 무효, 흰선만으로 따라감 */
        if (r.bands_ok && yellow_erratic(&r, W)) {
            for (int b = 0; b < LANE_BANDS; b++) r.yellow_x[b] = NAN;
            r.valid = 0;
            r.yellow_points = 0;
        }
        if (r.bands_ok && on_floor) learn_width(&r, W, H);

        /* 흐름 3: 목표 경로 (lane_path.c) -> 흐름 4~5: 조향·속도 (lane_ctrl.c) */
        float c[LANE_BANDS];
        int mode = build_path(&r, W, c, lane_ctrl_prev_line(m.stamp_ns));
        lane_cmd_t cmd;
        lane_ctrl_step(&r, c, mode, on_floor, m.stamp_ns, t0, W, H, switch_grace, &cmd);
        mode = cmd.mode;

        rb_lane_req_t q;
        memset(&q, 0, sizeof(q));
        rb_hdr_init(&q.hdr, RB_MSG_LANE_REQ, seq++);
        q.hdr.stamp_ns = m.stamp_ns;          /* 판단에 쓴 프레임 시각 (만료 판단 기준) */
        q.valid = (int16_t)(mode != M_NONE);
        q.speed = (int16_t)(cmd.speed + 0.5f);
        q.steer = cmd.steer;
        q.error = cmd.e;
        q.confidence = cmd.conf;
        rb_reply_t rr;
        memset(&rr, 0, sizeof(rr));
        rc = rb_client_send(&dec, &q, sizeof(q), &rr, sizeof(rr));
        if (rc && !last_err)
            fprintf(stderr, "[lane] decision 전송 실패: %s\n", strerror(rc));
        last_err = rc;
        /* decision 의 차로 명령 (장애물 회피용, 응답의 reserved 칸). 0 = 명령 없음 -> 지금 차로 유지 */
        if (!rc && !opt_auto && (rr.reserved == RB_LANE_CMD_OUTER || rr.reserved == RB_LANE_CMD_INNER)) {
            int want = rr.reserved == RB_LANE_CMD_INNER ? LANE_INNER : LANE_OUTER;
            if (want != lane) {
                set_lane(det, want, (m.stamp_ns - t0) / 1e9, "decision 명령");
                switch_grace = 10;
            }
        }

        lane_rec_offer(img, W, H, (int)m.stride, m.frame_no, m.stamp_ns);
        float proc_ms = (rb_now_ns() - tp) / 1e6f;
        mode_count[mode]++;
        if (mode != last_mode) {
            if (opt_verbose || mode == M_NONE || last_mode == M_NONE)
                fprintf(stderr, "[lane] %7.2fs 모드 %s%s\n", (m.stamp_ns - t0) / 1e9, mode_name[mode],
                        on_floor ? "" : " (트랙 바닥 아님)");
            last_mode = mode;
        }
        if (opt_verbose)
            printf("[lane] #%u %-6s e=%+.2f head=%+.2f steer=%+.2f sp=%3d n=%d %.1fms\n",
                   m.frame_no, mode_name[mode], cmd.e, cmd.head, cmd.steer, q.speed, cmd.n, proc_ms);
        if (log)
            lane_log_row(log, m.frame_no, (m.stamp_ns - t0) / 1e6, &r, c, &cmd, q.speed, proc_ms, fl, lane_name[lane]);
    }
    fprintf(stderr, "[lane] 종료: PAIR %u EST %u YELLOW %u WHITE %u HOLD %u NONE %u\n",
            mode_count[M_PAIR], mode_count[M_EST], mode_count[M_YELLOW],
            mode_count[M_WHITE], mode_count[M_HOLD], mode_count[M_NONE]);
    lane_log_close(log);
    lane_rec_stop();
    return 0;
}
