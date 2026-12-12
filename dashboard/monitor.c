/*
 * monitor.c - 대시보드 "모니터 모드"(-M): 하드웨어를 직접 건드리지 않고
 *             자율주행 프로세스 6개의 상태를 보여 주고, 버튼으로 켜기/출발/정지/끄기를 한다.
 *
 *   상태: 0.1초마다 decision / control / sensor 서비스에 QNX 메시지로 조회 (rbctl 과 같은 방식)
 *   버튼:
 *     auto_start / auto_stop  -> decision 에 RB_MSG_RUN_CTRL (출발 / IDLE)
 *     stack_start             -> ~/rb/run_track.sh 실행 (속도·정지선 수·장애물 설정을 환경변수로)
 *     stack_stop              -> ~/rb/stop_track.sh 실행
 *     servo / cam_save        -> 카메라 각도: control_service 에 RB_MSG_SERVO_CMD / ~/rb/camera.conf 에 저장
 *                                (run_track.sh 가 켤 때 camera.conf 의 TILT, PAN, OFFSET 을 적용 = 항상 같은 각도)
 *     avoid_save              -> 장애물 회피 단계(각도·시간) ~/rb/avoid.conf 에 저장.
 *                                decision 이 1초마다 파일을 보고 바로 적용 (자율주행을 다시 켤 필요 없음, 12-11)
 *     lane_save               -> 코너 값(CDELAY KS LOOKF SMAX) ~/rb/lane.conf 에 저장. run_track.sh 가 켤 때 읽음
 *                                (lane_mission 은 시작 옵션으로만 받음 -> 자율주행 끄고 다시 켜야 적용, 12-11)
 *   스크립트 실행은 몇 초 걸리므로 별도 스레드에서 한다 (웹 서버가 멈추지 않게).
 */
#include <sys/wait.h>
#include "rb_ipc.h"
#include "robot.h"

static pthread_mutex_t lock = PTHREAD_MUTEX_INITIALIZER;
static monitor_view_t  view;
static char            rb_dir[256];
static volatile int    busy;           /* 스크립트 실행 중 */

static const char *state_name(int s)
{
    static const char *n[] = { "IDLE", "RUN", "STOP_OBSTACLE", "STOP_NO_LANE", "STOP_NO_OBSTACLE_DATA",
                               "START", "FINISHED", "AVOID_OUT", "AVOID_PASS", "AVOID_BACK" };
    return s >= 0 && s < 10 ? n[s] : "?";
}

/* ---------------- 카메라 각도 고정값 (rb_dir/camera.conf: TILT= PAN= OFFSET=) ---------------- */
static void cam_conf_load(void)
{
    char path[300], line[96];
    snprintf(path, sizeof(path), "%s/camera.conf", rb_dir);
    view.saved_tilt = RB_CAMERA_TILT_DEG;
    view.saved_pan = RB_CAMERA_PAN_DEG;
    view.saved_offset = 0;
    FILE *f = fopen(path, "r");
    if (!f) return;
    while (fgets(line, sizeof(line), f)) {
        int v; float o;
        if (sscanf(line, "TILT=%d", &v) == 1 && v >= 0 && v <= 180) view.saved_tilt = v;
        else if (sscanf(line, "PAN=%d", &v) == 1 && v >= 0 && v <= 180) view.saved_pan = v;
        else if (sscanf(line, "OFFSET=%f", &o) == 1 && o > -1 && o < 1) view.saved_offset = o;
    }
    fclose(f);
}

/* ---------------- 장애물 회피 설정 (rb_dir/avoid.conf, decision_service -P) ---------------- */
const char *const AVOID_KEYS[12] = { "DIST", "SPEED", "A1", "T1", "A2", "T2", "S", "A3", "T3", "A4", "T4", "RK" };
static const int AVOID_DEF[12] = { 30, 70, 55, 1000, 55, 1000, 0, 55, 1000, 55, 1000, 100 };   /* run_track.sh 기본값과 같게 */
static const int AVOID_MIN[12] = { 5, 20, 0, 0, 0, 0, 0, 0, 0, 0, 0, 30 };
static const int AVOID_MAX[12] = { 150, 255, 120, 5000, 120, 5000, 10000, 120, 5000, 120, 5000, 200 };

static void avoid_conf_load(void)
{
    char path[300], line[96];
    snprintf(path, sizeof(path), "%s/avoid.conf", rb_dir);
    memcpy(view.av, AVOID_DEF, sizeof(view.av));
    FILE *f = fopen(path, "r");
    if (!f) return;
    while (fgets(line, sizeof(line), f)) {
        char key[8]; int v;
        if (line[0] == '#' || sscanf(line, " %7[A-Z0-9] = %d", key, &v) != 2) continue;
        for (int i = 0; i < 12; i++)
            if (!strcmp(key, AVOID_KEYS[i]) && v >= AVOID_MIN[i] && v <= AVOID_MAX[i]) view.av[i] = v;
    }
    fclose(f);
}

/* ---------------- 코너 주행 설정 (rb_dir/lane.conf, run_track.sh 가 켤 때 읽음) ---------------- */
const char *const LANE_KEYS[5] = { "CDELAY", "KS", "LOOKF", "SMAX", "CSPEED" };
static const float LANE_DEF[5] = { 150, 0.4f, 0.40f, 0.5f, 85 };  /* run_track.sh 기본값 (CSPEED 85 는 속도 85 이하면 효과 없음 = v1) */
static const float LANE_MIN[5] = { 0, 0, 0.10f, 0.2f, 0 };
static const float LANE_MAX[5] = { 1000, 1.5f, 0.90f, 1.0f, 255 };

static void lane_conf_load(void)
{
    char path[300], line[96];
    snprintf(path, sizeof(path), "%s/lane.conf", rb_dir);
    memcpy(view.ln, LANE_DEF, sizeof(view.ln));
    FILE *f = fopen(path, "r");
    if (!f) return;
    while (fgets(line, sizeof(line), f)) {
        char key[8]; float v;
        if (line[0] == '#' || sscanf(line, " %7[A-Z] = %f", key, &v) != 2) continue;
        for (int i = 0; i < 5; i++)
            if (!strcmp(key, LANE_KEYS[i]) && v >= LANE_MIN[i] && v <= LANE_MAX[i]) view.ln[i] = v;
    }
    fclose(f);
}

static void set_msg(const char *fmt, const char *a)
{
    pthread_mutex_lock(&lock);
    snprintf(view.msg, sizeof(view.msg), fmt, a);
    pthread_mutex_unlock(&lock);
    fprintf(stderr, "[monitor] %s\n", view.msg);
}

static void *poll_main(void *arg)
{
    (void)arg;
    rb_client_t dec = RB_CLIENT_INIT(RB_NAME_DECISION);
    rb_client_t ctl = RB_CLIENT_INIT(RB_NAME_CONTROL);
    rb_client_t sen = RB_CLIENT_INIT(RB_NAME_SENSOR);
    struct timespec next;
    rb_period_init(&next);
    for (;;) {
        /* 자율주행 프로세스가 떠 있는지: 서버 이름이 등록돼 있는지 확인 (없으면 조회 안 함 = 빠름) */
        int have_dec = access("/dev/name/local/" RB_NAME_DECISION, F_OK) == 0;
        int have_ctl = access("/dev/name/local/" RB_NAME_CONTROL, F_OK) == 0;
        int have_sen = access("/dev/name/local/" RB_NAME_SENSOR, F_OK) == 0;
        rb_hdr_t q;
        rb_decision_status_t ds;
        rb_control_status_t cs;
        rb_sensor_data_t sd;
        int dok = 0, cok = 0, sok = 0;
        if (have_dec) { rb_hdr_init(&q, RB_MSG_DECISION_STATUS, 0); dok = rb_client_send(&dec, &q, sizeof(q), &ds, sizeof(ds)) == 0; }
        if (have_ctl) { rb_hdr_init(&q, RB_MSG_CONTROL_STATUS, 0);  cok = rb_client_send(&ctl, &q, sizeof(q), &cs, sizeof(cs)) == 0; }
        if (have_sen) { rb_hdr_init(&q, RB_MSG_SENSOR_GET, 0);      sok = rb_client_send(&sen, &q, sizeof(q), &sd, sizeof(sd)) == 0; }

        pthread_mutex_lock(&lock);
        view.active = 1;
        view.busy = busy;
        view.dec_ok = dok; view.ctl_ok = cok; view.sen_ok = sok;
        view.stack = have_dec || have_ctl || have_sen;
        if (dok) {
            snprintf(view.state, sizeof(view.state), "%s", state_name(ds.state));
            view.run_s = ds.run_ms / 1000.0;
            view.stoplines = ds.stopline_count; view.stopline_target = ds.stopline_target;
            view.on_line = ds.on_line;
            view.cmd_speed = ds.cmd_speed; view.cmd_steer = ds.cmd_steer;
            view.lane_valid = ds.lane_valid; view.lane_age_ms = ds.lane_age_ms;
            view.obs_stop = ds.obstacle_stop; view.obs_cm = ds.obstacle_cm; view.obs_age_ms = ds.obstacle_age_ms;
        } else {
            snprintf(view.state, sizeof(view.state), "%s", view.stack ? "응답 없음" : "꺼짐");
        }
        if (cok) {
            view.left = cs.left; view.right = cs.right;
            view.ctl_timeout = cs.timed_out; view.i2c_ok = cs.i2c_ok;
        }
        if (sok) {
            view.us_cm = sd.ultrasonic_cm;
            for (int i = 0; i < 4; i++) view.line[i] = sd.line[i];
        }
        pthread_mutex_unlock(&lock);
        rb_period_wait(&next, 100);
    }
    return NULL;
}

/* ---------------- 버튼 동작 ---------------- */
typedef struct { char cmd[384]; char label[32]; } job_t;

static void *job_main(void *arg)
{
    job_t *j = arg;
    set_msg("%s 실행 중...", j->label);
    int rc = system(j->cmd);
    int ok = rc != -1 && WIFEXITED(rc) && WEXITSTATUS(rc) == 0;
    pthread_mutex_lock(&lock);
    snprintf(view.msg, sizeof(view.msg), "%s %s", j->label, ok ? "완료" : "실패 (/tmp/rb_track.out 확인)");
    pthread_mutex_unlock(&lock);
    fprintf(stderr, "[monitor] %s\n", view.msg);
    busy = 0;
    free(j);
    return NULL;
}

/* inner: rb_dir 안에서 실행할 명령 (숫자만 끼워 넣은 고정 문자열이라 셸 주입 걱정 없음) */
static int run_script(const char *label, const char *inner)
{
    if (busy) { set_msg("%s", "이전 동작이 아직 진행 중"); return -1; }
    job_t *j = calloc(1, sizeof(*j));
    if (!j) return -1;
    snprintf(j->label, sizeof(j->label), "%s", label);
    snprintf(j->cmd, sizeof(j->cmd), "cd %s && %s > /tmp/rb_track.out 2>&1", rb_dir, inner);
    busy = 1;
    pthread_t t;
    if (pthread_create(&t, NULL, job_main, j) != 0) { busy = 0; free(j); return -1; }
    pthread_detach(t);
    return 0;
}

static int run_ctrl(int on)
{
    rb_client_t dec = RB_CLIENT_INIT(RB_NAME_DECISION);
    rb_run_ctrl_t m;
    memset(&m, 0, sizeof(m));
    rb_hdr_init(&m.hdr, RB_MSG_RUN_CTRL, 0);
    m.run = on;
    rb_reply_t r;
    int rc = rb_client_send(&dec, &m, sizeof(m), &r, sizeof(r));
    if (dec.coid >= 0) name_close(dec.coid);
    set_msg("%s", rc ? "decision 연결 안 됨 (자율주행을 먼저 켜세요)" : on ? "출발!" : "정지 (IDLE)");
    return rc;
}

void monitor_command(const char *cmd, int speed, int lines, int obs)
{
    if (!strcmp(cmd, "auto_start"))      run_ctrl(1);
    else if (!strcmp(cmd, "auto_stop"))  run_ctrl(0);
    else if (!strcmp(cmd, "stack_start")) {
        if (speed < 0) speed = 0;
        if (speed > 255) speed = 255;
        if (lines < 0) lines = 0;
        if (lines > 20) lines = 20;
        char inner[96];
        snprintf(inner, sizeof(inner), "SPEED=%d LINES=%d OBS=%d ./run_track.sh", speed, lines, obs ? 1 : 0);
        pthread_mutex_lock(&lock);       /* 켜면 control_service 가 저장된 각도로 맞춘다 */
        cam_conf_load();
        view.cam_tilt = view.saved_tilt;
        view.cam_pan = view.saved_pan;
        pthread_mutex_unlock(&lock);
        run_script("자율주행 켜기", inner);
    } else if (!strcmp(cmd, "stack_stop")) {
        run_script("자율주행 끄기", "./stop_track.sh");
    }
}

void monitor_servo(int id, int angle)
{
    if (id != RB_SERVO_TILT_ID && id != RB_SERVO_PAN_ID) return;
    if (angle < 0) angle = 0;
    if (angle > 180) angle = 180;
    rb_client_t ctl = RB_CLIENT_INIT(RB_NAME_CONTROL);
    rb_servo_cmd_t m;
    memset(&m, 0, sizeof(m));
    rb_hdr_init(&m.hdr, RB_MSG_SERVO_CMD, 0);
    m.servo_id = (int16_t)id;
    m.angle = (int16_t)angle;
    rb_reply_t r;
    memset(&r, 0, sizeof(r));
    int rc = rb_client_send(&ctl, &m, sizeof(m), &r, sizeof(r));
    if (ctl.coid >= 0) name_close(ctl.coid);
    if (rc || r.status) {
        set_msg("%s", "카메라 각도 변경 실패: 자율주행을 먼저 켜세요 (서보는 control_service 가 움직임)");
        return;
    }
    pthread_mutex_lock(&lock);
    if (id == RB_SERVO_TILT_ID) view.cam_tilt = angle; else view.cam_pan = angle;
    pthread_mutex_unlock(&lock);
}

void monitor_cam_save(void)
{
    char path[300], tmp[310];
    snprintf(path, sizeof(path), "%s/camera.conf", rb_dir);
    snprintf(tmp, sizeof(tmp), "%s.tmp", path);
    pthread_mutex_lock(&lock);
    int t = view.cam_tilt, p = view.cam_pan;
    float o = view.saved_offset;
    pthread_mutex_unlock(&lock);
    FILE *f = fopen(tmp, "w");
    if (!f || fprintf(f, "# 카메라 고정값 (대시보드에서 저장). run_track.sh 가 켤 때 적용\n"
                         "TILT=%d\nPAN=%d\nOFFSET=%.3f\n", t, p, o) < 0 || fclose(f) != 0 || rename(tmp, path) != 0) {
        set_msg("%s", "카메라 각도 저장 실패");
        return;
    }
    pthread_mutex_lock(&lock);
    view.saved_tilt = t; view.saved_pan = p;
    snprintf(view.msg, sizeof(view.msg), "카메라 각도 저장: 상하 %d° / 좌우 %d° (다음 켜기부터 적용)", t, p);
    pthread_mutex_unlock(&lock);
    fprintf(stderr, "[monitor] %s\n", view.msg);
}

void monitor_avoid_save(const int in[12])
{
    int v[12];
    for (int i = 0; i < 12; i++)
        v[i] = in[i] < AVOID_MIN[i] ? AVOID_MIN[i] : in[i] > AVOID_MAX[i] ? AVOID_MAX[i] : in[i];
    char path[300], tmp[310];
    snprintf(path, sizeof(path), "%s/avoid.conf", rb_dir);
    snprintf(tmp, sizeof(tmp), "%s.tmp", path);
    FILE *f = fopen(tmp, "w");
    int ok = f != NULL;
    if (ok) {
        ok = fprintf(f, "# 장애물 회피 설정 (대시보드에서 저장). decision 이 1초마다 보고 바로 적용 (회피 동작 중이면 끝난 뒤)\n"
                        "# DIST 시작 거리 cm, SPEED 회피 속도, A=각도(도) T=시간(ms), S=직진 ms(0=없음)\n"
                        "# ① 처음 왼쪽 A1/T1  ② 일직선 오른쪽 A2/T2  ③ 직진 S  ④ 복귀 오른쪽 A3/T3  ⑤ 일직선 왼쪽 A4/T4\n"
                        "# RK 오른쪽 꺾기 세기 %% (②④ 조향 x RK/100, 100 = 그대로)\n") > 0;
        for (int i = 0; ok && i < 12; i++)
            ok = fprintf(f, "%s=%d\n", AVOID_KEYS[i], v[i]) > 0;
        if (fclose(f) != 0) ok = 0;
    }
    if (!ok || rename(tmp, path) != 0) {
        set_msg("%s", "회피 설정 저장 실패");
        return;
    }
    pthread_mutex_lock(&lock);
    memcpy(view.av, v, sizeof(view.av));
    snprintf(view.msg, sizeof(view.msg), "회피 설정 저장: %dcm 속도%d | %d°/%dms %d°/%dms 직진%dms %d°/%dms %d°/%dms 오른쪽%d%% (1초 안에 적용)",
             v[0], v[1], v[2], v[3], v[4], v[5], v[6], v[7], v[8], v[9], v[10], v[11]);
    pthread_mutex_unlock(&lock);
    fprintf(stderr, "[monitor] %s\n", view.msg);
}

void monitor_lane_save(const float in[5])
{
    float v[5];
    for (int i = 0; i < 5; i++)
        v[i] = in[i] < LANE_MIN[i] ? LANE_MIN[i] : in[i] > LANE_MAX[i] ? LANE_MAX[i] : in[i];
    v[0] = (float)(int)(v[0] + 0.5f);                  /* CDELAY 는 ms 정수 */
    v[4] = (float)(int)(v[4] + 0.5f);                  /* CSPEED 정수 */
    char path[300], tmp[310];
    snprintf(path, sizeof(path), "%s/lane.conf", rb_dir);
    snprintf(tmp, sizeof(tmp), "%s.tmp", path);
    FILE *f = fopen(tmp, "w");
    int ok = f != NULL;
    if (ok) {
        ok = fprintf(f, "# 코너 주행 설정 (대시보드에서 저장). run_track.sh 가 켤 때 읽음 = 자율주행 끄고 다시 켜야 적용\n"
                        "# v1 값: CDELAY=150 KS=0.40 LOOKF=0.40 SMAX=0.50 CSPEED=85 (CSPEED = 코너 속도 상한, 속도 85 이하면 효과 없음)\n"
                        "CDELAY=%d\nKS=%.2f\nLOOKF=%.2f\nSMAX=%.2f\nCSPEED=%d\n", (int)v[0], v[1], v[2], v[3], (int)v[4]) > 0;
        if (fclose(f) != 0) ok = 0;
    }
    if (!ok || rename(tmp, path) != 0) {
        set_msg("%s", "코너 설정 저장 실패");
        return;
    }
    pthread_mutex_lock(&lock);
    memcpy(view.ln, v, sizeof(view.ln));
    snprintf(view.msg, sizeof(view.msg), "코너 설정 저장: CDELAY %d, KS %.2f, LOOKF %.2f, SMAX %.2f, 코너 속도 %d (다음 '자율주행 켜기'부터)",
             (int)v[0], v[1], v[2], v[3], (int)v[4]);
    pthread_mutex_unlock(&lock);
    fprintf(stderr, "[monitor] %s\n", view.msg);
}

void monitor_get(monitor_view_t *out)
{
    pthread_mutex_lock(&lock);
    *out = view;
    pthread_mutex_unlock(&lock);
}

int monitor_init(const char *dir)
{
    if (dir && *dir) snprintf(rb_dir, sizeof(rb_dir), "%s", dir);
    else snprintf(rb_dir, sizeof(rb_dir), "%s/rb", getenv("HOME") ? getenv("HOME") : "/data/home/qnxuser");
    memset(&view, 0, sizeof(view));
    view.active = 1;
    view.us_cm = -1;
    snprintf(view.state, sizeof(view.state), "꺼짐");
    snprintf(view.msg, sizeof(view.msg), "모니터 모드: %s", rb_dir);
    cam_conf_load();
    avoid_conf_load();
    lane_conf_load();
    view.cam_tilt = view.saved_tilt;     /* 자율주행이 켜져 있으면 control_service 가 이 값으로 맞춰 둔 상태 */
    view.cam_pan = view.saved_pan;
    fprintf(stderr, "[monitor] 모니터 모드 - 하드웨어는 자율주행 프로세스가 사용. 스크립트 위치 %s\n", rb_dir);
    pthread_t t;
    return start_thread(&t, PRIO_STATUS, poll_main, NULL, "monitor");
}
