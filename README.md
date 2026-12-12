# team10 · QNX 기반 자율주행 모형차

Raspberry Pi 5 + **QNX SDP 8.0** + Yahboom Raspbot. ROS 없이 **QNX 프로세스·스레드와 IPC(메시지 패싱, 공유 메모리, 펄스)** 만으로 만든 자율주행입니다.

- **코스:** 바깥 차로를 반시계 방향으로 주행 (왼쪽 노란 중앙선, 오른쪽 흰 바깥선)
- **장애물:** 앞 45cm 안에 장애물이 있으면 왼쪽 차로로 피했다가 원래 차로로 돌아옴. 아주 가까우면(12cm) 정지, 치우면 재출발
- **최종 결과 (버전2, git 태그 `v2`):** 속도 120, 137초 동안 정지 없이 7바퀴, 바퀴마다 장애물 회피 1번씩 7번 모두 성공 (주행 run117)

---

## 1. 폴더 구조 (Momentics 워크스페이스)

```
team10_final_2026/                 ← Momentics 워크스페이스 (압축을 푼 폴더)
├─ common/include/                 공통 헤더: rb_msg.h(메시지 규격) rb_ipc.h(IPC 도우미) rb_config.h(우선순위 표)
│
├─ camera_service/     ┐
├─ sensor_service/     │ 하드웨어 계층 (장치를 여는 유일한 프로세스들)
├─ control_service/    ┘
├─ lane_mission/       ┐ 인식·미션 계층 (장치를 직접 만지지 않음)
├─ obstacle_mission/   ┘
├─ decision_service/     판단 계층 (미션 요청 → 최종 주행 명령)
├─ rbctl/                명령줄 도구 (start / stop / status)
├─ dashboard/            브라우저 대시보드 (모니터·설정, 파이 :8080)
│
├─ docs/                 구조도(architecture.svg), 설계(ARCHITECTURE.md), 트랙 기록(TRACK_RUN.md), 하드웨어 사진 …
└─ tools/                트랙 실행 스크립트(track/), 재생 시험(replay/), 분석(analysis/), 팀원 A 의 검출기 시제품
```

- 프로세스 폴더 8개는 **각각 Momentics C 프로젝트** (`.project`, `.cproject`, QNX 표준 재귀 makefile).
- 프로세스 안에서는 **스레드·역할마다 파일을 나눔** (아래 §3).

## 2. 새 PC 에서 빌드하기

**Momentics IDE**
1. 압축을 풂 → Momentics 실행 → 워크스페이스로 `team10_final_2026` 폴더 선택
2. `File → Import → General → Existing Projects into Workspace` → *Select root directory* 에 같은 폴더 → 프로젝트 8개 모두 체크 → **Finish**
3. 프로젝트 전체 선택 → 오른쪽 클릭 `Build Project`
   → 결과: `<프로젝트>/aarch64/o-le-g/<이름>_g` (예: `lane_mission/aarch64/o-le-g/lane_mission_g`, 대시보드는 `raspbot_dash_g`)

**명령줄 (Git Bash 등)**
```bash
source <QNX설치경로>/qnxsdp-env.sh          # 예: ~/qnx800/qnxsdp-env.sh
for p in camera_service sensor_service control_service lane_mission obstacle_mission decision_service rbctl dashboard; do
    make -C $p || break
done
```
경고 없이 빌드됩니다. 필요한 것은 QNX SDP 8.0 (aarch64le 타깃) 뿐이며 외부 라이브러리는 SDP 에 들어 있는 것만 씁니다 (`libcamapi`, `libsocket`, `libm`).

**파이에서 실행:** 실행 파일을 파이 `~/rb/` 에 올린 뒤 `sh ~/rb/run_track.sh` (모든 튜닝 값이 이 스크립트에 있음) → `./rbctl_g start`. 대시보드로는 ① 자율주행 켜기 → ② 출발. 자세한 절차는 [docs/TRACK_RUN.md](docs/TRACK_RUN.md).

## 3. 프로세스와 스레드

![구조도](docs/architecture.svg)

정책은 모두 **SCHED_RR**, 우선순위는 [common/include/rb_config.h](common/include/rb_config.h) 한 곳에서 정합니다.
원칙: **안전(정지) > 구동 > 판단 > 센서 타이밍 > 미션 > 영상 > 기록**

| 프로세스 | 스레드 (우선순위) | 하는 일 | 파일 |
|---|---|---|---|
| **control_service** | watchdog (40) | 10ms 주기, 명령이 300ms 끊기면 모터 정지 | `main.c` |
| | i2c (35) | 모터·서보 I2C 전송 (좌 = 속도×(1+조향), 우 = 속도×(1−조향)) | `motor_hw.c` |
| | main (30) | `rb_control` 서버: 주행 명령 수신 | `main.c` |
| **decision_service** | loop (30) | 50Hz 최종 판단 → control 로 명령 (정지도 매 주기 전송) | `decide.c` |
| | | 장애물 회피 단계 ①~⑤ (loop 안에서), `avoid.conf` 1초마다 다시 읽기 | `avoid.c` |
| | stopline (30) | 100Hz 바닥 라인센서 → 정지선 카운트 → 도착 | `stopline.c` |
| | main (25) | `rb_decision` 서버: lane/obstacle/rbctl 요청 저장만 하고 바로 응답 | `main.c` |
| **sensor_service** | us (28) | 초음파 60ms 주기, 3회 중앙값 (에코 시간 측정이라 타이밍 민감) | `main.c` |
| | line (28) | 라인센서·IR 10ms 주기 | `main.c` |
| | main (24) | `rb_sensor` 서버: 최신값 응답 | `main.c` |
| **obstacle_mission** | main (26) | 20Hz: 초음파 조회 → 정지/해제 판단 → decision 으로 전송 | `main.c` |
| **lane_mission** | main (20) | 프레임 펄스마다: 차선 검출 → 목표 경로 → 조향·속도 → decision 으로 전송 | `main.c` |
| | | 검출기 (HSV 노랑/흰색, 24개 띠 sliding window) | `lane_preview.c` |
| | | 차로 모델·목표 경로 고르기·직선 맞추기 | `lane_path.c` |
| | | 조향 법칙 (코너 진입 지연, 출구 감쇠, 최대 조향, 변화 한계, HOLD, 코너 감속) | `lane_ctrl.c` |
| | | 프레임마다 CSV 기록 | `lane_log.c` |
| | rec (10) | 주행 영상 JPEG 저장 (가장 낮게: 조향 계산을 밀어내지 않음) | `lane_rec.c` |
| **camera_service** | main (18) | 카메라 프레임 → 640×360 변환 → 공유 메모리 쓰기 → 구독자에게 펄스 | `main.c`, `camera_hw.c` |
| | sub (16) | `rb_camera` 서버: 구독 요청 수신 | `main.c` |

- **우선순위 상속:** 서버의 수신 스레드는 메시지를 보낸 클라이언트의 우선순위를 물려받습니다 (QNX 메시지 패싱의 기본 동작). 그래서 서버 수신 스레드를 따로 높이지 않고, **주기 작업(watchdog, 판단 루프, 센서 측정)을 수신보다 높게** 두어 요청이 몰려도 주기가 밀리지 않게 했습니다.
- **고장 안전:** 모든 `MsgSend` 에 커널 타임아웃 100ms (`TimerTimeout`) → 서버가 멈춰도 클라이언트는 멈추지 않음. 데이터가 오래되면 정지 (차선 200ms, 장애물 300ms, control 명령 300ms). 서버가 다시 뜨면 클라이언트가 자동으로 다시 연결.
- **미션은 모터를 직접 만지지 않음:** lane 은 조향·속도 요청, obstacle 은 정지·해제 요청만 보내고 최종 명령은 decision 하나가 정함.

## 4. IPC 와 메시지

| 경로 | 방식 | 메시지 (`rb_msg.h`) |
|---|---|---|
| camera → lane | **공유 메모리** `/rb_camera_frame` (seqlock) + 새 프레임 **펄스** `RB_PULSE_FRAME` | `rb_cam_shm_t` (640×360 RGB, 프레임 번호, 시각) |
| lane → camera | 메시지 패싱 (구독 1회, 펄스 받을 채널 알려 줌) | `rb_camera_sub_t` → `rb_camera_info_t` |
| obstacle → sensor | 메시지 패싱 (20Hz 조회) | `RB_MSG_SENSOR_GET` → `rb_sensor_data_t` (초음파 cm, 라인 4개, IR) |
| decision → sensor | 메시지 패싱 (100Hz 조회) | 같음 (정지선용 라인센서) |
| lane → decision | 메시지 패싱 (프레임마다) | `rb_lane_req_t` (유효, 속도, 조향 −1~+1, 오차, 신뢰도) |
| obstacle → decision | 메시지 패싱 (20Hz) | `rb_obstacle_req_t` (정지 여부, 거리 cm) |
| decision → control | 메시지 패싱 (50Hz) | `rb_drive_cmd_t` (RUN/STOP, 속도 0~255, 조향) |
| rbctl / dashboard → decision | 메시지 패싱 | `rb_run_ctrl_t` (출발/정지), `RB_MSG_DECISION_STATUS` (상태 조회) |

- 서버는 `name_attach()` 로 이름(`rb_camera`, `rb_sensor`, `rb_decision`, `rb_control`)을 붙이고, 클라이언트는 `name_open()` 으로 찾음.
- 모든 메시지 앞에 공통 헤더 `rb_hdr_t` (종류, 프로토콜 버전, 순번, `CLOCK_MONOTONIC` 생성 시각). 버전이 다르면 받는 쪽이 거절.
- 큰 영상은 복사 대신 공유 메모리, 알림은 가벼운 펄스(데이터 없음, 막히지 않음).

## 5. 주행 판단 (decision_service)

```
IDLE ─rbctl start─▶ START ─3초─▶ RUN ──────────────────────────▶ (정지선 N개째) FINISHED
                                  │  앞 45cm 장애물 + 직선
                                  ├─▶ AVOID_OUT  ① 왼쪽 꺾기 ② 오른쪽(일직선)
                                  │   AVOID_PASS ③ 직진
                                  │   AVOID_BACK ④ 오른쪽(복귀) ⑤ 왼쪽(일직선) ─▶ RUN
                                  ├─▶ STOP_OBSTACLE  (12cm 안, 치우면 자동 재출발)
                                  └─▶ STOP_NO_LANE   (차선을 놓침)
```
규칙은 위에서부터 먼저 걸리는 것이 이김 = **정지 우선**: 시작 전/도착 → 장애물 데이터 없음·만료 → 장애물 정지 → 차선 없음·만료 → 주행. 회피 단계의 각도·시간은 대시보드에서 바꾸면 `avoid.conf` 에 저장되고 1초 안에 적용됩니다.

## 6. 문서

| 문서 | 내용 |
|---|---|
| [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md) | 메시지 규격 상세, 시험 방법 |
| [docs/TRACK_RUN.md](docs/TRACK_RUN.md) | 트랙 현장 절차, 설정값 표, **주행별 튜닝 기록 (run05~run117)** |
| [docs/PROGRESS.md](docs/PROGRESS.md) | 진행 상황, 하드웨어 상태 |
| [docs/RPI_SETUP_NOTES.md](docs/RPI_SETUP_NOTES.md) | 파이 설정·배선 |
| [dashboard/README.md](dashboard/README.md) | 대시보드 사용법 |
| [tools/replay/README.md](tools/replay/README.md) | 녹화 재생 시험 (모터 없이 같은 장면으로 조향 비교) |
| [AGENTS.md](AGENTS.md) | 이어서 작업하는 사람·AI 용 인수인계 (작업 순서, 주의사항) |
