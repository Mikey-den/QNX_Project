# team10 자율주행 — 프로세스·IPC 구조 (0단계 공통 기반)

`QNX_팀업무분담_및_프로세스구조.pdf`(2026-11-25)의 설계를 코드로 옮긴 것입니다.
**메시지 규격(`common/include/rb_msg.h`)은 셋이 합의한 뒤에 확정합니다.** 바꾸고 싶은 점은 PR 리뷰나 단톡방에서 말해 주세요.

![QNX 프로세스·IPC 구조](docs/architecture.png)

그림 원본은 `docs/architecture.svg`(확대해도 선명, 보고서용)이고, 다시 만들려면 `python tools/diagram/architecture.py`를 실행합니다.

## 폴더 구성

| 폴더 | 담당 | 내용 |
|---|---|---|
| `common/include/` | 공통 (C 관리, 변경은 합의) | `rb_msg.h` 메시지 규격 · `rb_ipc.h` IPC 도우미 · `rb_config.h` 우선순위 표 |
| `camera_service/` | C | 카메라 프레임 → 공유 메모리, 새 프레임 펄스 |
| `sensor_service/` | C | 초음파·라인·IR 측정값 제공 |
| `lane_mission/` | **A** | 차선 인식 + PD → 조향·속도 요청 |
| `obstacle_mission/` | **B** | 장애물 검출 → 정지·해제 요청 |
| `decision_service/` | C | 정지 우선 최종 판단, 데이터 만료 검사 |
| `control_service/` | C | 최종 명령 → 모터, 명령 만료 시 정지 |
| `rbctl/` | 공통 | 시험 도구 (start/stop/status/watch/drive/servo/sensor) |
| `dashboard/` | 개발용 | 브라우저 대시보드 (자율주행 프로세스와 **동시 실행 금지**: 같은 모터·GPIO 사용) |

각 폴더가 Momentics 프로젝트 하나 = 프로세스 하나입니다. Momentics에서 **File → Import → Existing Projects into Workspace**로 저장소 폴더를 고르면 7개가 한 번에 들어옵니다.

## 데이터 흐름과 IPC

```
camera_service ──(공유메모리 /rb_camera_frame + 펄스)──▶ lane_mission ──RB_MSG_LANE_REQ──┐
                                                                                        ▼
                                                                                decision_service ──RB_MSG_DRIVE_CMD(20ms마다)──▶ control_service ─▶ 모터
                                                                                        ▲
sensor_service ──(RB_MSG_SENSOR_GET 응답)──▶ obstacle_mission ──RB_MSG_OBSTACLE_REQ──────┘
```

| 연결 | 방식 | 이유 |
|---|---|---|
| 미션 → decision, decision → control, obstacle → sensor | **메시지 전달** (`name_attach`/`name_open` + `MsgSend`/`MsgReceive`/`MsgReply`) | 작은 데이터, 동기 응답, 우선순위 상속 |
| camera → lane | **공유 메모리 + seqlock**, 새 프레임은 **펄스**(`MsgDeliverEvent`) | 프레임이 커서(320×180×3 = 170KB) 복사 전송 부적합. 쓰는 쪽이 읽는 쪽을 기다리지 않음 |
| 모든 `MsgSend` | `TimerTimeout` 100ms | 서버가 멈춰도 클라이언트는 안 멈춤 |

## 주행 단계 (decision, 규격 v2)

코스: 오른쪽 정지선에서 출발 → 바깥 트랙을 반시계로 한 바퀴 → 같은 정지선에서 도착.

```
IDLE ──rbctl start──▶ START ──(3초 경과)──▶ RUN ──(정지선 N개째)──▶ FINISHED (정지 유지)
                      출발 정지선·횡단보도 무시        장애물·차선 문제가 생기면 정지
```

- **정지선 감지:** 바닥 라인센서 4개가 모두 밝은 색(흰선)을 20ms 이상 밟으면 정지선 1개로 셉니다. `decision`이 10ms마다 `sensor_service`에 조회합니다.
- **횡단보도:** 정지선 바로 뒤에 있으므로, 한 번 센 뒤 2.5초 동안은 다시 세지 않아 같은 사건으로 묶습니다.
- **도착 조건:** 정지선 N개째이고, 출발 후 최소 시간(기본 20초)이 지났을 때
- **옵션:** `-L N` 도착 정지선 수(기본 2) · `-I ms` 출발 무시(3000) · `-G ms` 재감지 금지(2500) · `-T 초` 최소 주행 시간(20) · `-B k` 밝은 센서 수(4) · `-A 속도` 마지막 구간 속도 제한
- **⚠️ N 값과 라인센서 반응은 트랙에서 확인해야 합니다.** 사진상 한 바퀴에 정지선이 2~3개 있습니다.
- `rbctl status` 첫 줄에 주행 시간과 정지선 카운트가 나옵니다.

## 차로 모드 (lane_mission, 장애물 회피 준비)

노란선은 두 차로 사이의 **중앙선**이라, 어느 차로에서든 보입니다. 차로 모드는 "노란선이 어느 쪽 경계인지"만 뒤집습니다.

| | OUTER 바깥 차로 (기본, 대회 코스) | INNER 안쪽 차로 (회피용) |
|---|---|---|
| 왼쪽 경계 / 오른쪽 경계 | 노란선 / 바깥 흰선 | 안쪽 흰선 / 노란선 |
| 검출기 첫 탐색 위치 | 노랑은 화면 25%, 흰색은 75% | 노랑은 75%, 흰색은 25% |
| 노란선만 보일 때 경로 | 노란선 **+** 차로폭/2 (오른쪽으로) | 노란선 **−** 차로폭/2 (왼쪽으로) |
| 흰선만 보일 때 경로 | 흰선 − 차로폭/2 | 흰선 + 차로폭/2 |
| 차로폭 학습 | 바깥 차로용 | 안쪽 차로용 (처음엔 바깥 값으로 시작) |

- **두 선이 다 보일 때는 모드와 상관없이** 두 선의 가운데를 따라갑니다. 모드가 결과를 바꾸는 건 한쪽 선만 보일 때입니다.
- **모드 전환 방법**
  1. 시작 옵션: `lane_mission -T outer`(기본) / `-T inner`
  2. **decision 명령 (회피용):** `LANE_REQ`에 대한 답장(`rb_reply_t.reserved`)에 `RB_LANE_CMD_OUTER`(1) / `RB_LANE_CMD_INNER`(2)를 넣으면, lane이 다음 프레임부터 전환합니다. 0이면 명령 없음입니다. 지금 decision 은 항상 0 을 보냅니다 — 장애물 회피(12-11)는 차로 모드를 바꾸지 않고 decision 이 조향을 직접 정하는 시간 동작이라 쓰지 않음. (규격 추가, 팀 합의 대기)
     - 상태 `RB_STATE_AVOID_OUT / AVOID_PASS / AVOID_BACK` 추가 (enum 뒤에 붙여 기존 번호 그대로). decision 은 이 상태에서도 주행 명령을 보내고, 조향·속도는 decision 이 정한 값(왼쪽 45도 → 오른쪽 → 직진 → 오른쪽 → 왼쪽).
  3. 자동 (시험용 `-T auto`): 차 가까이(화면 아래 10개 띠)의 노란선이 화면 왼쪽 40% 안에 8프레임 연속 있으면 바깥, 오른쪽 40% 안에 있으면 안쪽으로 바꿉니다. 녹화 재생 시험용이고, 실제 주행에서는 1·2번을 씁니다.
- 전환하면 검출기 추적 기록을 새로 시작하고, 0.7초 동안은 경로가 크게 움직여도 버리지 않습니다(넘어가는 중이라 정상).

## 안전 규칙 (decision 판단 순서, 위가 우선)

1. IDLE(시작 전) 또는 FINISHED(도착) → 정지. `rbctl start`로 새 주행을 시작합니다.
2. 장애물 메시지가 없거나 300ms보다 오래됨 → 정지 (장애물 미션이 죽어도 멈춤)
3. 장애물 `stop=1` → 정지, `stop=0`이 오면 자동 재출발 (회피를 켜면 `STOPCM` 12cm = 회피 실패 시 마지막 안전장치. 회피 단계는 정지 중에도 유지, 시간은 정지 동안 안 셈)
4. 차선 메시지가 없거나 200ms보다 오래됨, 또는 `valid=0` → 정지
5. 그 외 → 차선 요청의 speed/steer로 주행

추가로 **control은 300ms 동안 명령을 못 받으면 스스로 정지**합니다(decision이 죽어도 멈춤).

## 우선순위 (`rb_config.h`, 모두 SCHED_RR)

| 프로세스 | 스레드 | 우선순위 |
|---|---|---|
| control_service | watchdog / i2c / main(수신) | 40 / 35 / 30 |
| decision_service | loop(50Hz) / main(수신) | 30 / 25 |
| sensor_service | measure / main(수신) | 28 / 24 |
| obstacle_mission | main | 26 |
| lane_mission | main | 20 |
| camera_service | main / sub(구독 수신) | 18 / 16 |

수신 스레드는 메시지를 보낸 클라이언트의 우선순위를 **상속**합니다. 시험 중 `pidin`에서 decision의 main이 26(obstacle과 같음)으로 보인 것이 이 때문입니다.

## 팀원별 시작점

- **A (`lane_mission/`, `feature/integration`에서 통합 완료 2026-12-02):**
  - `lane_preview.c/.h`: A의 검출기(HSV 노랑·흰색 → 24개 띠 sliding window → 중앙 경로)를 복사한 것입니다. 띠별 좌표를 밖으로 내보내도록만 바꿨습니다.
  - `main.c`: 경로 결정과 조향을 합니다.
    - 경로 모드: PAIR(양쪽 선) / EST(A의 추정) / **YELLOW·WHITE(한쪽 선 + 학습한 차로 폭)** / HOLD(0.3초 유지) / NONE(정지)
    - 조향: `steer = Kp·e + Kh·head + Kd·de/dt`
  - 안전장치:
    - 화면 아래가 밝으면(검은 바닥이 아니면) 정지합니다.
    - 경로를 놓쳤다가 한쪽 선으로 다시 잡는 것은 최근 4초 안에 양쪽 선을 확인했을 때만 허용합니다.
    - 한 프레임 사이 경로가 30% 넘게 튀면 버립니다.
  - 실행 옵션: `-s 속도 -p Kp -k Kh -d Kd -g Ks -o 중앙보정 -S 한쪽선ms -F 바닥밝기 -T outer|inner|auto -l 기록.csv -v`
  - 튜닝할 것: Kp·Kh(곡선 반응), Ks(곡선 감속), `-F`(트랙 조명에서 바닥 밝기 최대 135까지 관측됨)
- **B (`obstacle_mission/main.c`):** 25cm 미만이면 정지하고, 35cm 넘는 상태가 0.8초 유지되면 해제합니다. 센서 이상이 3회 연속이면 정지합니다.
  - 초음파가 반사를 못 받으면(앞이 비어 있음) 400cm로 보고합니다. 고장으로 보지 않습니다.
  - 실행 옵션: `-s 정지cm -r 해제cm -v`
  - 트랙에서 확인할 것: 모서리에서 바깥 칸막이를 장애물로 잘못 보고 서는지
- **C:** 서비스 3개는 실제 하드웨어로 동작합니다(2026-12-02). 하드웨어 없이 시험할 때는 아래 옵션을 씁니다.

| 서비스 | 하드웨어 없이 시험 | 그 외 옵션 |
|---|---|---|
| `camera_service` | `-f` 가짜 영상, **`-p 녹화.nv12seq` 녹화 재생**(`-x` 배속, `-l` 반복) | `-u N` 카메라 유닛(기본 3), `-R` 180° 회전 끔, `-F fps` 최대 fps |
| `sensor_service` | `-f` 가짜 거리(10~100cm 왕복) | `-i` IR 센서 사용 |
| `control_service` | `-n` dry-run (I2C 안 씀) | `-m 최소PWM`, `-t L,R` 쏠림 보정, `-c 상하,좌우` 카메라 각도, `-C` 서보 안 건드림 |

## 빌드

Git Bash에서:
```bash
source /c/Users/limki/qnx800/qnxsdp-env.sh      # 각자 SDP 경로
for p in control_service decision_service sensor_service camera_service lane_mission obstacle_mission rbctl; do make -C $p; done
```
결과물은 `<프로젝트>/aarch64/o-le-g/<프로젝트>_g`입니다. Momentics에서는 프로젝트 우클릭 → Build Project.

## 파이에서 실행·시험

```bash
mkdir -p ~/rb   # 바이너리를 여기로 scp
cd ~/rb
./control_service_g &  ./decision_service_g &  ./sensor_service_g &  ./camera_service_g &
./obstacle_mission_g & ./lane_mission_g -s 100 &
./rbctl_g start      # 주행 시작
./rbctl_g watch      # 0.2초마다 상태
./rbctl_g stop       # IDLE
./rbctl_g sensor     # 센서값 1회
./rbctl_g snap /tmp/a.ppm   # 카메라 프레임 저장
```
**⚠️ 실제 하드웨어 모드에서 `rbctl start`를 하면 바퀴가 돕니다.** 처음에는 바퀴를 띄우고 `lane_mission -s 0`(속도 0)으로 시작하세요.
끝낼 때: `slay -f lane_mission_g obstacle_mission_g decision_service_g camera_service_g sensor_service_g control_service_g`

**control만 단독 시험:** decision을 끄고 `./rbctl_g drive 100 100 1` (1초 동안 전진 명령)

### 0단계 시험 결과 (2026-11-25, 파이에서 가짜 데이터로)
- 가짜 영상 → lane(조향 +0.30) → decision RUN → control 왼쪽 130 / 오른쪽 69: **통과**
- 가짜 거리 20cm 미만 → STOP_OBSTACLE, 해제 → RUN 반복: **통과**
- obstacle 종료 → STOP_NO_OBSTACLE_DATA, 재시작 → 복귀: **통과**
- camera 종료 → STOP_NO_LANE, 재시작 → RUN: **통과**
- decision 종료 → control이 309ms 후 자체 정지, 재시작 → 복귀: **통과**

## 브랜치 규칙

```
main ── feature/platform (C)
     ├─ feature/lane     (A)
     └─ feature/obstacle (B)
```
1. 자기 브랜치로 이동합니다: `git switch feature/lane` (처음이면 `git fetch` 먼저)
2. 담당 폴더만 수정하고 커밋한 뒤 push: `git push`
3. 단독 검증이 끝나면 GitHub에서 **PR → main**을 엽니다. 나머지 두 명 중 한 명이 확인하고 병합합니다.
4. 다른 사람 작업 받기: `git switch feature/lane && git merge origin/main`
5. **`common/include/`를 바꿀 때는 먼저 합의**하고, `RB_PROTO_VERSION`을 올리고, 모두 다시 빌드합니다.
