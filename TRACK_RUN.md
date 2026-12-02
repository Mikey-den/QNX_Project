# 트랙 주행 안내 (현장에서 이 순서대로)

파이의 `~/rb` 폴더에 최신 실행 파일과 스크립트가 있습니다(2026-12-02 기준, `feature/integration`).

## 0. 준비물
- 노트북과 랜선. 파이는 `192.168.137.2`, 노트북 랜 어댑터는 `192.168.137.1`
- 충전된 배터리, **바퀴를 띄울 받침**(상자 등)
- 차를 바로 들어 올릴 수 있는 사람 1명 (비상 정지용)

## 1. 접속
PowerShell에서:
```powershell
ssh -m hmac-sha2-512 qnxuser@192.168.137.2
```
접속한 뒤:
```bash
cd ~/rb
slay -f raspbot_dash      # 대시보드가 켜져 있으면 끔 (같이 켜면 모터가 충돌함)
```

## 2. 켜기 / 출발 / 정지

| 할 일 | 명령 |
|---|---|
| 켜기 (차는 아직 안 움직임) | `./run_track.sh` |
| **출발** | `./rbctl_g start` |
| **정지** (가장 빠름) | `./rbctl_g stop` |
| 상태 계속 보기 (Ctrl+C로 끝) | `./rbctl_g watch` |
| 전부 끄기 | `./stop_track.sh` |

설정은 앞에 붙여서 바꿉니다. 예: `SPEED=60 OBS=0 LINES=0 ./run_track.sh`

| 설정 | 뜻 | 기본 |
|---|---|---|
| `SPEED` | 기본 속도 (0~255) | 70 |
| `KP` `KH` `KD` `KS` | 조향 계수 (아래 튜닝 표 참고) | 1.0 0.6 0.05 0.5 |
| `LINES` | 도착으로 볼 정지선 수 (0이면 멈추지 않고 계속 주행) | 2 |
| `MINRUN` | 최소 주행 시간(초). 이보다 빨리 세면 도착으로 보지 않음 | 20 |
| `OBS` | 1=장애물 판단 켬, 0=끔 | 1 |
| `STOPCM` `RELCM` | 장애물 정지 / 해제 거리(cm) | 25 35 |
| `MINPWM` | 바퀴가 움직이기 시작하는 최소 출력 | 0 |
| `TRIM` | 좌우 쏠림 보정 `"왼쪽,오른쪽"` | 1.0,1.0 |
| `LANE` | outer(바깥 차로) / inner(안쪽 차로) | outer |

**설정을 바꿀 때는 `./stop_track.sh`로 끄고 다시 켜야 합니다.**

## 3. 시험 순서 (처음 갔을 때)

1. **바퀴 띄우고 동작 확인**
   - `SPEED=60 ./run_track.sh` → `./rbctl_g start` → 바퀴가 도는지 봅니다.
   - 차를 손으로 들어 트랙 선 위에 대 보면서, `./rbctl_g watch`에서 조향(`st=`)이 바뀌는지 확인합니다.
   - 확인이 끝나면 `./rbctl_g stop`
2. **바닥 센서 확인** (차를 트랙에 내려놓고, 프로그램은 켜 둔 채)
   - `./rbctl_g sensor`
   - 검은 바닥에서 `line=[1 1 1 1]`, **흰 정지선 위에서 `[0 0 0 0]`**이 나와야 정지선 도착이 동작합니다.
   - 노란선이나 횡단보도 위에서도 4개가 모두 0이 되는지도 확인하세요. 그렇다면 잘못 셀 수 있습니다.
   - 상자를 앞에 두고 초음파 거리를 확인합니다.
3. **바퀴가 움직이기 시작하는 최소 출력 재기**
   - 대시보드나 `./rbctl_g drive 40 40 1`로 값을 올려 가며, **바닥에서** 바퀴가 움직이기 시작하는 값을 찾습니다.
   - 그 값을 `MINPWM`에 넣습니다.
4. **차선만 주행** (장애물·도착 끔)
   - `./stop_track.sh` 후 `OBS=0 LINES=0 SPEED=60 ./run_track.sh`
   - 바깥 차로에 놓고 `./rbctl_g start` → 직선, 곡선 순서로 확인합니다.
5. **장애물 추가:** `OBS=1`(기본값)로 켜고 상자를 놓습니다. 멈췄다가, 상자를 치우면 다시 출발하는지 봅니다.
6. **전체 한 바퀴:** 한 바퀴에 정지선이 몇 개인지 세서 `LINES=그 수`로 켭니다. 오른쪽 출발 정지선에 놓고 `start` → 도착 정지선에서 멈추는지 확인합니다.

## 4. 튜닝 표

| 증상 | 바꿀 것 |
|---|---|
| 좌우로 흔들림 (지그재그) | `KP` 낮추기 (1.0 → 0.7), `KD` 올리기 (0.05 → 0.1) |
| 곡선에서 바깥으로 밀려남 | `KH` 올리기 (0.6 → 0.9), `SPEED` 낮추기, `KS` 올리기 (곡선 감속) |
| 곡선에서 너무 일찍·많이 꺾음 | `KH` 낮추기 |
| 직진할 때 한쪽으로 쏠림 | `TRIM` (예: 오른쪽으로 쏠리면 `TRIM=0.95,1.0`) |
| 출발을 못 하거나 곡선에서 멈춤 | `MINPWM` 올리기, `SPEED` 올리기 |
| 모서리에서 벽을 장애물로 보고 섬 | `STOPCM` 줄이기 (25 → 18) |
| 트랙 위인데 계속 정지 (`STOP_NO_LANE`) | 조명이 밝으면 `FLOOR=180`. 그래도 안 되면 `lane.log` 확인 |
| 정지선을 못 셈 / 너무 일찍 멈춤 | 2번 센서 확인, `LINES` / `MINRUN` 조정 |

`./rbctl_g watch` 화면에서 볼 것:
- `decision:` 상태: IDLE / START / RUN / STOP_OBSTACLE / STOP_NO_LANE / FINISHED
- `cmd sp= st=`: 지금 보내는 속도와 조향
- `정지선 n/N`: 지금까지 센 정지선 수

## 5. ⚠️ 비상 정지
- **노트북 연결이 끊겨도 차는 계속 달립니다.** 프로그램은 파이 안에서 돕니다. 항상 사람이 차 옆에 있어야 합니다.
- 정지 방법(빠른 순):
  1. `./rbctl_g stop`
  2. 차 들어 올리기 또는 전원 스위치
  3. `./stop_track.sh`
- 차선을 놓치면(0.2초), 장애물 미션이 죽으면(0.3초), 판단 프로세스가 죽으면(0.3초) 차는 스스로 멈춥니다.

## 6. 주행 기록 가져오기
매 실행마다 `~/rb/logs/run01`, `run02`, … 폴더가 생깁니다. `logs/latest`가 마지막 실행입니다.
- `lane.csv`: 프레임마다 모드, 조향, 속도, 인식된 선 위치
- `decision.log`: 상태 변화, 정지선 카운트
- `settings.txt`: 그때 쓴 설정

PC로 가져오기 (PowerShell):
```powershell
scp -o MACs=hmac-sha2-512 -r qnxuser@192.168.137.2:rb/logs .
```
`python tools/replay/summarize.py logs/run01/lane.csv`로 모드 비율과 조향을 볼 수 있습니다. 단, 이 스크립트의 구간 나누기는 녹화 영상 기준이라 실주행 기록에는 맞지 않을 수 있습니다.

## 7. 실행 파일을 새로 올릴 때 (코드를 고친 경우)
PC의 Git Bash에서 빌드한 뒤 복사합니다:
```bash
source /c/Users/limki/qnx800/qnxsdp-env.sh
for p in control_service decision_service sensor_service camera_service lane_mission obstacle_mission rbctl; do make -C $p; done
scp -o MACs=hmac-sha2-512 */aarch64/o-le-g/*_g tools/track/*.sh qnxuser@192.168.137.2:rb/
```
