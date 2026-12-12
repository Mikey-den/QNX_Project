# AGENTS.md — AI 에이전트(및 사람)용 인수인계 안내

> **마지막 업데이트: 2026-12-12** (최종 = **버전2, git 태그 `v2`**) · 버전1 = 태그 `v1` (되돌리는 법 §6)
> 이 저장소에서 일하는 AI 코딩 에이전트(Claude Code, Codex, Cursor 등)는 **이 파일을 먼저 읽고** 시작하세요.
> 사람도 이 파일 하나로 "지금 어디까지 왔고, 다음에 뭘 하면 되는지" 알 수 있게 썼습니다.
> 답변·문서·커밋 메시지는 **한국어**로 씁니다 (팀 규칙).

---

## 0. 30초 요약

- **무엇:** Raspberry Pi 5 + QNX 8.0 + Yahboom Raspbot 모형차. 대회 코스 = **바깥 차로를 반시계 방향으로 한 바퀴** (왼쪽 노란 중앙선, 오른쪽 흰 바깥선). 앞에 장애물이 있으면 **왼쪽 차로로 피해 갔다가 원래 차로로 복귀** (12-11 요구. 예전 요구는 "멈췄다가 치우면 재출발").
- **코드:** QNX 프로세스 6개 + IPC ([README.md](README.md) = 제출용 개요: 폴더·스레드·우선순위·IPC 표, [ARCHITECTURE.md](docs/ARCHITECTURE.md)). ROS 없음.
- **제출물 (12-12 정리):** 저장소 맨 위가 Momentics 워크스페이스. `python tools/make_submission.py` → `team10_final_2026.zip` (새 폴더에 풀어 8개 모두 경고 없이 빌드 확인). 12-12 에 lane_mission·decision_service 를 역할별 파일로 나눔 (로직 그대로, 재생 비교로 v2 와 같은 결과 확인. 파이에는 아직 v2 실행 파일).
- **작업 브랜치:** **`feature/integration`** (최신). `main` 은 아직 옛날 상태. 트랙 시험이 끝나면 PR 로 합칠 예정.
- **최종 = 버전2 (git 태그 `v2`, 2026-12-12).** 사람 평가 "완벽". 검증 주행 **run117: 137초 동안 정지 없이 7바퀴, 바퀴마다 장애물 회피 1번씩 7번 모두 성공.** 파이 `~/rb/v2/` 에 그대로 복사 + `sh ~/rb/v2/restore.sh` 로 언제든 되돌림 (§6).
- **코너 (속도 120):** 대시보드 속도 **120**, 코너 설정 `lane.conf` = CDELAY 150 · KS 0.40 · LOOKF 0.40 · SMAX 0.50 · **CSPEED 85** (코너는 85 로 감속). lane_mission 에 속도 85 초과 시간 값 보정, 코너 HOLD 0.7초, 코너 감속, 코너 출구 감쇠·오른쪽 치우침·빨리 풀기 (12-11~12, run76~108, §5). 모든 코너 출구 e +0.19 안. 카메라 125/82, `TRIM` 1.0,0.9.
- **장애물 회피:** 대시보드 '장애물' 칸 켬(OBS=1). `avoid.conf` = **시작 45cm · 속도 70 · ① 왼쪽 40도 800ms · ② 오른쪽 40도 800ms · ③ 직진 400ms · ④ 오른쪽 44도 800ms · ⑤ 왼쪽 40도 800ms · 오른쪽 세기 RK 85%** (decision 이 1초 안에 적용). 같은 조향이면 오른쪽이 더 많이 돌아(run111) 오른쪽 단계 조향 x RK/100 (12-12 추가). 값은 [tools/track/v2/](tools/track/v2/) 에도.
- **코너·회피 값은 특별한 이유 없이 바꾸지 말 것.** 바꿨다가 나빠지면 `sh ~/rb/v2/restore.sh`.

## 1. 먼저 읽을 문서 (순서)

| 문서 | 내용 |
|---|---|
| **AGENTS.md** (이 파일) | 현재 상태, 작업 루프, 함정, 다음 할 일 |
| [TRACK_RUN.md](docs/TRACK_RUN.md) | 현장 절차(접속→켜기→출발→정지), 설정값 표, **§4 튜닝 표 + 주행별 튜닝 기록(run05~run42)** ← 무엇을 왜 바꿨는지 전부 여기 |
| [PROGRESS.md](docs/PROGRESS.md) | 전체 진행 상황, 하드웨어 상태, 남은 문제 |
| [ARCHITECTURE.md](docs/ARCHITECTURE.md) | 프로세스·IPC 구조, 메시지 규격 |
| [tools/replay/README.md](tools/replay/README.md) | 녹화 재생 시험, CSV 열 설명 |
| [TEAM_GIT_GUIDE.md](docs/TEAM_GIT_GUIDE.md) | 팀 git 사용법 |
| [RPI_SETUP_NOTES.md](docs/RPI_SETUP_NOTES.md) | 파이 설정 메모 |

## 2. 저장소 지도

```
camera_service/    ① 카메라 -> 공유 메모리 (640x360 바로 선 영상). -p 파일: 녹화 재생, -R: 회전 안 함
sensor_service/    ② 초음파·라인·IR. -f: 가짜 센서
(저장소 맨 위 = Momentics 워크스페이스. 프로세스 폴더 8개가 각각 Momentics C 프로젝트, 12-12 역할별로 파일 나눔)
camera_service/    ① 카메라 -> 공유 메모리 (640x360 바로 선 영상). -p 파일: 녹화 재생, -R: 회전 안 함
sensor_service/    ② 초음파·라인·IR. -f: 가짜 센서
lane_mission/      ③ 차선 인식 + 조향. main.c 맨 위 주석에 스레드·파일·전체 흐름
  main.c             명령줄, 카메라 구독(펄스 + 공유메모리), 프레임 루프, decision 으로 전송
  lane_preview.c     팀원 A 의 검출기 (HSV 노랑/흰색, 24개 띠 sliding window)
  lane_path.c        차로 모델·차로폭, 목표 경로 고르기(build_path), 직선 맞추기(fit_path)
  lane_ctrl.c        조향 법칙·속도 (코너 진입 지연, 출구 감쇠·치우침·빨리 풀기, SMAX, 변화 한계, HOLD, 코너 감속) ← 코너 튜닝은 여기
  lane_log.c         프레임마다 CSV 한 줄
  lane_rec.c         주행 프레임 jpg 저장 스레드 (우선순위 10)
obstacle_mission/  ④ 초음파로 장애물 정지/해제 판단
decision_service/  ⑤ 최종 판단. decision.h = 스레드끼리 나눠 쓰는 상태(dec_lock)
  main.c             요청 수신 서버 스레드 (25)
  decide.c           50Hz 판단 루프 스레드 (30): IDLE/START/RUN/STOP_*/AVOID_*/FINISHED -> control
  avoid.c            장애물 회피 ①~⑤, avoid.conf 읽기 ← 회피 튜닝은 여기 (값은 대시보드)
  stopline.c         정지선 카운트 스레드 (30)
control_service/   ⑥ 모터·서보. 바퀴 혼합: 왼쪽 = sp*(1+steer), 오른쪽 = sp*(1-steer)
rbctl/             명령줄 도구 (start/stop/status/watch/sensor/drive)
common/include/    rb_msg.h (메시지 규격), rb_ipc.h (IPC 도우미), rb_config.h (스레드 우선순위 표)
dashboard/         브라우저 대시보드 (파이 :8080). 모니터 모드 -M 은 부팅 때 자동 실행. Makefile = QNX 프로젝트, Makefile.pi = 파이에서 직접 빌드
docs/              ARCHITECTURE.md, TRACK_RUN.md(튜닝 기록), PROGRESS.md, RPI_SETUP_NOTES.md, TEAM_GIT_GUIDE.md, architecture.svg, hardware/(사진)
tools/track/       run_track.sh(전부 켜기, 모든 튜닝 기본값이 여기), stop_track.sh, wifi_fix.sh, restore_v1/v2.sh, v2/(최종 설정)
tools/replay/      frames_to_nv12seq.py(주행 프레임 -> 재생 파일), replay_run.sh(파이에서 재생), overlay*.py, summarize.py
tools/analysis/    video_sheet.py(탑뷰 영상 타일), frame_sheet.py(차 카메라 프레임 타일), corner_table.py(구간 값 표)
tools/make_submission.py  제출용 team10_final_2026.zip 만들기 (git 관리 파일만, 큰 영상 뺌)
tools/lane_preview_prototype/  팀원 A 의 검출기 시제품 (예전 lane_mission/preview, 빌드 대상 아님)
replay_results/    주행 기록·재생 결과 (git 제외, 각자 PC 에만)
```

## 3. 환경 (PC: Windows + Git Bash, 대상: 파이)

### 빌드
QNX SDP 8.0 이 PC 에 설치돼 있어야 합니다 (경로는 PC마다 다름. 아래는 원래 담당자 PC 예).
```bash
source ~/qnx800/qnxsdp-env.sh          # 예: /c/Users/<이름>/qnx800/qnxsdp-env.sh
make -C lane_mission                    # -> lane_mission/aarch64/o-le-g/lane_mission_g
for p in control_service decision_service sensor_service camera_service lane_mission obstacle_mission rbctl dashboard; do make -C $p; done
# 대시보드 결과는 dashboard/aarch64/o-le-g/raspbot_dash_g -> 파이 ~/dashboard/raspbot_dash 로 올림
```
- 경고 없이 빌드돼야 합니다. 빌드 결과물(`*_g`, `o-le-g/*`)은 git 에서 제외됩니다.
- Momentics IDE 로 열어도 되지만 `.metadata/` 는 올리지 마세요.

### 파이 접속
- 계정 `qnxuser`. **SSH 는 MAC 옵션이 꼭 필요**: `ssh -m hmac-sha2-512 qnxuser@<파이주소>` (scp 는 `-o MACs=hmac-sha2-512`)
- 주소: 휴대폰 핫스팟 `Asdf` 에 붙으면 DHCP 주소 (12-07 기준 `10.21.80.175`, 바뀔 수 있음), 랜선이면 `192.168.137.2`. 자세한 건 [TRACK_RUN.md §1](docs/TRACK_RUN.md).
- **Windows 기본 ssh(PowerShell)는 `Corrupted MAC` 오류가 날 수 있음 → Git Bash 의 ssh 를 쓸 것** ([RPI_SETUP_NOTES.md](docs/RPI_SETUP_NOTES.md)).
- **처음 한 번 (새 PC): SSH 키 등록.** 키가 없으면 에이전트의 비대화식 ssh 가 비밀번호에서 막힙니다. 사람이 Git Bash 에서 직접:
  ```bash
  ssh-keygen -t ed25519            # 키가 없을 때만, 엔터 연타
  cat ~/.ssh/id_ed25519.pub | ssh -m hmac-sha2-512 qnxuser@<주소> "mkdir -p ~/.ssh && chmod 700 ~/.ssh && cat >> ~/.ssh/authorized_keys && chmod 600 ~/.ssh/authorized_keys"
  ```
  (이때 한 번 qnxuser 비밀번호 입력 — 팀 단톡방/담당자에게 물어볼 것. 에이전트는 비밀번호를 입력하지 말 것.)
- 그 뒤 에이전트는 `ssh -o BatchMode=yes -o ConnectTimeout=10 -m hmac-sha2-512 qnxuser@<주소> '명령'` 처럼 비대화식으로.
- **핫스팟:** 파이는 `Asdf` 라는 이름의 핫스팟에 자동으로 붙습니다. 원래 폰이 없으면 **다른 사람 폰에서 같은 이름·같은 비밀번호(2.4GHz, WPA2)로 핫스팟을 켜면** 그대로 붙습니다. 새 핫스팟을 등록하려면 랜선으로 접속해 `sh ~/rb/wifi_fix.sh "이름" 비번 [우선순위]`.
- 대시보드: `http://<파이주소>:8080/` — ① 자율주행 켜기 → ② 출발 → 정지(Space). 속도 칸 값은 브라우저에 기억됨.

### 파이 안 (`~/rb`)
- 실행 파일 `*_g`, `run_track.sh`, `stop_track.sh`, `camera.conf`(대시보드에서 저장한 카메라 각도 `TILT= PAN= OFFSET=`)
- 주행 기록: `~/rb/logs/runNN/` (`settings.txt`, `lane.csv`, `lane.log`, `decision.log`, `frames/*.jpg` 초당 10장). `logs/latest` = 마지막.
- 백업: `lane_mission_g.bak_runNN` / `run_track.sh.bak_runNN` = "runNN 을 분석해서 고치기 **직전**" 파일. 나빴던 빌드는 `.bad_runNN`.
  - 지금 올라가 있는 것 = **버전2 (v2, 12-12 최종)** = `~/rb/v2/` 와 같음. 그 전 단계별 백업: `*.bak_rk`(RK 넣기 직전), `lane_mission_g.bak_run104~106`, `*.bak_run93~96`, v1 은 `~/rb/v1/`.
  - 메시지 규격(`rb_msg.h`)이 바뀌었으므로 **실행 파일 7개는 같이 빌드한 것끼리** 올릴 것 (decision 은 예전 lane 의 짧은 메시지도 받긴 함).

## 4. 작업 루프 (지금까지 이렇게 해 왔음 — 그대로 이어서 하면 됨)

1. **주행:** 사람이 트랙에서 대시보드로 주행. 가능하면 **위에서 내려다본 영상(탑뷰)** 을 휴대폰으로 찍어 PC 로 옮김(세로 720x1280 일 때가 많음).
2. **기록 가져오기** (Git Bash):
   ```bash
   D=run43   # 이번 주행 번호 (파이 ~/rb/logs 의 마지막)
   mkdir -p replay_results/track_1207/$D
   ssh -m hmac-sha2-512 qnxuser@<주소> "cd ~/rb/logs/$D && tar cf - ." | tar xf - -C replay_results/track_1207/$D
   cat replay_results/track_1207/$D/settings.txt     # SPEED, KS, SMAX, CDELAY, TILT/PAN 확인!
   ```
3. **무슨 일이 있었는지 보기**
   - 탑뷰: `python tools/analysis/video_sheet.py 영상.mp4 시작 끝 0.25 out.jpg 6 0,0,720,1280` → 그림을 열어 코너에서 차가 어디로 갔는지 확인.
   - 차 카메라: `python tools/analysis/frame_sheet.py replay_results/track_1207/$D 20 24 2 out.jpg`
   - 값: `python tools/analysis/corner_table.py replay_results/track_1207/$D/lane.csv 20 24`
   - 결과 영상(겹쳐 그리기): `python tools/replay/overlay_video.py .../lane.csv .../frames out.mp4`
   - **시간 맞추기:** 탑뷰 영상 시각 ≠ lane.csv `t_ms`(프로그램 시작 기준). 차가 처음 움직이는 순간 / 코너에서 조향이 커지는 순간을 양쪽에서 찾아 차이(오프셋)를 구함. 주행마다 다름.
4. **원인 가설 → 코드 수정** (`lane_mission/main.c`). 한 번에 한두 가지만 바꾸기. 바꾼 이유를 주석에 `(runNN: ...)` 형식으로 남기기 (기존 주석 참고).
5. **재생으로 비교** (트랙 없이, 모터 안 돌림):
   ```bash
   python tools/replay/frames_to_nv12seq.py replay_results/track_1207/$D/lane.csv replay_results/track_1207/$D/frames /tmp/${D}c.nv12seq 15 30   # 관심 구간(초)만
   cat /tmp/${D}c.nv12seq | ssh -m hmac-sha2-512 qnxuser@<주소> "cat > /tmp/${D}c.nv12seq"
   cat lane_mission/aarch64/o-le-g/lane_mission_g | ssh ... 'cat > ~/rb/lane_mission_g.test; chmod +x ~/rb/lane_mission_g.test'
   cat tools/replay/replay_run.sh | ssh ... 'cat > ~/rb/replay_run.sh'          # 처음 한 번
   ssh ... "sh ~/rb/replay_run.sh /tmp/${D}c.nv12seq /tmp/old lane_mission_g"         # 현재 빌드
   ssh ... "sh ~/rb/replay_run.sh /tmp/${D}c.nv12seq /tmp/new lane_mission_g.test"    # 고친 빌드
   ssh ... "cat /tmp/new/lane.csv" > new.csv   # 그리고 corner_table.py 로 old/new 비교
   ```
   - 재생은 **열린 루프**: 차가 실제로 안 움직이니 "같은 장면에서 조향이 어떻게 달라졌나"만 봄. 실제 주행에서만 생기는 색 잡음은 재현 안 됨.
   - 가끔 0프레임이 나옴 → 한 번 더 실행.
6. **파이에 올리기** (자율주행이 꺼져 있을 때만):
   ```bash
   ssh ... 'pidin -F "%N" | grep -c lane_mission_g$'     # 0 이어야 함 (실행 중이면 ./stop_track.sh)
   ssh ... 'cd ~/rb && cp lane_mission_g lane_mission_g.bak_'$D' && cp run_track.sh run_track.sh.bak_'$D
   cat lane_mission/aarch64/o-le-g/lane_mission_g | ssh ... 'cat > ~/rb/lane_mission_g'
   cat tools/track/run_track.sh | ssh ... 'cat > ~/rb/run_track.sh'
   ```
7. **기록:** [TRACK_RUN.md §4](docs/TRACK_RUN.md) "튜닝 기록" 끝에 `- runNN (설정): 증상. 원인. 수정. 재생 비교: 전 → 후.` 한 줄 추가. 설정 기본값을 바꿨으면 §2-B 표와 `run_track.sh` 머리 주석도 같이.
8. 사람에게: 무엇을 봤고, 무엇을 바꿨고, **트랙에서 아직 검증 안 된 것**이 뭔지, 다음 주행에서 증상별로 어떤 값을 바꾸면 되는지(예: `SMAX=0.6`) 알려 주기.

## 5. lane_mission 조향 — 알아야 할 것

`main.c` 맨 위 주석에 전체 흐름이 있습니다. 핵심만:

- **모드(경로 출처):** PAIR(양쪽 선) / EST(검출기가 한쪽으로 추정) / YELLOW / WHITE(한쪽 선 + 학습한 차로폭/2) / HOLD(0.3초 직전 조향 유지) / NONE(정지).
  코너에서는 노란선이 화면 왼쪽으로 빠져 **WHITE(바깥 흰선만)** 로 도는 경우가 대부분.
- **조향:** `steer = KP*e + KH*head_eff + KI*적분 + KD*de/dt` (−1 왼쪽 ~ +1 오른쪽)
  - `e` = 가까운 곳(`LOOKE`)에서 경로가 화면 중앙에서 벗어난 정도, `head` = 먼 쪽(`LOOKF`) − 가까운 쪽 차이(코너 예측)
  - `head_eff`: |head| ≤ `HDZ`(0.25) 무시, 그 위로 비선형으로 세게. 흰선이 화면 70% 위에만 있으면 |head| 0.75 까지만 믿음.
  - **코너 진입 지연 `CDELAY`**: |head| 가 0.5 에 닿은 뒤 150ms 동안 head 를 안 씀 (일찍 꺾어 안쪽 노란선 밟는 것 방지).
  - **최대 조향 `SMAX` 0.5** (12-11 run51 에서 0.55 → 0.5): 1.0 이면 안쪽 바퀴가 멈춰 제자리 회전(run28 에서 문제). 단, |e| 가 0.2→0.5 로 벌어지면 1.0 까지 자동으로 풂(바깥으로 밀릴 때 비상 조향).
  - 흰선만 보는 모드(WHITE)에선 비상 풀림을 0.75 까지만, 초당 0.6 씩 (`WHITE_RELIEF_MAX/RATE`, 12-11 run52: 코너 후반 e 가 튀어 -0.92 로 확 꺾던 것). 코너 중 HOLD 는 0.9배 감속만.
  - 조향 변화 한계 초당 1.4 (`STEER_SLEW`, 12-11 2.0 → 1.4), WHITE 로 도는 중엔 조향을 프레임당 0.05 씩만 풂 (`STEER_RELEASE`, 코너 끝까지 꺾음 유지).
  - **속도 85 넘으면 시간 값 자동 보정 (12-11 run93):** `STEER_SLEW`, 코너 진입 지연, `STEER_RELEASE`, `WHITE_RELIEF_RATE` 를 SPEED/85 배 (120 → 1.41배, 진입 지연은 나눔). 120 에서 대시보드 값을 바꿔도 차이가 없던 이유 = 조향 변화 한계가 병목. 85 이하는 v1 그대로. 백업 `lane_mission_g.bak_run93`.
  - **코너 속도 상한 `CSPEED` (12-11 run95, 기본 85, `-C`):** 코너가 보이면 기준 속도를 85 로, 0.4초 조용하면 SPEED 로 복귀. 감속 조건 (12-12 run96 에서 앞당김): |head| > 0.15(`CSLOW_HEAD`), 노란선이 사라진 EST, 흰선만/코너 HOLD, |조향| > 0.25, |e| > 0.3 → 기록상 모든 코너에서 꺾기 0.43~0.5초 전. 시간 값 배율은 코너에서도 SPEED 기준(120 → 1.41배, 12-12; run95 판은 코너에서 1 로 돌려 덜 꺾었음). 대시보드 '코너 주행 설정' 다섯째 칸. 백업 `*.bak_run95`, `lane_mission_g.bak_run96`.
  - **코너 출구 감쇠 (12-12 run104, `EXIT_*`):** 꺾는 중(|직전 조향| > 0.25)에 e 가 초당 0.5 넘게 0 쪽으로 줄면 그만큼 조향을 미리 풂 (0.15 × (de/dt − 0.5), 최대 0.4, 흰선 모드 천천히 풀기도 건너뜀). 한 바퀴에 한 코너 출구에서 노란선을 밟던 것. 백업 `lane_mission_g.bak_run104`.
  - **코너 출구 오른쪽 치우침 (12-12 run105, `EXIT_BIAS*`):** 흰선만 보고 도는 동안 + 그 뒤 1초 동안 목표를 오른쪽으로 0.08 (화면 반폭 비율). 꺾어 들어가는 중엔 빨리 뺌. 출구 감쇠 뒤에도 모든 코너 출구에서 왼쪽 바퀴가 노란선에 걸쳐 나오던 것 (차 폭이 차로 절반이라 조금만 왼쪽이어도 걸림). 백업 `lane_mission_g.bak_run105`.
  - **코너 출구 빨리 풀기 (12-12 run106, `EXIT_SLEW_X` 2):** 꺾던 조향을 0 쪽으로 풀 때(출구 감쇠 중이거나 차가 이미 경로 안쪽) 조향 변화 한계를 2배로, 0 까지만. 랩마다 같은 코너 출구에서 계산한 조향은 0 인데 변화 한계 때문에 -0.4 로 남아 노란선을 넘던 것. 백업 `lane_mission_g.bak_run106`.
  - **코너 중 HOLD 0.7초 (12-11 run94):** |조향| > 0.3 이면 선을 놓쳐도 0.7초(`HOLD_CORNER_MS`) 동안 계속 꺾음 (다른 땐 0.3초). 120 에서 코너 중간에 흰선이 0.3~0.5초 사라져 차선 없음 정지하던 것. 백업 `lane_mission_g.bak_run94`.
- **속도:** `sp = SPEED * (1 - KS*|steer|)`, HOLD 에선 ×0.6. 기본 SPEED 65, KS 0.4 → 코너(조향 0.5)에서 52, 안쪽 바퀴 약 26.
- **경로 선택 안전장치(build_path):** 노란선 우선 / 직전 경로와 이어지는 쪽 / 노란 점이 6개 이하인데 흰선이 9점 이상·3배 이상이면 흰선(가짜 노란 점 대비) / 한 프레임에 화면 30% 넘게 튀면 HOLD 시간(0.3초) 동안만 버림.
- **실제로 쓰이는 값은 `tools/track/run_track.sh` 기본값**입니다 (`main.c` 의 기본값과 다를 수 있음). 대시보드 ① 버튼은 `SPEED LINES OBS` 만 넘기고 나머지는 전부 run_track.sh 기본값.
- 루프 약 23Hz(처리 ~42ms), 프레임 저장 10fps.

## 6. 현재 상태와 다음 할 일 (2026-12-12, 최종 v2)

### 트랙 결과 요약 (자세한 건 TRACK_RUN §4 튜닝 기록)
- run27: 처음 한 바퀴 완주. 이후 코너 다듬기.
- run40~46: 카메라가 120/80 으로 바뀌어 있어 코너 후 안쪽 과회전 → 125/82 로 되돌림.
- run46~48: 차가 왼쪽으로 쏠림(직선에서 늘 오른쪽 조향 +0.1 필요) → `TRIM` 1.0,0.9 → run49~ 직선 가운데 주행.
- run51: 코너를 0.2초 만에 확 꺾어 고정 반경으로 돎 → `SMAX` 0.5, 조향 변화 초당 1.4.
- run52~55: 코너 후반(45도 뒤) 갑자기 -0.92 로 꺾임 → 흰선 모드 비상 조향 0.75·초당 0.6 으로 완화, 코너 중 HOLD 감속 0.9배.
- **12-11: 사람이 이 상태로 코너 주행 확정.** 되돌릴 백업: 파이 `~/rb/*.bak_run56` 이 확정 직전 빌드.

### 장애물 회피 (12-11 시간 동작, 12-12 트랙에서 값 맞춤 = v2 최종)
- **동작 (decision_service 만, lane_mission 은 안 바뀜):** RUN 중 초음파 < 시작 거리(30) cm 2번 연속 + 직선(|조향| < 0.35) → ① 왼쪽 A1도를 T1 ms → ② 오른쪽 A2도 T2 ms(다시 일직선 = 왼쪽으로 비켜 남) → ③ 직진 S ms → ④ 오른쪽 A3도 T3 ms(복귀) → ⑤ 왼쪽 A4도 T4 ms(일직선 = 원래 차로) → 차선 추종. 각도나 시간이 0 인 단계는 건너뜀. 상태는 ①②=`AVOID_OUT`, ③=`AVOID_PASS`, ④⑤=`AVOID_BACK`. 속도 고정(SPEED).
- **값 바꾸기 (12-11):** 대시보드 '장애물 회피 설정' 카드 → 저장 → `~/rb/avoid.conf` (`DIST SPEED A1 T1 A2 T2 S A3 T3 A4 T4`, 한 줄에 하나). decision(`-P`)이 1초마다 파일을 보고 회피 중이 아니면 바로 적용하고 `decision.log` 에 `장애물 회피 설정 (...)` 한 줄을 남김 (주행 기록에서 그때 쓴 값 확인용). 켤 때 값은 `logs/runNN/avoid.conf.start`. 파일이 없으면 run_track 이 `AVOID AVSPEED AVANGLE AVTURN AVSTRAIGHT` 기본값으로 만듦. 회피 자체를 끄는 건 여전히 `AVOID=0` (켤 때).
- **조향 계산:** 자이로가 없어 "T 동안 A 도" 가 되게 조향 = 각도 / (1.5 × 속도 × 시간초). 1.5 는 실제 90도 코너 하나의 속도×|조향|×시간 합(55~60, run57·58·60). 왼쪽·오른쪽 같은 계산 (예전 오른쪽 1.1배 보정은 run71 뒤 없앰: TRIM 이 이미 좌우를 맞춰서, 보정하면 덜 돌아옴). 속도 70, 55도, 1초 → 0.52. 1.0 넘으면 1.0 에 막혀 그 각도까지 못 꺾음 (대시보드에 '최대!' 표시).
- **오른쪽 꺾기 세기 `RK` (12-12 run111):** 같은 조향이면 오른쪽 꺾기가 1.5배 넘게 돎 (TRIM 으로 오른쪽 바퀴가 0.9배라 오른쪽으로 꺾을 때 안쪽 바퀴가 거의 멈추는 탓으로 보임) → 오른쪽 단계(②④) 조향 = 계산값 x RK/100. 대시보드 회피 카드 맨 아래 칸. 최종 85. 주의: 시간을 늘리면 같은 각도를 더 약한 조향으로 나눠 꺾는 것이라 더 옆으로 가지 않음, 조향 0.3 아래면 거의 안 꺾임(run113) → 옆으로 더 가려면 각도를 올릴 것.
- **안전:** 동작 중엔 lane 의 valid 를 안 봄(비스듬하면 차선이 안 보이는 게 정상), lane 메시지가 끊기면 정지. `obstacle_mission` 정지(`STOPCM` 12cm)는 그대로 — 정지 동안은 시간을 세지 않고, 해제되면 그 단계 남은 시간부터.
- **폐기한 것 (12-11):** ① 차선 추종으로 차로 바꾸기(run61~63: 얕게 넘어가 노란선에 걸친 채 지나감) ② 65도 꺾고 노란선 위치로 넘었는지 판단하는 판. 관련 lane_mission 코드(차로 바꾸기 제한, 노란선 위치·옆 물체 flags, `rb_lane_req_t` 확장)는 지움. 상태 이름 `AVOID_*` 만 남김.
- **재생 시험:** `AVOID=30 AVCONF=$HOME/rb/avoid.conf sh ~/rb/replay_run.sh 녹화 결과폴더` → 가짜 초음파(10~100cm, 10초 주기)로 동작이 돎 (`AVCONF` 없으면 기본 55도 1초). 녹화가 짧으면 30cm 구간이 안 올 수 있음 → `AVOID=45` 로 보거나 camera `-l`(반복) 로 길게.
- **트랙에서 볼 것:** 실제 꺾인 각도(A), 옆으로 비켜 난 거리(T), 복귀 때 상자 침(S), 피하기 시작 거리(DIST) → 대시보드에서 바로 고쳐 다시 시험. 조정표는 [TRACK_RUN.md §4](docs/TRACK_RUN.md). 회피를 끄려면 `AVOID=0` (예전처럼 정지).
- 코너 근처 장애물은 시험한 적 없음 → 직선에서만 회피 시작하게 해 둠.

### 버전2 (git 태그 `v2`, 2026-12-12) — 최종
- **v2 = 속도 120 코너 + 장애물 회피 최종.** 검증 주행 run117 (7바퀴, 회피 7번, 정지 없음). 실행 파일 md5 는 파이 `~/rb/v2/VERSION.txt` (lane_mission 94607bbb05a1, decision 524ae350eb62).
- **v2 때 값:** 대시보드 속도 **120**, '장애물' 켬. `avoid.conf` · `lane.conf` · `camera.conf` 는 [tools/track/v2/](tools/track/v2/) 와 같음 (§0). 나머지는 `run_track.sh` 기본값.
- **파이에서 바로 되돌리기:** 자율주행을 끈 뒤 `sh ~/rb/v2/restore.sh` → 실행 파일 7개·스크립트·설정 3개·대시보드를 v2 것으로 (대시보드는 다시 켬, 브라우저 새로고침), 대시보드 속도 칸 120. 덮기 전 파일은 `~/rb/before_v2_restore/`. (스크립트 원본: [tools/track/restore_v2.sh](tools/track/restore_v2.sh))
- **새 파이/코드에서 다시 만들 때 (PC):** `git switch -c from-v2 v2` → 7개 + 대시보드 빌드 → §4-6 처럼 올림 → `tools/track/v2/*.conf` 를 `~/rb/` 에 복사 → 대시보드 다시 켜기.

### 버전1 (git 태그 `v1`, 2026-12-11) — 언제든 여기로 되돌리기
- **v1 = 커밋 a94fdfb**: 코너 확정(SPEED 85 기준) + 장애물 회피 시간 동작 + 대시보드 회피 설정 카드. 이 뒤로 속도 120 시험 시작.
- **v1 때 값 (대시보드·설정 파일):** 대시보드 속도 **85**, 회피 설정 **시작 30cm · 회피 속도 70 · ①②④⑤ 모두 55도 1000ms · ③ 직진 0**, 카메라 125/82 (`camera.conf`), 나머지는 v1 의 `run_track.sh` 기본값 (`KP 1.0 KH 0.8 KD 0.05 KI 0.3 KS 0.4 LOOKE 0.65 LOOKF 0.40 HDZ 0.25 CDELAY 150 SMAX 0.5 TRIM 1.0,0.9`).
  → **실행 파일을 새로 올리지 않고 대시보드 값만 바꿨다면, 위 값으로 대시보드에서 되돌리면 v1 그대로.**
- **코너 설정 파일 `~/rb/lane.conf` (v1 뒤에 생김):** 대시보드 '코너 주행 설정' 카드가 씀. 'v1 값 넣기' 버튼 = 150 / 0.4 / 0.40 / 0.5 / 85(코너 속도, 85 이하 속도에선 효과 없음). restore.sh 는 이 파일을 치움.
- **파이에서 바로 되돌리기:** 파이 `~/rb/v1/` 에 v1 실행 파일 7개·스크립트·`camera.conf`·`avoid.conf`·대시보드가 복사돼 있음 (12-11, git v1 빌드와 같은 것 확인). 자율주행을 끈 뒤 `sh ~/rb/v1/restore.sh` → 대시보드 속도 칸 85. 덮기 전 파일은 `~/rb/before_v1_restore/`. (스크립트 원본: [tools/track/restore_v1.sh](tools/track/restore_v1.sh))
- **코드까지 되돌릴 때 (PC):** `git fetch --tags && git switch -c from-v1 v1` (또는 보기만: `git checkout v1`) → 7개 + 대시보드 빌드 → §4-6 처럼 파이에 올림 (올리기 전 `.bak_*` 백업).
  대시보드: `make -C dashboard` → `dashboard/aarch64/o-le-g/raspbot_dash_g` 를 `~/dashboard/raspbot_dash` 로 (v1·v2 태그 때는 `make -C dashboard CC="qcc -Vgcc_ntoaarch64le"` → `dashboard/raspbot_dash`), `dashboard.html` 덮고 모니터 모드 다시 띄우기 ([dashboard/README.md](dashboard/README.md)).

### 다음 할 일 (우선순위)
1. ~~장애물 회피 트랙 시험~~ · ~~한 바퀴 + 장애물 전체 시험~~ — 12-12 끝 (v2, run117).
3. `feature/integration` → `main` PR (규격 v2 합의 포함, [PROGRESS.md](docs/PROGRESS.md) 참고).
4. 제출물: 새 PC 에서 zip 빌드 확인, 보고서(구조도 `docs/architecture.svg`), 시연 영상.

## 7. 꼭 지킬 것 (안전·보안)

- **차가 움직이는 명령(출발, `rbctl drive`, run_track 후 start)은 사람이 차 옆에 있을 때만.** 연결이 끊겨도 차는 계속 달립니다. 정지: `./rbctl_g stop` → 차 들기 → `./stop_track.sh`.
- 에이전트는 **바퀴를 돌리는 명령을 스스로 실행하지 말 것.** 재생 시험(`replay_run.sh`)은 `control_service -n`(모터 안 씀)이라 괜찮음.
- 파이 재부팅은 `sudo shutdown`. **`sudo shutdown -b` 는 전원을 끔**(다시 켜려면 사람이 전원 재투입).
- **Wi-Fi 비밀번호는 절대 커밋·출력하지 말 것** (팀 단톡방에만 있음). 커밋 전 `git grep -n 'psk='` 로 비밀번호가 들어간 파일이 없는지 확인.
  - Wi-Fi 설정 파일은 직접 고치지 말고 `sh ~/rb/wifi_fix.sh "이름" 비번 [우선순위]` 만 사용 (시계 배터리가 없어 직접 고치면 부팅 때 덮어써짐).
  - `wpa_supplicant` 를 죽이면 무선이 끊겨 원격 정지가 불가능해짐 → 사람에게 먼저 물어볼 것.
- 수동 조작 대시보드(`raspbot_dash`, `-M` 없이)와 자율주행은 동시에 실행 금지 (`run_track.sh` 가 막음).
- 파이에 올리기 전에 항상 `.bak_runNN` 백업. 결과가 나빠지면 바로 되돌릴 수 있게.
- 커밋·푸시는 사람이 요청할 때만. 큰 영상·주행 기록은 `replay_results/`(git 제외)에.

## 8. 에이전트용 팁

- **장애물 회피 시험 전 `settings.txt` 의 `OBS=1` 확인.** 대시보드 '장애물' 칸이 꺼져 있으면(OBS=0) decision 이 `-O` 로 떠서 회피도 같이 꺼짐 (12-12 run101~108 이 그랬음).
- 질문을 받으면 먼저 `settings.txt` 로 그 주행의 실제 설정(특히 SPEED, SMAX, CDELAY, TILT/PAN)부터 확인. 대시보드 속도 칸 값이 바뀌어 있었던 적이 여러 번 있음.
- 탑뷰 영상이 있으면 그걸 먼저 보고(사람이 말하는 "선을 밟는다/이탈한다"는 위치 확인), 차 카메라 프레임·lane.csv 로 원인을 찾을 것.
- `lane.csv` 열: `frame, t_ms, mode, valid, est, pairs, ypts, wpts, n, e, head, steer, speed, conf, proc_ms, floor, lane, y0..y23, w0..w23, c0..c23` (자세히는 tools/replay/README.md).
- 한 번에 여러 값을 바꾸면 무엇이 효과였는지 알 수 없음 — 이전 수정(run36)이 그래서 실패해 되돌렸음.
- 사람(팀원)은 코드보다 "무엇이 보였고 무엇을 바꿨는지"를 원함. 짧게, 근거(시각·값)와 함께.
