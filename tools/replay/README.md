# 녹화 재생 시험 (트랙 없이 전체 파이프라인 확인)

트랙에 가지 않고도, A가 녹화한 트랙 영상을 **실제 카메라 대신** 흘려서 차선 인식 → 조향 → 판단 → 모터 명령까지 확인합니다. 모터는 dry-run(`-n`)이라 바퀴가 돌지 않습니다.

## 1. 파이에서 재생

```bash
cd ~/rb      # 바이너리(*_g)를 복사해 둔 곳
REC=/data/home/qnxuser/camera_validation_20261127/outer_angle_pan130_tilt82_20261202_115349.nv12seq
./control_service_g -n -C &          # 모터 안 씀, 서보 안 건드림
./decision_service_g -O -a -L 0 &    # 장애물 끔(-O), 바로 주행(-a), 도착 판단 끔(-L 0)
./sensor_service_g -f &              # 가짜 센서
./camera_service_g -p $REC &         # 녹화 재생 (lane 이 구독할 때까지 기다렸다가 시작)
./lane_mission_g -s 100 -l /tmp/lane.csv &
# 재생이 끝나면 (camera_service 가 스스로 종료) lane 을 SIGTERM 으로 끝내야 CSV 가 끝까지 저장됨
slay -s SIGTERM -f lane_mission_g
slay -f decision_service_g sensor_service_g control_service_g
```

- 바깥·안쪽 차로가 섞인 녹화는 `lane_mission_g -T auto ...` (노란선 위치로 차로 모드 자동 전환, 시험용)
- 장애물까지 같이 보려면 `decision_service_g -a -L 0`(`-O` 빼기) + `./obstacle_mission_g &`
- `camera_service -x 2`: 2배속(단, 시간 관련 판단도 빨라짐), `-l`: 반복 재생
- 재생 중 `./rbctl_g watch` 로 상태 확인

## 1-B. 트랙 주행 영상을 다시 재생 (12-07 추가)

트랙에서 저장한 프레임(`~/rb/logs/runNN/frames`)으로 같은 장면을 고친 코드로 다시 돌려 볼 수 있습니다.

```bash
python tools/replay/frames_to_nv12seq.py logs/run07/lane.csv logs/run07/frames run07.nv12seq 0 36   # PC
# 파이로 복사한 뒤, 위 1번 순서에서 camera_service 만 이렇게 (저장 프레임은 이미 바로 선 영상이라 -R)
./camera_service_g -p run07.nv12seq -R &
```

고친 빌드와 현재 빌드를 같은 장면으로 비교하는 스크립트 (파이 `~/rb` 에 복사해 두고):

```bash
sh ~/rb/replay_run.sh /tmp/run41c.nv12seq /tmp/old lane_mission_g            # 현재 빌드
sh ~/rb/replay_run.sh /tmp/run41c.nv12seq /tmp/new lane_mission_g.test "-x 0.6"   # 고친 빌드 + 옵션 덮어쓰기
```

- lane 옵션은 `run_track.sh` 기본값과 같게 들어가 있음. 전체 작업 순서는 [AGENTS.md §4](../../AGENTS.md).
- 결과 비교: `python tools/analysis/corner_table.py new.csv 20 24`

## 2. PC에서 결과 보기

CSV(`/tmp/lane.csv`)를 PC로 복사한 뒤:

```bash
python tools/replay/summarize.py lane.csv                       # 구간별 모드 비율, 처리시간, 1초별 조향
python tools/replay/overlay.py lane.csv 녹화.mp4 out.jpg 3 7.5 17 28.5   # 지정한 초의 장면에 인식 결과 그리기
python tools/replay/overlay_video.py lane.csv 녹화.mp4 결과.mp4 [시작초 끝초]   # 모든 프레임에 그린 결과 영상
```

- 결과 영상 위쪽 막대: 모드(색) · 시간 · 조향 · 속도. 모드 색은 PAIR 초록 / EST 연두 / YELLOW 노랑 / WHITE 흰색 / HOLD 주황 / NONE 빨강(정지)
- 결과 영상·CSV 는 `replay_results/` 에 두면 git 에 올라가지 않음 (영상이 커서 .gitignore 처리)

- 녹화 MP4: `tools/lane_preview_prototype/validation/recordings/20261202/` (프레임 번호가 nv12seq 와 1:1)
- 그림: 노란 점 = 노란선, 흰 원 = 흰선, 초록 = 목표 경로, 하늘색 화살표 = 조향 방향
- `summarize.py` 의 구간(트랙 0~33초 등)은 바깥 트랙 녹화 기준이라 다른 녹화에서는 고쳐서 쓸 것
- OpenCV 필요: `pip install opencv-python`

## CSV 열

`frame, t_ms, mode, valid, est, pairs, ypts, wpts, n, e, head, steer, speed, conf, proc_ms, floor, lane, y0..y23, w0..w23, c0..c23`

- `lane`: 차로 모드 OUTER(노란선 왼쪽) / INNER(노란선 오른쪽) — 결과 영상 오른쪽 위에 표시
- 맨 뒤 `integ, motion`: 중앙 복귀 적분, 움직임 정도
- 장애물 회피 단계 재생 시험: `AVOID=40 sh ~/rb/replay_run.sh 녹화 결과폴더` (가짜 초음파로 decision 이 회피 시간 동작 ①~⑤ 를 돎, `결과폴더/decision.log`)

- `mode`: PAIR / EST / YELLOW / WHITE / HOLD / NONE
- `y*`/`w*`/`c*`: 띠별(0 = 화면 맨 아래) 노란선·흰선·목표 경로 x 좌표 (640×360 기준, 없으면 빈칸)
- `floor`: 화면 아래쪽 평균 밝기 (트랙 바닥 약 35~135)
