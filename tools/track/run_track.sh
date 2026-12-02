#!/bin/sh
# 트랙 주행: 자율주행 프로세스 6개를 한 번에 켠다 (파이에서 실행).
#   cd ~/rb && ./run_track.sh            <- 켜기 (차는 아직 안 움직임, IDLE)
#   ./rbctl_g start                       <- 출발
#   ./rbctl_g stop                        <- 정지 (IDLE)
#   ./stop_track.sh                       <- 전부 끄기
#
# 설정은 실행할 때 앞에 붙여서 바꾼다. 예)  SPEED=60 LINES=3 ./run_track.sh
#   SPEED   기본 속도 0~255                  (기본 70)
#   KP KH KD KS  조향 계수                   (기본 1.0 0.6 0.05 0.5)
#   LINES   도착으로 볼 정지선 수, 0=멈추지 않고 계속 주행 (기본 0: 대회에서 정지선 정지 불필요)
#   MINRUN  최소 주행 시간(초)               (기본 20)
#   OBS     1=장애물 판단 켬, 0=끔(차선만 시험) (기본 1)
#   STOPCM RELCM  장애물 정지/해제 거리(cm)   (기본 25 35)
#   MINPWM  모터 최소 출력(데드존 보정)       (기본 0)
#   TRIM    좌우 쏠림 보정 "L,R"             (기본 1.0,1.0)
#   FLOOR   트랙 바닥 최대 밝기              (기본 150)
#   LANE    outer | inner                  (기본 outer)

cd "$(dirname "$0")" || exit 1

SPEED=${SPEED:-70}; KP=${KP:-1.0}; KH=${KH:-0.6}; KD=${KD:-0.05}; KS=${KS:-0.5}
LINES=${LINES:-0}; MINRUN=${MINRUN:-20}; OBS=${OBS:-1}; STOPCM=${STOPCM:-25}; RELCM=${RELCM:-35}
MINPWM=${MINPWM:-0}; TRIM=${TRIM:-1.0,1.0}; FLOOR=${FLOOR:-150}; LANE=${LANE:-outer}

# 수동 조작 대시보드(내 것 / A 의 dashboard-vision)와 동시에 돌리면 모터·GPIO 가 충돌함.
# 모니터 모드 대시보드(raspbot_dash -M)는 하드웨어를 안 쓰므로 함께 실행해도 됨.
if pidin -F "%N %A" | awk '$1 == "raspbot_dash" && !/ -M/ { found = 1 } END { exit !found }'; then
    echo "!! 수동 조작 대시보드(raspbot_dash)가 실행 중입니다. 먼저 끄세요:  slay -f raspbot_dash"
    echo "   (모니터 모드로 켜면 같이 쓸 수 있음:  cd ~/dashboard && ./raspbot_dash -M)"
    exit 1
fi
if pidin -F "%N" | grep -q "_service_g\|_mission_g"; then
    echo "!! 이미 실행 중입니다. 먼저 ./stop_track.sh"
    exit 1
fi

# 파이에 시계 배터리가 없어 날짜가 맞지 않으므로 순서 번호로 폴더를 만든다 (run01, run02, ...)
mkdir -p logs
N=$(ls -d logs/run* 2>/dev/null | wc -l)
RUN=run$(printf %02d $((N + 1)))
LOG=logs/$RUN
mkdir -p "$LOG"
echo "== 설정: SPEED=$SPEED KP=$KP KH=$KH KD=$KD KS=$KS LINES=$LINES MINRUN=$MINRUN OBS=$OBS STOP/REL=$STOPCM/$RELCM MINPWM=$MINPWM TRIM=$TRIM LANE=$LANE"
echo "== 기록 폴더: ~/rb/$LOG"
echo "SPEED=$SPEED KP=$KP KH=$KH KD=$KD KS=$KS LINES=$LINES MINRUN=$MINRUN OBS=$OBS STOPCM=$STOPCM RELCM=$RELCM MINPWM=$MINPWM TRIM=$TRIM FLOOR=$FLOOR LANE=$LANE" > "$LOG/settings.txt"
rm -f logs/latest; ln -s "$RUN" logs/latest 2>/dev/null

DEC_OPT="-L $LINES -T $MINRUN"
[ "$OBS" = "0" ] && DEC_OPT="$DEC_OPT -O"

./control_service_g -m "$MINPWM" -t "$TRIM" > "$LOG/control.log" 2>&1 &
./sensor_service_g  > "$LOG/sensor.log" 2>&1 &
./camera_service_g  > "$LOG/camera.log" 2>&1 &
./decision_service_g $DEC_OPT > "$LOG/decision.log" 2>&1 &
sleep 2
if [ "$OBS" != "0" ]; then
    ./obstacle_mission_g -s "$STOPCM" -r "$RELCM" > "$LOG/obstacle.log" 2>&1 &
fi
./lane_mission_g -s "$SPEED" -p "$KP" -k "$KH" -d "$KD" -g "$KS" -F "$FLOOR" -T "$LANE" -l "$LOG/lane.csv" > "$LOG/lane.log" 2>&1 &
sleep 2

echo "== 상태 (IDLE 이면 정상. 차는 아직 안 움직임)"
./rbctl_g status
./rbctl_g sensor
echo ""
echo "준비 끝. 차를 출발 정지선에 놓고:   ./rbctl_g start     (멈추기: ./rbctl_g stop)"
echo "상태 계속 보기: ./rbctl_g watch   /   전부 끄기: ./stop_track.sh"
