#!/bin/sh
# 트랙에서 저장한 주행 프레임을 고친 lane_mission 으로 다시 돌려 본다 (파이에서 실행, 모터 안 씀).
#
#   sh replay_run.sh 녹화.nv12seq 결과폴더 [lane 바이너리] ["추가 옵션"]
#   예) sh ~/rb/replay_run.sh /tmp/run41c.nv12seq /tmp/out_new lane_mission_g.test "-x 0.6"
#
# - 녹화.nv12seq 는 PC 에서 tools/replay/frames_to_nv12seq.py 로 만들어 올린 것 (저장 프레임이라 camera -R).
# - lane 옵션은 run_track.sh 기본값과 같게 두고, "추가 옵션"을 맨 뒤에 붙여 덮어쓴다 (getopt 는 뒤 값이 이김).
#   run_track.sh 기본값을 바꾸면 여기 LANE_OPT 도 같이 바꿀 것.
# - 결과: 결과폴더/lane.csv, lane.log, frames/ -> PC 로 가져와 tools/analysis/corner_table.py 로 비교.
# - 재생은 열린 루프(차가 실제로 움직이지 않음)라 "조향이 바뀌었는지"만 확인할 수 있다.
#   실제 주행에서만 생기는 색 잡음(가짜 노란 점 등)은 재현되지 않는다.
# - AVOID=40 sh replay_run.sh ... : 장애물 회피 단계 시험. 가짜 센서의 초음파(10~100cm 를 10초 주기로 오감)로
#   decision 이 회피 시간 동작(①~⑤)을 돈다 (결과폴더/decision.log). 재생이라 차가 실제로 움직이지는 않음.
# - 가끔 lane.csv 가 비어 나옴(카메라가 lane 구독 전에 끝남). 그러면 한 번 더 실행.

SEQ=$1; O=$2; B=${3:-lane_mission_g}; EXTRA=$4
[ -n "$SEQ" ] && [ -n "$O" ] || { echo "사용: sh replay_run.sh 녹화.nv12seq 결과폴더 [lane 바이너리] [\"추가 옵션\"]"; exit 1; }
cd "$(dirname "$0")" || exit 1
if pidin -F "%N" | grep -q "_service_g\|_mission_g"; then
    echo "!! 자율주행 프로세스가 실행 중입니다. 먼저 ./stop_track.sh"; exit 1
fi

LANE_OPT="-s 65 -p 1.0 -k 0.8 -i 0.3 -d 0.05 -g 0.4 -e 0.65 -a 0.40 -z 0.25 -c 150 -x 0.5 -C 85 -F 150 -T outer"

rm -rf "$O"; mkdir -p "$O"
./control_service_g -n -C > "$O/control.log" 2>&1 &       # -n: 모터 안 씀, -C: 서보 안 건드림
if [ -n "$AVOID" ]; then                                    # 회피 시험: 장애물 켬 + 회피
    ./decision_service_g -a -L 0 -V "$AVOID" -W 70 ${AVCONF:+-P "$AVCONF"} > "$O/decision.log" 2>&1 &   # AVCONF=~/rb/avoid.conf 면 단계 설정도
else
    ./decision_service_g -O -a -L 0 > "$O/decision.log" 2>&1 & # 장애물 끔, 바로 주행, 도착 판단 끔
fi
./sensor_service_g -f > "$O/sensor.log" 2>&1 &            # 가짜 센서
sleep 2
[ -n "$AVOID" ] && ./obstacle_mission_g -s 12 -r 20 > "$O/obstacle.log" 2>&1 &
./camera_service_g -p "$SEQ" -R > "$O/camera.log" 2>&1 &
./$B $LANE_OPT $EXTRA -l "$O/lane.csv" -r "$O/frames" -R 10 > "$O/lane.log" 2>&1 &

i=0
while pidin -F "%N" 2>/dev/null | grep -q camera_service_g && [ $i -lt 180 ]; do sleep 1; i=$((i + 1)); done
slay -s SIGTERM -f "$B"; sleep 1          # SIGTERM 이어야 lane.csv 가 끝까지 저장됨
slay -f decision_service_g sensor_service_g camera_service_g obstacle_mission_g 2>/dev/null
slay -s SIGTERM -f control_service_g; sleep 1

N=$(($(wc -l < "$O/lane.csv" 2>/dev/null || echo 1) - 1))
echo "== $B $EXTRA: ${i}초, ${N}프레임 -> $O"
[ "$N" -lt 2 ] && echo "!! 프레임이 거의 없음. 2초 뒤 한 번 더 실행해 보세요."
tail -2 "$O/lane.log"
