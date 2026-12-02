#!/bin/sh
# 자율주행 프로세스 전부 끄기. 모터는 control_service 가 끝나면서 정지 명령을 보낸다.
cd "$(dirname "$0")" || exit 1
./rbctl_g stop 2>/dev/null
for p in lane_mission_g obstacle_mission_g decision_service_g camera_service_g sensor_service_g; do
    slay -f $p 2>/dev/null
done
slay -s SIGTERM -f control_service_g 2>/dev/null    # SIGTERM -> 정지 전송 후 종료
sleep 1
if pidin -F "%N" | grep -q "_service_g\|_mission_g"; then
    echo "!! 아직 남은 프로세스:"; pidin -F "%N" | grep "_service_g\|_mission_g"
else
    echo "전부 종료됨. 기록: ~/rb/logs/latest"
fi
