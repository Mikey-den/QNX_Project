#!/bin/sh
# 버전2(git 태그 v2, 2026-12-12 최종)로 되돌리기 - 파이에서:  sh ~/rb/v2/restore.sh
#   속도 120 코너 + 장애물 회피(③ 직진, 오른쪽 세기 RK) 최종 설정.
#   실행 파일 7개, run_track.sh, stop_track.sh, replay_run.sh, camera.conf, avoid.conf, lane.conf,
#   대시보드(raspbot_dash, dashboard.html)를 v2 때 것으로 덮어씀. 덮기 전 지금 것은 ~/rb/before_v2_restore/ 에 보관.
#   대시보드 속도 칸은 120 으로 (브라우저에 기억되는 값이라 이 스크립트가 못 바꿈).
V2=$HOME/rb/v2
cd "$HOME/rb" || exit 1
if pidin -F "%N" | grep -q "_service_g\|_mission_g"; then
    echo "!! 자율주행이 켜져 있습니다. 먼저 ./stop_track.sh"
    exit 1
fi
KEEP=$HOME/rb/before_v2_restore
mkdir -p "$KEEP/dashboard"
for f in control_service_g decision_service_g sensor_service_g camera_service_g lane_mission_g obstacle_mission_g rbctl_g \
         run_track.sh stop_track.sh replay_run.sh camera.conf avoid.conf lane.conf; do
    [ -f "$f" ] && cp "$f" "$KEEP/"
    cp "$V2/$f" "$f"
done
chmod +x *_g run_track.sh stop_track.sh
cp ~/dashboard/raspbot_dash ~/dashboard/dashboard.html "$KEEP/dashboard/"
cp "$V2/dashboard/dashboard.html" ~/dashboard/dashboard.html
if ! cmp -s "$V2/dashboard/raspbot_dash" ~/dashboard/raspbot_dash || ! cmp -s "$V2/avoid.conf" "$KEEP/avoid.conf"; then
    slay -f raspbot_dash 2>/dev/null; sleep 1        # 대시보드는 켤 때 avoid.conf 를 읽으므로 다시 켬
    cp "$V2/dashboard/raspbot_dash" ~/dashboard/raspbot_dash && chmod +x ~/dashboard/raspbot_dash
    (cd ~/dashboard && nohup ./raspbot_dash -M -R "$HOME/rb" > /tmp/raspbot_dash.log 2>&1 < /dev/null &)
    echo "대시보드 다시 켬 (브라우저 새로고침)"
fi
echo "v2 로 되돌림 (대시보드 속도 120). 이전 것은 $KEEP"
