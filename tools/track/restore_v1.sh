#!/bin/sh
# 버전1(git 태그 v1, 2026-12-11)으로 되돌리기 - 파이에서:  sh ~/rb/v1/restore.sh
#   실행 파일 7개, run_track.sh, stop_track.sh, replay_run.sh, camera.conf, avoid.conf,
#   대시보드(raspbot_dash, dashboard.html)를 v1 때 것으로 덮어씀. 덮기 전 지금 것은 ~/rb/before_v1_restore/ 에 보관.
V1=$HOME/rb/v1
cd "$HOME/rb" || exit 1
if pidin -F "%N" | grep -q "_service_g\|_mission_g"; then
    echo "!! 자율주행이 켜져 있습니다. 먼저 ./stop_track.sh"
    exit 1
fi
KEEP=$HOME/rb/before_v1_restore
mkdir -p "$KEEP/dashboard"
for f in control_service_g decision_service_g sensor_service_g camera_service_g lane_mission_g obstacle_mission_g rbctl_g \
         run_track.sh stop_track.sh replay_run.sh camera.conf avoid.conf; do
    [ -f "$f" ] && cp "$f" "$KEEP/"
    cp "$V1/$f" "$f"
done
chmod +x *_g run_track.sh stop_track.sh
[ -f lane.conf ] && mv lane.conf "$KEEP/"      # v1 뒤에 생긴 코너 설정 파일 (v1 은 run_track 기본값)
cp ~/dashboard/raspbot_dash ~/dashboard/dashboard.html "$KEEP/dashboard/"
cp "$V1/dashboard/dashboard.html" ~/dashboard/dashboard.html
if ! cmp -s "$V1/dashboard/raspbot_dash" ~/dashboard/raspbot_dash; then
    slay -f raspbot_dash 2>/dev/null; sleep 1
    cp "$V1/dashboard/raspbot_dash" ~/dashboard/raspbot_dash && chmod +x ~/dashboard/raspbot_dash
    (cd ~/dashboard && nohup ./raspbot_dash -M -R "$HOME/rb" > /tmp/raspbot_dash.log 2>&1 < /dev/null &)
    echo "대시보드 다시 켬 (브라우저 새로고침)"
fi
echo "v1 으로 되돌림. 이전 것은 $KEEP"
