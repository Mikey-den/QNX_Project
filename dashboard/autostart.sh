#!/bin/sh
# 파이 부팅 때 대시보드를 모니터 모드(-M)로 자동 실행 (team10)
#
#   /system/etc/startup/post_startup.sh 끝에서 root 로 호출된다 (설치: tools/track/install_autostart.sh 참고).
#   대시보드는 qnxuser 계정으로 실행한다 (sudo -u: gpio/i2c/sensor 그룹 권한 유지 -> 켜기 버튼으로 띄우는
#   자율주행 프로세스도 하드웨어를 쓸 수 있음).
#
#   자동 실행 끄기: 이 파일의 실행 권한을 빼면 된다   chmod -x ~/dashboard/autostart.sh
#   로그: /tmp/raspbot_dash.log

DIR=/data/home/qnxuser/dashboard
[ -x "$DIR/raspbot_dash" ] || exit 0

# 네트워크·센서 서비스가 자리 잡을 시간을 잠깐 준다
sleep 5

# 이미 떠 있으면 (수동 실행 등) 또 켜지 않음
if pidin -F "%N" | grep -q "^raspbot_dash"; then
    exit 0
fi

cd "$DIR" || exit 0
sudo -u qnxuser -H sh -c "cd $DIR && ./raspbot_dash -M -R /data/home/qnxuser/rb > /tmp/raspbot_dash.log 2>&1 &"
exit 0
