#!/bin/sh
# 부팅 시 대시보드(모니터 모드) 자동 실행 설치 - 파이에서 한 번만 실행: sh install_autostart.sh
#   /system/etc/startup/post_startup.sh 끝(마지막 "echo Process count" 앞)에 아래 블록을 넣는다.
#   원본은 post_startup.sh.bak-team10 으로 백업. 되돌리기: sudo cp ...bak-team10 post_startup.sh
F=/system/etc/startup/post_startup.sh
MARK="# team10: dashboard autostart"

if grep -q "$MARK" "$F"; then
    echo "이미 설치되어 있음 ($F)"
    exit 0
fi
[ -f "$F.bak-team10" ] || sudo cp "$F" "$F.bak-team10" || exit 1

TMP=/tmp/post_startup.team10.$$
awk -v mark="$MARK" '
    /^echo Process count/ && !done {
        print mark
        print "# 끄기: chmod -x /data/home/qnxuser/dashboard/autostart.sh"
        print "if [ -x /data/home/qnxuser/dashboard/autostart.sh ]; then"
        print "    /data/home/qnxuser/dashboard/autostart.sh &"
        print "fi"
        print ""
        done = 1
    }
    { print }
    END { if (!done) exit 1 }
' "$F" > "$TMP" || { echo "!! 넣을 위치(echo Process count)를 못 찾음 - 설치 안 함"; rm -f "$TMP"; exit 1; }

sh -n "$TMP" || { echo "!! 문법 오류 - 설치 안 함"; rm -f "$TMP"; exit 1; }
sudo cp "$TMP" "$F" && rm -f "$TMP" && echo "설치 완료: $F (백업 $F.bak-team10)"
