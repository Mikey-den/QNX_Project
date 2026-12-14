#!/bin/sh
# 파이 Wi-Fi 를 핫스팟에 붙게 설정 (파이에서 실행)
#     sh wifi_fix.sh "핫스팟 이름" 비밀번호 [우선순위]
#   우선순위가 높은 핫스팟부터 연결 (기본 200). 같은 이름이 있으면 교체, 다른 핫스팟은 유지.
#   예) sh wifi_fix.sh Asdf 비번              (휴대폰, 200)
#       sh wifi_fix.sh "HSLIM 0287" 비번 300  (노트북, 켜져 있으면 이쪽 우선)
#
# ⚠️ 왜 이렇게 하나 (2026-12-02 확인)
#   부팅 때 /system/bin/copy_settings.sh 가 /boot/wpa_supplicant.conf(SD카드 예시 파일, 2026-09-02)가
#   /data/var/etc/settings/wpa_supplicant.conf 보다 "최신"이면 덮어쓴다.
#   파이에는 시계 배터리가 없어 매 부팅 1970년이므로, 파이에서 고친 파일은 날짜가 1970 -> 다음 부팅에 덮어써짐.
#   그래서 고친 뒤 파일 날짜를 미래(2030-01-01)로 지정해 둔다.
#
# 하는 일
#   1) 설정 파일에 이 이름/비밀번호 블록을 넣는다 (같은 이름이 있으면 교체). 다른 네트워크는 유지.
#      설정이 예시 파일로 덮어써져 있으면 wpa_supplicant.conf.bak-team10 (원래 설정)에서 먼저 복구.
#   2) 파일 날짜를 2030-01-01 로 -> 부팅 때 덮어쓰기 방지
#   3) dhcpcd: bcm0 은 핫스팟에서 주소를 자동으로 받고(DHCP), 못 받으면 192.168.138.2 (fallback)
#   4) wpa_supplicant 에 설정 다시 읽기 (RECONFIGURE)
# 비밀번호는 이 파일에 없다. 원본 백업: *.bak-team10
SSID="$1"; PSK="$2"; PRIO="${3:-200}"
[ -n "$SSID" ] && [ -n "$PSK" ] || { echo "사용법: sh wifi_fix.sh \"핫스팟 이름\" 비밀번호 [우선순위]"; exit 1; }
umask 077
DIR=$(dirname "$0")
W=/data/var/etc/settings/wpa_supplicant.conf

[ -f $W.bak-team10 ] || sudo cp -p $W $W.bak-team10
# 예시 파일로 덮어써졌으면 (네트워크 블록 1개뿐) 원래 설정으로 복구
if [ "$(sudo grep -c '^network=' $W)" -le 1 ] && [ "$(sudo grep -c '^network=' $W.bak-team10)" -gt 1 ]; then
    sudo cp $W.bak-team10 $W && echo "== 덮어써진 설정을 백업(원래 설정)에서 복구"
fi

# 같은 이름의 블록 제거 후 새로 추가 (다른 핫스팟은 그대로)
sudo cat $W | awk -v want="ssid=\"$SSID\"" '
    /^network=\{/ { inblk = 1; buf = $0 "\n"; same = 0; next }
    inblk { buf = buf $0 "\n"; t = $0; gsub(/^[ \t]+|[ \t]+$/, "", t); if (t == want) same = 1
            if ($0 ~ /^\}/) { inblk = 0; if (!same) printf "%s", buf } next }
    { print }' > /tmp/wpa.team10
printf 'network={\n    ssid="%s"\n    psk="%s"\n    key_mgmt=WPA-PSK\n    priority=%s\n}\n' "$SSID" "$PSK" "$PRIO" >> /tmp/wpa.team10
sudo cp /tmp/wpa.team10 $W; rm -f /tmp/wpa.team10
sudo chown root:root $W; sudo chmod 0640 $W
sudo touch -t 203001010000 $W
if [ /boot/wpa_supplicant.conf -nt $W ]; then echo "!! 날짜 지정 실패 - 다음 부팅에 덮어써질 수 있음"; else echo "== 날짜 2030-01-01 지정: 부팅 때 덮어쓰지 않음"; fi
echo "== 등록된 Wi-Fi: $(sudo grep 'ssid=' $W | tr -d ' ' | tr '\n' ' ')"

D=/system/etc/dhcpcd/dhcpcd.conf
if grep -q "profile static_bcm0" $D; then
    echo "== dhcpcd: 자동 주소(fallback) 이미 설정됨"
else
    [ -f $D.bak-team10 ] || sudo cp -p $D $D.bak-team10
    awk '
        /^interface bcm0/ { inb = 1; next }
        inb && /^static / { st = st $0 "\n"; next }
        inb && !/^static / { inb = 0 }
        { print }
        END {
            print ""
            print "# team10: 휴대폰 핫스팟은 주소 대역이 제각각이라 DHCP 로 받고, 못 받으면 예전 고정 주소 사용"
            print "profile static_bcm0"
            printf "%s", st
            print ""
            print "interface bcm0"
            print "fallback static_bcm0"
        }' $D > /tmp/dhcpcd.team10 && sudo cp /tmp/dhcpcd.team10 $D; rm -f /tmp/dhcpcd.team10
    echo "== dhcpcd: bcm0 자동 주소 + 192.168.138.2 대체 설정"
fi

if [ -f "$DIR/wpa_query.py" ]; then
    echo "== 설정 다시 읽기: $(sudo python3 "$DIR/wpa_query.py" RECONFIGURE)"
fi
