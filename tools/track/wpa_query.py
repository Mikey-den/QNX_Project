"""wpa_cli 가 없는 QNX 이미지에서 wpa_supplicant 에 상태를 묻는 도구 (파이에서 root 로 실행)

    sudo python3 wpa_query.py                 # STATUS, LIST_NETWORKS, 보이는 Wi-Fi(SCAN_RESULTS)
    sudo python3 wpa_query.py RECONNECT       # 그 외 명령을 그대로 보냄 (예: SCAN, RECONFIGURE)

wpa_supplicant 제어 소켓(/var/run/wpa_supplicant/<인터페이스>)에 직접 명령을 보낸다.
LIST_NETWORKS 는 비밀번호를 보여 주지 않는다.
"""
import os
import socket
import sys

IFACE = "bcm0"
CTRL = f"/var/run/wpa_supplicant/{IFACE}"


def ask(cmd, timeout=5.0):
    me = f"/tmp/wpa_query_{os.getpid()}"
    s = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
    try:
        s.bind(me)
        s.settimeout(timeout)
        s.connect(CTRL)
        s.send(cmd.encode())
        return s.recv(65536).decode(errors="replace")
    finally:
        s.close()
        try:
            os.unlink(me)
        except OSError:
            pass


if len(sys.argv) > 1:
    print(ask(" ".join(sys.argv[1:])))
else:
    for c in ("STATUS", "LIST_NETWORKS"):
        print(f"== {c}\n{ask(c)}")
    res = ask("SCAN_RESULTS").splitlines()
    print(f"== SCAN_RESULTS: {max(0, len(res) - 1)}개 (2.4GHz 이고 이름 있는 것 위주 20개)")
    rows = [r.split("\t") for r in res[1:]]
    rows = [r for r in rows if len(r) >= 5]
    rows.sort(key=lambda r: int(r[2]) if r[2].lstrip("-").isdigit() else 0, reverse=True)
    for r in rows[:20]:
        bssid, freq, sig, flags, ssid = r[0], r[1], r[2], r[3], r[4]
        print(f"  {ssid or '(숨김)':24s} {freq}MHz {sig}dBm {flags}")
    hits = [r for r in rows if r[4].lower() == "asdf"]
    print("== Asdf 보임:", [(r[4], r[1], r[2], r[3]) for r in hits] or "안 보임")
