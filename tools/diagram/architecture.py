"""team10 QNX 자율주행 구조도 -> docs/architecture.png / .svg

사용: python tools/diagram/architecture.py   (저장소 루트에서)
구조가 바뀌면 이 파일의 글자/좌표를 고쳐 다시 생성한다.
"""
import os
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch

plt.rcParams["font.family"] = "Malgun Gothic"
plt.rcParams["axes.unicode_minus"] = False

INK, SUB = "#1f2430", "#5a6272"
C_FILL, C_EDGE = "#e8f0fe", "#3367d6"     # 팀원 C
A_FILL, A_EDGE = "#e6f4ea", "#1e8e3e"     # 팀원 A
B_FILL, B_EDGE = "#fef3e0", "#e37400"     # 팀원 B
T_FILL, T_EDGE = "#f1f3f4", "#80868b"     # 도구
D_FILL, D_EDGE = "#eceff1", "#607d8b"     # QNX 드라이버
H_FILL, H_EDGE = "#37474f", "#263238"     # 하드웨어
ARROW, CAMBLUE = "#3c4043", "#1a73e8"

fig, ax = plt.subplots(figsize=(19.2, 10.8), dpi=100)
ax.set_xlim(0, 192)
ax.set_ylim(0, 108)
ax.axis("off")
fig.patch.set_facecolor("white")


def box(x, y, w, h, fill, edge, lw=2.0, r=1.6, z=2):
    ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle=f"round,pad=0,rounding_size={r}",
                                fc=fill, ec=edge, lw=lw, zorder=z))


def text(x, y, s, size=10.5, color=INK, bold=False, ha="left", z=3):
    ax.text(x, y, s, fontsize=size, color=color, fontweight="bold" if bold else "normal",
            ha=ha, va="center", zorder=z)


def label(x, y, s, size=9.5):
    ax.text(x, y, s, fontsize=size, color=INK, ha="center", va="center", zorder=6,
            bbox=dict(boxstyle="round,pad=0.3", fc="white", ec="#dadce0", lw=0.8))


def proc(x, y, w, h, name, owner, lines, threads, fill, edge):
    box(x, y, w, h, fill, edge)
    text(x + 1.6, y + h - 2.6, name, 15, bold=True)
    ax.text(x + w - 1.6, y + h - 2.6, owner, fontsize=10.5, color="white", va="center", ha="right", zorder=4,
            bbox=dict(boxstyle="round,pad=0.25", fc=edge, ec="none"))
    for i, ln in enumerate(lines):
        text(x + 1.6, y + h - 6.6 - i * 3.4, ln)
    text(x + 1.6, y + 2.6, threads, 9.5, SUB)


def arrow(x1, y1, x2, y2, both=False, color=ARROW, ls="-", lw=2.0, z=5):
    ax.annotate("", xy=(x2, y2), xytext=(x1, y1), zorder=z,
                arrowprops=dict(arrowstyle="<|-|>" if both else "-|>", color=color, lw=lw, ls=ls,
                                shrinkA=0, shrinkB=0, mutation_scale=18))


# ---------------- 제목 / 범례 ----------------
text(3, 103.5, "team10 자율주행 — QNX 프로세스·IPC 구조", 24, bold=True)
text(3, 99.2, "QNX 8.0 · Raspberry Pi 5 · Yahboom Raspbot   |   프로세스 6개 (Momentics 프로젝트 1개 = 프로세스 1개)"
              "   |   스레드 정책 SCHED_RR, 숫자 = 우선순위", 11.5, SUB)
for i, (lab, f, e) in enumerate([("팀원 C · 기반·통합", C_FILL, C_EDGE), ("팀원 A · 차선", A_FILL, A_EDGE),
                                  ("팀원 B · 장애물", B_FILL, B_EDGE)]):
    box(128 + i * 21.5, 102.2, 3.2, 2.6, f, e, lw=1.5, r=0.6)
    text(128 + i * 21.5 + 4.2, 103.5, lab, 10)

# ---------------- 프로세스 ----------------
PW, PH = 36, 17
cam = (4, 66); sen = (4, 38)
lan = (60, 66); obs = (60, 38)
dec = (113, 50); ctl = (154, 50)
DW, CW = 31, 35

proc(*cam, PW, PH, "camera_service", "C", ["IMX708 → 640×360 RGB, 180° 회전"],
     "main 18 · sub 16 · (camapi 콜백)", C_FILL, C_EDGE)
proc(*sen, PW, PH, "sensor_service", "C", ["초음파 60ms (3회 중앙값)", "라인센서 4ch 10ms"],
     "us 28 · line 28 · main 24", C_FILL, C_EDGE)
proc(*lan, PW, PH, "lane_mission", "A", ["노랑·흰 차선 인식 → 중앙 경로", "→ 조향·속도 (한쪽 선도 추종)"],
     "main 20 (카메라 프레임마다)", A_FILL, A_EDGE)
proc(*obs, PW, PH, "obstacle_mission", "B", ["25cm 미만 정지", "35cm·0.8초 유지 후 해제"],
     "main 26 (20Hz)", B_FILL, B_EDGE)
proc(dec[0], dec[1], DW, 25, "decision_service", "C",
     ["정지 우선 판단", "데이터 만료 검사", "출발→주행→정지선 도착"],
     "loop 30 (50Hz) · stopline 30\nmain 25", C_FILL, C_EDGE)
proc(ctl[0], ctl[1], CW, 25, "control_service", "C",
     ["speed·steer → 좌우 바퀴", "300ms 명령 없으면 정지", "시작 시 서보 130°/82° 고정"],
     "watchdog 40 · i2c 35\nmain 30", C_FILL, C_EDGE)
text(124, 46.4, "주행 단계: IDLE → START → RUN ↔ STOP → FINISHED", 10, "#174ea6", bold=True)

# rbctl / 안전 규칙
box(113, 81, 31, 10, T_FILL, T_EDGE)
text(114.6, 87.8, "rbctl  (시험 도구)", 12, bold=True)
text(114.6, 83.9, "start · stop · status · watch · snap", 9.6, SUB)
box(149, 81, 40, 10, "#fce8e6", "#d93025", lw=1.6)
text(150.6, 88.4, "안전 규칙 (정지 우선)", 12, "#a50e0e", bold=True)
text(150.6, 85.4, "차선 200ms · 장애물 300ms 지나면 정지", 9.6)
text(150.6, 82.8, "control watchdog 300ms · MsgSend 100ms", 9.6)

# ---------------- 카메라 (위쪽) ----------------
box(4, 88, 17, 8, H_FILL, H_EDGE, lw=1.2)
text(12.5, 92, "IMX708 카메라\n(CAM/DISP0)", 10, "white", ha="center")
box(24, 88, 16, 8, D_FILL, D_EDGE, lw=1.6)
text(32, 93.4, "Sensor 서비스", 10.5, bold=True, ha="center")
text(32, 90.2, "Camera API", 9.5, SUB, ha="center")
arrow(21, 92, 24, 92, color=SUB, lw=1.4)
arrow(32, 88, 32, cam[1] + PH, color=CAMBLUE, ls="--", lw=1.8)
text(30.6, 85.4, "camapi 콜백\nNV12 2304×1296", 9, CAMBLUE, ha="right")

# ---------------- IPC 화살표 ----------------
arrow(cam[0] + PW, 76, lan[0], 76, color=CAMBLUE, lw=2.4)
label(50, 88.0, "공유메모리 /rb_camera_frame\n(seqlock) + 새 프레임 펄스")
ax.plot([50, 50], [85.4, 76.6], color=CAMBLUE, lw=1, ls=":", zorder=1)
arrow(obs[0], 47, sen[0] + PW, 47, both=True)
label(50, 51.6, "SENSOR_GET\n20Hz")
arrow(lan[0] + PW, 74, dec[0], 69)
label(104.5, 77.6, "LANE_REQ\n조향·속도")
arrow(obs[0] + PW, 45, dec[0], 56)
label(104.5, 50.6, "OBSTACLE_REQ\n정지·해제")
arrow(dec[0] + DW, 64, ctl[0], 64)
label(149, 70.5, "DRIVE_CMD\n50Hz")
ax.plot([149, 149], [68.2, 64.5], color=ARROW, lw=1, ls=":", zorder=1)
arrow(128.5, 81, 128.5, dec[1] + 25, color="#80868b", ls="--")
label(138, 78.0, "RUN_CTRL · STATUS", 9)
# decision -> sensor : 정지선 (아래로 돌아가는 꺾은선)
ax.plot([121, 121, 32], [dec[1], 31.5, 31.5], color=ARROW, lw=2.0, zorder=1)
arrow(32, 31.5, 32, sen[1], z=1)
label(78, 31.5, "SENSOR_GET 100Hz — 바닥 라인센서 4개가 모두 흰색 = 정지선 1개", 10)

# ---------------- QNX 드라이버 / 하드웨어 (아래쪽) ----------------
text(48, 21.5, "QNX 드라이버 (리소스 매니저)", 12, SUB, bold=True)
text(48, 7.0, "하드웨어", 12, SUB, bold=True)
for x, w, t1, t2, hw in [(4, PW, "rpi_gpio", "/dev/gpio/N  (in/out 쓰기, 0/1 읽기)", "초음파 GPIO23/24 · 라인센서 4ch"),
                         (154, CW, "I2C 드라이버 i2c-dwc", "/dev/i2c1  devctl(DCMD_I2C_SEND)",
                          "확장보드 MCU 0x16 → 모터 4 · 서보 2")]:
    box(x, 14, w, 8.5, D_FILL, D_EDGE, lw=1.6)
    text(x + 1.6, 19.6, t1, 11.5, bold=True)
    text(x + 1.6, 16.2, t2, 9.5, SUB)
    box(x, 2.5, w, 7, H_FILL, H_EDGE, lw=1.2)
    text(x + w / 2, 6.0, hw, 10.5, "white", ha="center")
    arrow(x + w / 2, 9.5, x + w / 2, 14, both=True, color=SUB, lw=1.4)
arrow(14, sen[1], 14, 22.5, both=True, color=SUB, ls="--", lw=1.6)
text(15.2, 27.0, "read/write", 9, SUB)
arrow(171.5, ctl[1], 171.5, 22.5)
label(171.5, 36, "I2C 전송\n(전용 스레드)")

os.makedirs("docs", exist_ok=True)
fig.savefig("docs/architecture.png", dpi=100, bbox_inches="tight", pad_inches=0.3)
fig.savefig("docs/architecture.svg", bbox_inches="tight", pad_inches=0.3)
print("saved docs/architecture.png, docs/architecture.svg")
