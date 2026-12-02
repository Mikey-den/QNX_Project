"""lane_mission CSV 를 녹화 MP4 의 모든 프레임에 그려 결과 영상을 만든다.

사용: python overlay_video.py lane.csv 녹화.mp4 결과.mp4 [시작초 끝초]

화면 표시
  노란 점 = 노란선 검출, 흰 원 = 흰선 검출, 초록 점 = 목표 경로
  하늘색 화살표 = 조향 방향/크기, 왼쪽 위 = 시간·모드·조향·속도
  모드 색: PAIR 초록 / EST 연두 / YELLOW 노랑 / WHITE 흰색 / HOLD 주황 / NONE 빨강(정지)
  오른쪽 위 = 차로 모드 (OUTER 바깥: 노란선 왼쪽 / INNER 안쪽: 노란선 오른쪽), CSV 에 lane 열이 있을 때
"""
import csv, math, sys
import cv2

csv_path, video, out = sys.argv[1], sys.argv[2], sys.argv[3]
t_from = float(sys.argv[4]) if len(sys.argv) > 4 else 0.0
t_to = float(sys.argv[5]) if len(sys.argv) > 5 else 1e9

rows = {int(r["frame"]): r for r in csv.DictReader(open(csv_path, encoding="utf-8"))}
first = min(rows)
t0 = float(rows[first]["t_ms"])
W, H = 640, 360
BAR = 34
band_y = [(H * (24 - b - 1) // 24 + H * (24 - b) // 24 - 1) * 0.5 for b in range(24)]
MODE_COLOR = {"PAIR": (0, 200, 0), "EST": (120, 230, 120), "YELLOW": (0, 220, 255),
              "WHITE": (255, 255, 255), "HOLD": (0, 140, 255), "NONE": (0, 0, 230)}

cap = cv2.VideoCapture(video)
fps = cap.get(cv2.CAP_PROP_FPS) or 15
writer = None
for fourcc in ("avc1", "mp4v"):
    writer = cv2.VideoWriter(out, cv2.VideoWriter_fourcc(*fourcc), fps, (W, H + BAR))
    if writer.isOpened():
        print("코덱", fourcc)
        break

def num(r, k):
    v = r.get(k, "")
    return float(v) if v not in ("", None) else math.nan

n = written = 0
while True:
    ok, img = cap.read()
    if not ok:
        break
    r = rows.get(n)
    n += 1
    if r is None:
        continue
    t = (float(r["t_ms"]) - t0) / 1000
    if t < t_from or t > t_to:
        continue
    img = cv2.resize(img, (W, H))
    for b in range(24):
        y = int(band_y[b])
        yx, wx, cx = num(r, f"y{b}"), num(r, f"w{b}"), num(r, f"c{b}")
        if not math.isnan(yx):
            cv2.circle(img, (int(yx), y), 4, (0, 220, 255), -1)
        if not math.isnan(wx):
            cv2.circle(img, (int(wx), y), 5, (255, 255, 255), 2)
        if not math.isnan(cx) and r["mode"] != "NONE":
            cv2.circle(img, (int(cx), y), 4, (0, 255, 0), -1)
    st = float(r["steer"])
    mode = r["mode"]
    if mode != "NONE":
        cv2.arrowedLine(img, (W // 2, H - 10), (int(W // 2 + st * 130), H - 80), (255, 200, 0), 4, tipLength=0.3)
    canvas = cv2.copyMakeBorder(img, BAR, 0, 0, 0, cv2.BORDER_CONSTANT, value=(20, 20, 20))
    cv2.rectangle(canvas, (0, 0), (110, BAR), MODE_COLOR.get(mode, (128, 128, 128)), -1)
    cv2.putText(canvas, mode, (8, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 0), 2)
    label = "STOP" if mode == "NONE" else f"steer {st:+.2f}  speed {int(r['speed']):3d}"
    cv2.putText(canvas, f"{t:5.1f}s  {label}", (120, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (255, 255, 255), 1)
    lane = r.get("lane")
    if lane:   # 차로 모드: OUTER(노란선 왼쪽) 파랑 / INNER(노란선 오른쪽) 보라
        col = (200, 120, 30) if lane == "OUTER" else (180, 60, 160)
        cv2.rectangle(canvas, (W - 112, 4), (W - 4, BAR - 4), col, -1)
        cv2.putText(canvas, lane, (W - 102, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (255, 255, 255), 2)
    writer.write(canvas)
    written += 1

writer.release()
print(f"저장: {out} ({written}프레임, {written / fps:.1f}초)")
