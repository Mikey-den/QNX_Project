"""lane_mission CSV 를 녹화 MP4 위에 그려 확인용 모음 이미지를 만든다.
사용: python overlay.py lane.csv video.mp4 out.jpg 초1 초2 ...
노란 점 = 노란선 검출, 흰 점 = 흰선 검출, 초록 = 목표 경로(c), 하늘색 = 조향 방향
"""
import csv, math, sys
import cv2
import numpy as np

csv_path, video, out = sys.argv[1], sys.argv[2], sys.argv[3]
times = [float(t) for t in sys.argv[4:]]
rows = list(csv.DictReader(open(csv_path, encoding="utf-8")))
t0 = float(rows[0]["t_ms"])
cap = cv2.VideoCapture(video)
W, H = 640, 360
band_y = [(H * (24 - b - 1) // 24 + H * (24 - b) // 24 - 1) * 0.5 for b in range(24)]

def val(r, k):
    v = r.get(k, "")
    return float(v) if v not in ("", None) else math.nan

tiles = []
for t in times:
    r = min(rows, key=lambda r: abs((float(r["t_ms"]) - t0) / 1000 - t))
    fn = int(r["frame"])
    cap.set(cv2.CAP_PROP_POS_FRAMES, fn)
    ok, img = cap.read()
    if not ok:
        continue
    img = cv2.resize(img, (W, H))
    for y in (H * 0.45, H * 0.85):
        cv2.line(img, (0, int(y)), (W, int(y)), (90, 90, 90), 1)
    for b in range(24):
        y = int(band_y[b])
        for key, col, rad in (("y", (0, 220, 255), 4), ("w", (255, 255, 255), 4), ("c", (0, 255, 0), 3)):
            x = val(r, f"{key}{b}")
            if not math.isnan(x):
                cv2.circle(img, (int(x), y), rad, col, -1 if key != "w" else 1)
    st = float(r["steer"])
    cx, cy = W // 2, H - 15
    cv2.arrowedLine(img, (cx, cy), (int(cx + st * 120), cy - 60), (255, 200, 0), 3, tipLength=0.3)
    cv2.rectangle(img, (0, 0), (W, 26), (0, 0, 0), -1)
    cv2.putText(img, f"{t:5.1f}s #{fn} {r['mode']:6s} steer={st:+.2f} sp={r['speed']} e={float(r['e']):+.2f}",
                (5, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 1)
    tiles.append(img)

cols = 3
while len(tiles) % cols:
    tiles.append(np.zeros_like(tiles[0]))
grid = np.vstack([np.hstack(tiles[i:i + cols]) for i in range(0, len(tiles), cols)])
cv2.imwrite(out, grid, [cv2.IMWRITE_JPEG_QUALITY, 85])
print("saved", out, grid.shape)
