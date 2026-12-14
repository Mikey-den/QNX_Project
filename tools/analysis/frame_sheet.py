"""차에 달린 카메라가 저장한 주행 프레임(logs/runNN/frames)을 lane.csv 시각 기준으로 뽑아 타일로 만든다.

사용: python frame_sheet.py 기록폴더 시작초 끝초 몇장마다 out.jpg
  예) python frame_sheet.py replay_results/track_1207/run41 20 24 2 s.jpg
- 시각은 lane.csv 의 t_ms (프로그램 시작 기준, 출발 버튼 기준 아님).
- 각 타일에 "시각 모드 조향" 을 적는다. 모드: PAIR(양쪽 선) EST YELLOW WHITE(한쪽 선) HOLD NONE(정지)
- 프레임은 초당 10장 저장이라 lane.csv 의 모든 행에 그림이 있지는 않다.
"""
import csv
import os
import sys
import cv2
import numpy as np

d = sys.argv[1]
t0, t1, step = float(sys.argv[2]), float(sys.argv[3]), int(sys.argv[4])
out = sys.argv[5]
tiles = []
for r in csv.DictReader(open(os.path.join(d, "lane.csv"), encoding="utf-8")):
    t = float(r["t_ms"]) / 1000
    if t < t0 or t > t1:
        continue
    p = os.path.join(d, "frames", f"{int(r['frame']):06d}.jpg")
    if os.path.exists(p):
        tiles.append((t, r, p))
tiles = tiles[::step]
if not tiles:
    sys.exit("해당 구간에 저장 프레임 없음")
ims = []
for t, r, p in tiles:
    im = cv2.resize(cv2.imread(p), (320, 240))
    cv2.putText(im, f"{t:.1f} {r['mode']} st{float(r['steer']):+.2f}", (4, 18), 0, 0.55, (0, 0, 255), 2)
    ims.append(im)
while len(ims) % 4:
    ims.append(np.zeros_like(ims[0]))
cv2.imwrite(out, np.vstack([np.hstack(ims[i:i + 4]) for i in range(0, len(ims), 4)]))
print(out, len(tiles))
