"""트랙 주행 때 저장한 프레임(frames/*.jpg)을 camera_service -p 로 재생할 수 있는 .nv12seq 로 바꾼다.

사용: python frames_to_nv12seq.py logs/run07/lane.csv logs/run07/frames run07.nv12seq [시작초 끝초]

- 프레임 시각은 lane.csv 의 t_ms (실제 주행 시각) 를 쓴다 -> 재생 속도가 실제와 같다.
- 저장 프레임은 이미 바로 선 영상이므로 파이에서 재생할 때 camera_service 에 -R (회전 안 함) 을 붙인다:
    ./camera_service_g -p run07.nv12seq -R
- 형식: "QNXNV12 <폭> <높이> <센서시각us> <번호>\\n" + NV12 (폭*높이*1.5 바이트)
"""
import csv, os, sys
import cv2
import numpy as np

csv_path, frames, out = sys.argv[1], sys.argv[2], sys.argv[3]
t_from = float(sys.argv[4]) if len(sys.argv) > 4 else 0.0
t_to = float(sys.argv[5]) if len(sys.argv) > 5 else 1e9

rows = {int(r["frame"]): r for r in csv.DictReader(open(csv_path, encoding="utf-8"))}
t0 = float(rows[min(rows)]["t_ms"])
names = sorted((int(f[:-4]), f) for f in os.listdir(frames) if f.endswith(".jpg"))
n = 0
with open(out, "wb") as f:
    for k, name in names:
        r = rows.get(k)
        if r is None:
            continue
        t = (float(r["t_ms"]) - t0) / 1000
        if t < t_from or t > t_to:
            continue
        img = cv2.imread(os.path.join(frames, name))
        if img is None:
            continue
        h, w = img.shape[:2]
        i420 = cv2.cvtColor(img, cv2.COLOR_BGR2YUV_I420).reshape(-1)
        y = i420[: w * h]
        u = i420[w * h: w * h + w * h // 4]
        v = i420[w * h + w * h // 4:]
        uv = np.empty(w * h // 2, dtype=np.uint8)
        uv[0::2], uv[1::2] = u, v
        f.write(f"QNXNV12 {w} {h} {int(float(r['t_ms']) * 1000)} {k}\n".encode())
        f.write(y.tobytes())
        f.write(uv.tobytes())
        n += 1
print(f"{out}: {n}프레임")
