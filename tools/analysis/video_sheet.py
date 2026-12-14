"""외부 카메라로 찍은 주행 영상(mp4)에서 일정 간격으로 장면을 뽑아 한 장의 그림(타일)으로 만든다.

사용: python video_sheet.py 영상.mp4 시작초 끝초 간격초 out.jpg [열수=4] [자르기 x0,y0,x1,y1]
  예) 가로 영상 전체:  python video_sheet.py run.mp4 20 26 0.25 s.jpg 4
      세로 영상(720x1280) 전체: python video_sheet.py run.mp4 20 26 0.25 s.jpg 6 0,0,720,1280
- 각 타일 왼쪽 위에 영상 시각(초)을 적는다. 영상 시각과 lane.csv 시각(t_ms)은 다르므로
  차가 출발/정지하는 순간을 기준으로 맞출 것 (AGENTS.md "시간 맞추기").
- 자르기를 주면 그 영역만 가로 420px 로 맞춰 비율을 유지한다 (세로 영상이 찌그러지지 않음).
"""
import sys
import cv2
import numpy as np

p, t0, t1, st, out = sys.argv[1], float(sys.argv[2]), float(sys.argv[3]), float(sys.argv[4]), sys.argv[5]
cols = int(sys.argv[6]) if len(sys.argv) > 6 else 4
crop = tuple(map(int, sys.argv[7].split(","))) if len(sys.argv) > 7 else None

c = cv2.VideoCapture(p)
fps = c.get(cv2.CAP_PROP_FPS)
ims, t = [], t0
while t <= t1 + 1e-6:
    c.set(cv2.CAP_PROP_POS_FRAMES, int(t * fps))
    ok, im = c.read()
    if not ok:
        break
    if crop:
        x0, y0, x1, y1 = crop
        im = im[y0:y1, x0:x1]
        s = 420 / im.shape[1]
        im = cv2.resize(im, None, fx=s, fy=s)
    else:
        im = cv2.resize(im, (480, 270))
    cv2.putText(im, f"{t:.2f}s", (8, 30), 0, 0.9, (0, 0, 255), 2)
    ims.append(im)
    t += st
if not ims:
    sys.exit("장면을 못 읽음 (시간 범위/파일 확인)")
while len(ims) % cols:
    ims.append(np.zeros_like(ims[0]))
cv2.imwrite(out, np.vstack([np.hstack(ims[i:i + cols]) for i in range(0, len(ims), cols)]))
print(out, len(ims))
