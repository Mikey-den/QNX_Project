"""lane.csv 에서 지정 구간의 프레임별 값(모드, 점 수, 오차 e, 코너 예측 head, 조향, 속도)을 표로 출력한다.

사용: python corner_table.py 기록폴더/lane.csv 시작초 끝초
  예) python corner_table.py replay_results/track_1207/run41/lane.csv 20.5 23
- 코너 분석의 기본: 조향이 언제 커지기 시작했는지, 최대 조향(SMAX)에 묶였는지, e 가 얼마나 벌어졌는지,
  모드가 YELLOW/WHITE 로 바뀐 순간 점 수(ypts/wpts)가 이상하지 않은지 본다.
- e: + 면 경로가 차보다 오른쪽, - 면 왼쪽 (화면 폭 대비). steer: - 왼쪽 / + 오른쪽.
"""
import csv
import sys

path, t0, t1 = sys.argv[1], float(sys.argv[2]), float(sys.argv[3])
print(f"{'t':>6} {'mode':6} {'ypts':>4} {'wpts':>4} {'e':>6} {'head':>6} {'steer':>6} {'speed':>5}")
for r in csv.DictReader(open(path, encoding="utf-8")):
    t = float(r["t_ms"]) / 1000
    if t0 <= t <= t1:
        print(f"{t:6.2f} {r['mode']:6} {r['ypts']:>4} {r['wpts']:>4} {float(r['e'] or 0):+6.2f} "
              f"{float(r['head'] or 0):+6.2f} {float(r['steer'] or 0):+6.2f} {r['speed']:>5}")
