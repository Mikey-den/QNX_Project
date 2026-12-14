"""lane_mission CSV 구간별 요약. 사용: python summarize.py a.csv [b.csv ...]"""
import collections, csv, sys

sys.stdout.reconfigure(encoding="utf-8")
SEGS = [("트랙 0~33초", 0, 33), ("전환 33~40초", 33, 40), ("비트랙 40초~", 40, 999)]
for path in sys.argv[1:]:
    rows = list(csv.DictReader(open(path, encoding="utf-8")))
    t0 = float(rows[0]["t_ms"])
    print(f"== {path}")
    for name, a, b in SEGS:
        rs = [r for r in rows if a <= (float(r["t_ms"]) - t0) / 1000 < b]
        c = collections.Counter(r["mode"] for r in rs)
        drive = sum(v for k, v in c.items() if k != "NONE")
        print(f"  {name}: {len(rs)}프레임, 주행 가능 {drive} ({100 * drive / max(1, len(rs)):.0f}%)  "
              + " ".join(f"{k}={v}" for k, v in sorted(c.items())))
    if "floor" in rows[0]:
        for name, a, b in SEGS:
            fl = [int(r["floor"]) for r in rows if a <= (float(r["t_ms"]) - t0) / 1000 < b]
            if fl:
                print(f"  바닥 밝기 {name}: 최소 {min(fl)} 평균 {sum(fl) / len(fl):.0f} 최대 {max(fl)}")
    pm = [float(r["proc_ms"]) for r in rows]
    print(f"  처리시간 평균 {sum(pm) / len(pm):.1f}ms 최대 {max(pm):.1f}ms")
    print("  초 | 모드 | 평균 steer")
    for s in range(0, 34):
        rs = [r for r in rows if s <= (float(r["t_ms"]) - t0) / 1000 < s + 1]
        c = collections.Counter(r["mode"] for r in rs)
        dr = [float(r["steer"]) for r in rs if r["mode"] != "NONE"]
        st = f"{sum(dr) / len(dr):+.2f}" if dr else "-"
        print(f"  {s:3d} | {' '.join(f'{k}{v}' for k, v in c.most_common())} | {st}")
