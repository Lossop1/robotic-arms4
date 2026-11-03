# -*- coding: utf-8 -*-
"""末端逼近基座（折叠奇异）时，各关节需要多快。

路径：高度固定 270 mm（第二关节轴线高度），水平距离从 300 mm 收缩到 44 mm。
44 mm 是完全折叠位置（连杆 260 与 304 的差），那里是奇异。

对每种"走完全程用多少时间"，算出各关节峰值角速度，看是否超过额定 480°/s。
"""
from __future__ import annotations

import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src" / "robot"))
from r4ctl.ik import fk, ik, singular_margin  # noqa: E402

RATED = 480.0          # °/s，LZ12028CH 额定输出转速
R_FAR, R_NEAR = 300.0, 46.0     # mm，44 是理论奇异，留 2 mm 余量


def run(total_s, n=4000):
    dt = total_s / n
    q_prev, qs = None, []
    fails = 0
    for k in range(n + 1):
        frac = k / n
        r = (R_FAR + (R_NEAR - R_FAR) * frac) / 1000.0
        p = np.array([r, 0.0, 0.270])
        res = ik(p, q_ref=q_prev)
        if res is None or not res.ok:
            fails += 1
            qs.append(np.full(4, np.nan))
            continue
        q = np.asarray(res.q, dtype=float)
        qs.append(q)
        q_prev = q
    qs = np.array(qs)
    dq = np.degrees(np.diff(qs, axis=0)) / dt
    peak = np.nanmax(np.abs(dq), axis=0)
    idx = np.unravel_index(np.nanargmax(np.abs(dq)), dq.shape)
    sm = np.nanmax([singular_margin(q) for q in qs if np.isfinite(q).all()] or [0])
    return dict(total_s=total_s, fails=fails, peak=peak,
                where_joint=idx[1], where_time=idx[0] * dt,
                sm=sm)


def main():
    print(f"路径：高 270 mm，水平距离 {R_FAR:.0f} mm → {R_NEAR:.0f} mm（趋于折叠奇异）")
    print(f"额定转速 {RATED:.0f}°/s\n")
    print(f"{'走完用时':>9s}{'J1峰':>8s}{'J2峰':>8s}{'J3峰':>8s}{'J4峰':>8s}"
          f"{'最大/额定':>10s}{'奇异裕度':>9s}{'可行':>6s}")
    for total in (10.0, 5.0, 2.0, 1.0, 0.5, 0.2):
        r = run(total)
        mx = r["peak"].max()
        ok = "是" if mx <= RATED else "**否**"
        print(f"{total:8.1f}s{r['peak'][0]:8.0f}{r['peak'][1]:8.0f}"
              f"{r['peak'][2]:8.0f}{r['peak'][3]:8.0f}{mx/RATED*100:9.0f}%"
              f"{r['sm']:9.2f}{ok:>6s}")

    # 找出"刚好不超额定"的用时
    lo, hi = 0.05, 20.0
    for _ in range(30):
        mid = (lo + hi) / 2
        if run(mid)["peak"].max() > RATED:
            lo = mid
        else:
            hi = mid
    print(f"\n极限：走完全程最少需要 {hi:.2f} s（此时最快关节恰为额定）")
    print(f"换算平均水平速度 {(R_FAR-R_NEAR)/1000/hi*1000:.1f} mm/s")
    return 0


if __name__ == "__main__":
    sys.exit(main())
