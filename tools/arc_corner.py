# -*- coding: utf-8 -*-
"""圆弧与拐角轨迹：关节速度和加速度是否连续。

圆弧：半径 150 mm，水平面内 0°→90°，等速采样。
拐角：两段直线在 90° 处硬拐（不做过渡），看拐角处加速度突变有多大。
"""
from __future__ import annotations

import math
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src" / "robot"))
from r4ctl.ik import fk, ik  # noqa: E402

RATED_V = 480.0      # °/s
RATED_A = 6000.0     # °/s^2（按额定转速 0.08 s 达到估）


def solve_path(pts, total_s):
    n = len(pts) - 1
    dt = total_s / n
    q_prev, qs = None, []
    for p in pts:
        r = ik(p, q_ref=q_prev)
        if r is None or not r.ok:
            qs.append(np.full(4, np.nan))
            continue
        q = np.asarray(r.q, dtype=float)
        qs.append(q)
        q_prev = q
    q = np.array(qs)
    v = np.degrees(np.diff(q, axis=0)) / dt
    a = np.diff(v, axis=0) / dt
    fkerr = np.array([np.linalg.norm(p - np.asarray(fk(qq))) * 1000
                      for p, qq in zip(pts, qs) if np.isfinite(qq).all()])
    return dict(q=q, v=v, a=a, fkerr=fkerr, dt=dt)


def arc():
    c = np.array([0.35, 0.0, 0.45])
    rad = 0.15
    n = 2000
    return [c + np.array([rad * math.cos(math.radians(90 * k / n)) - rad,
                          rad * math.sin(math.radians(90 * k / n)), 0.0])
            for k in range(n + 1)]


def corner():
    a = np.array([0.30, 0.0, 0.45])
    b = np.array([0.42, 0.0, 0.45])
    c = np.array([0.42, 0.16, 0.45])
    n1, n2 = 1000, 1000
    pts = [a + (b - a) * (k / n1) for k in range(n1)]
    pts += [b + (c - b) * (k / n2) for k in range(n2 + 1)]
    return pts


def corner_blend(rad_mm=20.0):
    """拐角用半径 rad_mm 的圆弧过渡"""
    r = rad_mm / 1000.0
    a = np.array([0.30, 0.0, 0.45])
    b = np.array([0.42, 0.0, 0.45])
    c = np.array([0.42, 0.16, 0.45])
    p1 = b - np.array([r, 0, 0])
    p2 = b + np.array([0, r, 0])
    n1, na, n2 = 900, 200, 900
    pts = [a + (p1 - a) * (k / n1) for k in range(n1)]
    cen = b + np.array([-r, r, 0])
    for k in range(na + 1):
        th = math.radians(90 * k / na)
        pts.append(cen + np.array([r * math.cos(th), -r * math.sin(th), 0]))
    pts += [p2 + (c - p2) * (k / n2) for k in range(n2 + 1)]
    return pts


def main():
    print(f"额定：{RATED_V:.0f} °/s\n")
    for name, pts, total in (("圆弧 R=150 走 90°", arc(), 3.0),
                             ("90° 硬拐角", corner(), 4.0),
                             ("90° 圆角过渡 R=20mm", corner_blend(20), 4.0)):
        r = solve_path(pts, total)
        vmax = np.nanmax(np.abs(r["v"]), axis=0)
        amax = np.nanmax(np.abs(r["a"]), axis=0)
        nj = int(np.nanargmax(vmax))
        print(f"{name}（{total:.0f}s 走完，{len(pts)} 点）")
        print(f"  关节峰值速度: " + "  ".join(f"J{i+1}={v:6.0f}" for i, v in enumerate(vmax))
              + f"   → 最大 {vmax.max()/RATED_V*100:.0f}% 额定（J{nj+1}）")
        print(f"  关节峰值加速度: " + "  ".join(f"J{i+1}={a:7.0f}" for i, a in enumerate(amax)))
        print(f"  FK 误差最大 {r['fkerr'].max():.3f} mm")
        if name.startswith("90"):
            # 拐角前后的加速度对比
            corner_idx = 999
            a_corner = np.abs(r["a"][corner_idx - 2:corner_idx + 3]).max()
            a_straight = np.abs(r["a"][100:900]).max()
            print(f"  拐角处加速度 {a_corner:.0f} °/s²，直线段 {a_straight:.0f} °/s²，"
                  f"比值 {a_corner/max(a_straight,1e-9):.1f}x")
        print()
    return 0


if __name__ == "__main__":
    sys.exit(main())
