# -*- coding: utf-8 -*-
"""路径连续性检查：R1.2 跳支 / R1.3 奇异 / R1.4 跨 ±180°。

做法：沿若干条路径逐点解逆解（用上一拍解做 q_ref，保持连续性），
记录相邻两拍的关节角变化，超过阈值就报出来。

用法: python tools/path_check.py
"""
from __future__ import annotations

import math
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src" / "robot"))
from r4ctl.ik import fk, ik, singular_margin  # noqa: E402

RATED_DEG_S = 480.0
DT = 0.001                 # 1 ms 一拍


def tcp_of(q):
    return np.asarray(fk(np.asarray(q, dtype=float)), dtype=float).reshape(-1)[:3]


def paths():
    """返回 [(名字, 点数, 生成函数 u->p_m)]"""
    out = []
    # 1) 横向直线：Y 由 -250 到 +250，X 固定 350，Z=530（穿过腰部换支区）
    out.append(("横向直线 Y:-250→+250", 2000,
                lambda u: np.array([0.35, -0.25 + 0.5 * u, 0.53])))
    # 2) 径向直线：X 从 120 到 420，Y=0（穿过"够不着"边界）
    out.append(("径向直线 X:120→420", 2000,
                lambda u: np.array([0.12 + 0.30 * u, 0.0, 0.50])))
    # 3) 绕圈：半径 300 的整圆（跨 yaw 的 ±180°）
    out.append(("整圆 R=300", 2000,
                lambda u: np.array([0.30 * math.cos(2 * math.pi * u),
                                    0.30 * math.sin(2 * math.pi * u), 0.45])))
    # 4) 逼近奇异：X 从 300 收到 40（接近 J2 轴线，q3→±90°）
    out.append(("逼近基座 X:300→40", 2000,
                lambda u: np.array([0.30 - 0.26 * u, 0.0, 0.42])))
    return out


def scan(name, n, fn, jump_deg=1.0):
    q_prev = None
    rows = []
    fail = 0
    for k in range(n + 1):
        p = fn(k / n)
        r = ik(p, q_ref=q_prev)
        if r is None or not r.ok:
            fail += 1
            rows.append((k, p, None, None, float("nan")))
            continue
        q = np.asarray(r.q, dtype=float)
        rows.append((k, p, q, q_prev, singular_margin(q)))
        q_prev = q

    dq = np.full((len(rows), 4), np.nan)
    for i in range(1, len(rows)):
        q0, q1 = rows[i - 1][2], rows[i][2]
        if q0 is not None and q1 is not None:
            dq[i] = np.degrees(q1 - q0)

    finite = np.nanmax(np.abs(dq), axis=0) if np.isfinite(dq).any() else np.zeros(4)
    jumps = np.isfinite(dq).all(axis=1) & (np.nanmax(np.abs(dq), axis=1) > jump_deg)
    sm = np.array([r[4] for r in rows])
    fk_err = []
    for r in rows:
        if r[2] is not None:
            fk_err.append(np.linalg.norm(r[1] - tcp_of(r[2])) * 1000)
    return dict(name=name, n=n, fail=fail, max_dq=finite, jumps=int(jumps.sum()),
                jump_idx=np.where(jumps)[0], sm=np.nan_to_num(sm),
                fk_err=np.array(fk_err), rows=rows, dq=dq)


def main():
    print(f"路径连续性检查（每条 {2000} 拍，阈值 1°/拍）")
    print(f"{'路径':22s}{'IK失败':>7s}{'跳变拍数':>9s}{'最大Δ(°)':>22s}"
          f"{'奇异裕度峰值':>13s}{'FK误差(max mm)':>15s}")
    results = []
    for name, n, fn in paths():
        r = scan(name, n, fn)
        results.append(r)
        mx = "/".join(f"{v:5.1f}" for v in r["max_dq"])
        print(f"{r['name']:22s}{r['fail']:7d}{r['jumps']:9d}{mx:>22s}"
              f"{r['sm'].max():13.2f}{r['fk_err'].max() if len(r['fk_err']) else 0:15.2f}")

    # 原始数据落 CSV，供手工核对
    import csv
    outp = ROOT / 'data' / 'bench' / 'path_check.csv'
    with open(outp, 'w', newline='', encoding='utf-8') as f:
        w = csv.writer(f)
        w.writerow(['path', 'k', 'px_mm', 'py_mm', 'pz_mm',
                    'q1_deg', 'q2_deg', 'q3_deg', 'q4_deg',
                    'dq1_deg', 'dq2_deg', 'dq3_deg', 'dq4_deg',
                    'fk_err_mm', 'singular'])
        for r_ in results:
            for i, (k_, p_, q_, _, sm_) in enumerate(r_['rows']):
                if q_ is None:
                    w.writerow([r_['name'], k_, *[round(v*1000, 3) for v in p_],
                                '', '', '', '', '', '', '', '', '', '', ''])
                    continue
                dd = r_['dq'][i]
                fk_e = np.linalg.norm(p_ - tcp_of(q_)) * 1000
                w.writerow([r_['name'], k_, *[round(v*1000, 3) for v in p_],
                            *[round(v, 6) for v in np.degrees(q_)],
                            *[('' if not np.isfinite(x) else round(x, 6)) for x in dd],
                            round(fk_e, 6), round(float(sm_), 6)])
    print('CSV ->', outp)

    # 画关节角曲线
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei"]
    plt.rcParams["axes.unicode_minus"] = False
    plt.rcParams["axes.grid"] = True
    plt.rcParams["grid.alpha"] = 0.3

    fig, axes = plt.subplots(2, 2, figsize=(12, 7))
    for ax, r in zip(axes.ravel(), results):
        q = np.array([row[2] if row[2] is not None else np.full(4, np.nan)
                      for row in r["rows"]])
        t = np.arange(len(q)) * DT * 1000
        for i in range(4):
            ax.plot(t, np.degrees(q[:, i]), lw=0.9, label=f"J{i+1}")
        ax.set_title(f"{r['name']}  跳变 {r['jumps']} 拍", fontsize=9)
        ax.set_xlabel("时间 (ms)")
        ax.set_ylabel("角度 (°)")
        ax.legend(fontsize=7, ncol=4)
    out = ROOT / "data" / "bench" / "path_check.png"
    fig.tight_layout()
    fig.savefig(out, dpi=130)
    print("\n图 ->", out)

    # 有跳变的，打印细节
    for r in results:
        if r["jumps"]:
            print(f"\n[{r['name']}] 跳变位置（前 5 处）：")
            for idx in r["jump_idx"][:5]:
                print(f"  第 {idx} 拍  Δq(°) = {np.round(r['dq'][idx], 2)}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
