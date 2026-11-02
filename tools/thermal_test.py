# -*- coding: utf-8 -*-
"""热效应测试：冷机重复性 → 连续运动 10 分钟 → 热机重复性。

用法: python3 thermal_test.py --deployment <ID> --pose 4 --cycles 30
"""
from __future__ import annotations

import argparse
import math
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from bench_traj import COUNTS_PER_DEG, command_cmd, parse_axis  # noqa: E402
from repeatability import Rig, stats  # noqa: E402
from setpoint_send import encode_record  # noqa: E402


def repeat_at(rig, pose, cycles, settle=1.5):
    vals = []
    rig.move(pose - 3.0, 0.6)
    for _ in range(cycles):
        rig.move(pose, 0.7)
        vals.append(rig.settle_read(settle, 0.2))
        rig.move(pose - 3.0, 0.6)
    return stats(vals)


def heat(rig, minutes, amp=8.0, freq=0.5):
    n = int(minutes * 60 * rig.hz)
    t0 = time.perf_counter()
    warm = []
    for k in range(n):
        tt = k / rig.hz
        deg = amp * math.sin(2 * math.pi * freq * tt)
        rig.seq += 1
        q = int(round(rig.p0 + deg * COUNTS_PER_DEG))
        rig.sp.send(encode_record(rig.seq, time.time_ns(), [(q, 0, 0, 0, 0)], mode=8))
        rig.t_next += rig.dt
        d = rig.t_next - time.perf_counter()
        if d > 0:
            time.sleep(d)
        if k % (60 * int(rig.hz)) == 0:          # 每分钟记一次力矩
            a = parse_axis(command_cmd(rig.cmd_sock, "status"))
            try:
                warm.append(float(a["torque"]))
            except (KeyError, TypeError, ValueError):
                pass
    return warm


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--deployment", required=True)
    ap.add_argument("--pose", type=float, default=4.0)
    ap.add_argument("--cycles", type=int, default=30)
    ap.add_argument("--minutes", type=float, default=10.0)
    args = ap.parse_args()

    rig = Rig(args.deployment)
    print(f"起点 {rig.p0}，位姿 {args.pose}°，每个 {args.cycles} 次", file=sys.stderr)

    cold = repeat_at(rig, args.pose, args.cycles)
    print(f"冷机：σ {cold['std']*1000:.1f} mdeg，极差 {cold['rng']*1000:.1f}，"
          f"均值 {cold['mean']:.3f}°", file=sys.stderr)

    print(f"连续运动 {args.minutes:.0f} 分钟…", file=sys.stderr)
    warm = heat(rig, args.minutes)
    print(f"运动期间每分钟力矩(‰): {[round(x) for x in warm]}", file=sys.stderr)

    hot = repeat_at(rig, args.pose, args.cycles)
    print(f"热机：σ {hot['std']*1000:.1f} mdeg，极差 {hot['rng']*1000:.1f}，"
          f"均值 {hot['mean']:.3f}°", file=sys.stderr)

    print()
    print(f"{'工况':>6s}{'σ(mdeg)':>12s}{'极差(mdeg)':>12s}{'均值(°)':>10s}")
    print(f"{'冷机':>6s}{cold['std']*1000:12.1f}{cold['rng']*1000:12.1f}{cold['mean']:10.3f}")
    print(f"{'热机':>6s}{hot['std']*1000:12.1f}{hot['rng']*1000:12.1f}{hot['mean']:10.3f}")
    if cold["std"] > 0:
        print(f"\n热/冷 σ 比 = {hot['std']/cold['std']:.1f}x")
    return 0


if __name__ == "__main__":
    sys.exit(main())
