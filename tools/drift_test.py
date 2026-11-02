# -*- coding: utf-8 -*-
"""漂移测试：保持不动，每 30 s 读一次位置，连续 10 分钟。

回答三个问题：
  1. 漂移是线性（热膨胀）还是饱和（到热平衡）
  2. 前 5 分钟漂多少
  3. 10 分钟总漂移量

用法: python3 drift_test.py --deployment <ID> --minutes 10
"""
from __future__ import annotations

import argparse
import statistics
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from bench_traj import COUNTS_PER_DEG, command_cmd, parse_axis  # noqa: E402
from setpoint_send import encode_record, setpoint_socket_path  # noqa: E402

import socket  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--deployment", required=True)
    ap.add_argument("--minutes", type=float, default=10.0)
    ap.add_argument("--period", type=float, default=30.0)
    ap.add_argument("--out", default="/tmp/drift.csv")
    args = ap.parse_args()

    cmd = f"/tmp/emaster-{args.deployment}.sock"
    st = parse_axis(command_cmd(cmd, "status"))
    p0 = int(float(st["pos"]))
    print(f"保持位置 {p0} counts，{args.minutes:.0f} 分钟，每 {args.period:.0f}s 一次",
          file=sys.stderr)

    sp = socket.socket(socket.AF_UNIX, socket.SOCK_SEQPACKET)
    sp.connect(setpoint_socket_path(args.deployment))

    rows = []
    seq = 0
    dt = 0.005
    t0 = time.perf_counter()
    next_sample = 0.0
    while True:
        t = time.perf_counter() - t0
        if t >= args.minutes * 60:
            break
        seq += 1
        sp.send(encode_record(seq, time.time_ns(), [(p0, 0, 0, 0, 0)], mode=8))
        if t >= next_sample:
            vals, taus = [], []
            for _ in range(40):
                a = parse_axis(command_cmd(cmd, "status"))
                try:
                    vals.append((float(a["pos"]) - p0) / COUNTS_PER_DEG)
                    taus.append(float(a["torque"]))
                except (KeyError, TypeError, ValueError):
                    pass
            if vals:
                m = statistics.fmean(vals)
                rows.append((t, m, statistics.fmean(taus), max(vals) - min(vals)))
                print(f"  t={t:6.1f}s  位置 {m*1000:+7.2f} mdeg  力矩 {rows[-1][2]:+6.0f}‰",
                      file=sys.stderr)
            next_sample += args.period
        d = dt - (time.perf_counter() - t0 - t)
        if d > 0:
            time.sleep(d)
    sp.close()

    with open(args.out, "w", encoding="utf-8") as f:
        f.write("t_s,pos_mdeg,torque_permille,spread_mdeg\n")
        for r in rows:
            f.write(f"{r[0]:.1f},{r[1]*1000:.3f},{r[2]:.1f},{r[3]*1000:.3f}\n")

    if len(rows) >= 2:
        a = rows[0][1] * 1000
        b = rows[-1][1] * 1000
        mid = rows[len(rows) // 2][1] * 1000
        print(f"\n首 {a:+.2f} mdeg → 末 {b:+.2f} mdeg，总漂移 {b-a:+.2f} mdeg")
        print(f"前半段漂移 {mid-a:+.2f} mdeg，后半段 {b-mid:+.2f} mdeg")
    print("CSV ->", args.out)
    return 0


if __name__ == "__main__":
    sys.exit(main())
