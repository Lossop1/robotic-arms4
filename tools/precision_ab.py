# -*- coding: utf-8 -*-
"""精度 A/B：在同一根轴上对比三种补偿，量出误差变化。

三种：
  none      直接发 S 曲线（现行做法）
  advance   参考超前 τ 毫秒（抵消 50 ms 等效延迟）
  advfric   超前 + 摩擦位置偏置（抵消低速稳态偏差）

误差定义：实际位置 − **理想轨迹**（不带任何补偿的那条），
两者比较的是同一个物理量，补偿只是改变送出去的命令。

用法: python3 precision_ab.py --deployment <ID> --amp 10 --t 2000
"""
from __future__ import annotations

import argparse
import sys
import threading
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from bench_traj import COUNTS_PER_DEG, command_cmd, parse_axis  # noqa: E402
from setpoint_send import encode_record, setpoint_socket_path  # noqa: E402

import socket  # noqa: E402

import numpy as np  # noqa: E402


def scurve(u):
    u = min(max(u, 0.0), 1.0)
    return 10 * u ** 3 - 15 * u ** 4 + 6 * u ** 5


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--deployment", required=True)
    ap.add_argument("--amp", type=float, default=10.0, help="行程 ±deg")
    ap.add_argument("--t", type=float, default=2.0, help="单程秒")
    ap.add_argument("--hz", type=float, default=200.0)
    ap.add_argument("--tau-ms", type=float, default=50.0)
    ap.add_argument("--fric-deg", type=float, default=0.25)
    ap.add_argument("--settle", type=float, default=0.8)
    args = ap.parse_args()

    dep = args.deployment
    cmd_sock = f"/tmp/emaster-{dep}.sock"
    st0 = parse_axis(command_cmd(cmd_sock, "status"))
    if "pos" not in st0:
        print(f"读不到状态: {st0!r}", file=sys.stderr)
        return 1
    p0 = int(float(st0["pos"]))
    sp_path = setpoint_socket_path(dep)

    variants = [("none", 0.0, 0.0),
                ("advance", args.tau_ms, 0.0),
                ("advfric", args.tau_ms, args.fric_deg),
                ("adv100", 100.0, 0.0)]      # 反向验证：故意过量，误差应变大

    print(f"起点 {p0} counts，±{args.amp}°，单程 {args.t}s，超前 {args.tau_ms} ms，"
          f"摩擦偏置 {args.fric_deg}°", file=sys.stderr)
    print(f"{'工况':>8s}{'峰值误差°':>12s}{'RMS°':>9s}{'稳态滞后°':>12s}")

    results = {}
    for name, adv_ms, fric in variants:
        rows = []
        stop = threading.Event()
        sp = socket.socket(socket.AF_UNIX, socket.SOCK_SEQPACKET)
        sp.connect(sp_path)
        t0 = time.perf_counter()
        adv = adv_ms / 1000.0

        def poll():
            while not stop.is_set():
                t = time.perf_counter() - t0
                st = parse_axis(command_cmd(cmd_sock, "status"))
                try:
                    rows.append((t, float(st["pos"])))
                except (KeyError, TypeError, ValueError):
                    pass

        # 先回零并等稳定，保证每个工况从同一位置出发
        seq = 0
        for _ in range(int(2.0 * args.hz)):
            seq += 1
            sp.send(encode_record(seq, time.time_ns(),
                                  [(int(p0), 0, 0, 0, 0)], mode=8))
            time.sleep(1.0 / args.hz)
        time.sleep(0.8)
        th = threading.Thread(target=poll, daemon=True)
        th.start()

        sched = []                      # (时刻, 理想命令)，用于事后对齐
        dt = 1.0 / args.hz
        t_next = time.perf_counter()
        segs = [(lambda s: args.amp * s, 0.0),
                (lambda s: args.amp * (1.0 - 2.0 * s), args.amp)]
        for leg, (fn, base) in enumerate(segs):
            n = int(args.t * args.hz)
            for k in range(n):
                u = k / n
                q_ideal = fn(scurve(u))
                u_adv = min(u + adv / args.t, 1.0)
                q_send = fn(scurve(u_adv))
                if fric:
                    ahead = fn(scurve(min(u_adv + 0.01, 1.0)))
                    sgn = 1.0 if (ahead - q_send) >= 0 else -1.0
                    q_send += fric * sgn
                seq += 1
                sp.send(encode_record(seq, time.time_ns(),
                                      [(int(round(p0 + q_send * COUNTS_PER_DEG)), 0, 0, 0, 0)],
                                      mode=8))
                sched.append((time.perf_counter() - t0, q_ideal))
                t_next += dt
                d = t_next - time.perf_counter()
                if d > 0:
                    time.sleep(d)
            time.sleep(args.settle)

        stop.set()
        th.join(timeout=1.0)
        sp.close()

        # 误差 = 实际 − 理想（理想由发送时刻表插值，避免时间基准错位）
        errs = []
        if rows and sched:
            st = np.array([s[0] for s in sched])
            sq = np.array([s[1] for s in sched])
            for tm, pos in rows:
                if tm < st[0] or tm > st[-1]:
                    continue
                q_ideal = float(np.interp(tm, st, sq))
                errs.append((pos - p0) / COUNTS_PER_DEG - q_ideal)
        errs = [e for e in errs if abs(e) < 20]     # 去掉换段瞬态
        if not errs:
            print(f"{name:>8s}   无数据")
            continue
        import statistics
        peak = max(abs(e) for e in errs)
        rms = (sum(e * e for e in errs) / len(errs)) ** 0.5
        tail = errs[len(errs) // 3:]
        lag = statistics.median(tail)
        results[name] = dict(peak=peak, rms=rms, lag=lag)
        print(f"{name:>8s}{peak:12.3f}{rms:9.3f}{lag:12.3f}")

    if "none" in results:
        base = results["none"]["rms"]
        for k, v in results.items():
            if k != "none":
                print(f"  {k}: RMS 改善 {(1 - v['rms']/base)*100:.0f}%")
    return 0


if __name__ == "__main__":
    sys.exit(main())
