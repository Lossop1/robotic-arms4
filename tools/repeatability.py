# -*- coding: utf-8 -*-
"""重复性测试（ISO 9283 口径）：5 个位姿 × 30 次趋近，单向 + 多向。

为什么要这个：重复性只取决于机械（编码器、轴承、齿隙），**不需要标定就能测**，
是现在唯一能拿到可信结论的指标。准确度要激光跟踪仪，没有。

单向：每次从同一侧趋近（最佳情况，厂家通常报这个）
多向：正反两个方向交替趋近（暴露齿隙）

用法:
  python3 repeatability.py --deployment <ID> --poses "-8,-4,0,4,8" --cycles 30 --mode both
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


class Rig:
    def __init__(self, dep, hz=200.0):
        self.dep = dep
        self.cmd_sock = f"/tmp/emaster-{dep}.sock"
        self.sp = socket.socket(socket.AF_UNIX, socket.SOCK_SEQPACKET)
        self.sp.connect(setpoint_socket_path(dep))
        self.seq = 0
        self.hz = hz
        st = parse_axis(command_cmd(self.cmd_sock, "status"))
        self.p0 = int(float(st["pos"]))
        self.dt = 1.0 / hz
        self.t_next = time.perf_counter()

    def send_deg(self, deg):
        self.seq += 1
        q = int(round(self.p0 + deg * COUNTS_PER_DEG))
        self.sp.send(encode_record(self.seq, time.time_ns(), [(q, 0, 0, 0, 0)], mode=8))
        self.t_next += self.dt
        d = self.t_next - time.perf_counter()
        if d > 0:
            time.sleep(d)

    def goto(self, deg, dur):
        """线性走到 deg，持续 dur 秒（不用 S 曲线，重复性测试不需要平滑）"""
        st = parse_axis(command_cmd(self.cmd_sock, "status"))
        q_now = (float(st["pos"]) - self.p0) / COUNTS_PER_DEG
        n = max(1, int(dur * self.hz))
        for k in range(n):
            u = (k + 1) / n
            self.send_deg(q_now + (deg - q_now) * u)

    def settle_read(self, settle=0.6, tail=0.2):
        """停住后取尾部均值作为落点"""
        n = int(settle * self.hz)
        for _ in range(n):
            self.send_last()
        vals = []
        for _ in range(int(tail * self.hz)):
            st = parse_axis(command_cmd(self.cmd_sock, "status"))
            try:
                vals.append((float(st["pos"]) - self.p0) / COUNTS_PER_DEG)
            except (KeyError, TypeError, ValueError):
                pass
            self.send_last()
        return statistics.fmean(vals) if vals else float("nan")

    def send_last(self):
        self.seq += 1
        self.sp.send(encode_record(self.seq, time.time_ns(),
                                   [(int(round(self.p0 + self._last * COUNTS_PER_DEG)), 0, 0, 0, 0)],
                                   mode=8))
        self.t_next += self.dt
        d = self.t_next - time.perf_counter()
        if d > 0:
            time.sleep(d)

    _last = 0.0

    def move(self, deg, dur=0.9):
        self._last = deg
        self.goto(deg, dur)


def stats(vals):
    m = statistics.fmean(vals)
    s = statistics.pstdev(vals) if len(vals) > 1 else 0.0
    r = [abs(v - m) for v in vals]
    rp = statistics.fmean(r) + 3 * s          # ISO 9283 的 RP 形式（1 维简化）
    return dict(mean=m, std=s, rng=max(vals) - min(vals), rp=rp, n=len(vals))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--deployment", required=True)
    ap.add_argument("--poses", default="-8,-4,0,4,8")
    ap.add_argument("--cycles", type=int, default=30)
    ap.add_argument("--mode", default="both", choices=["uni", "multi", "both"])
    ap.add_argument("--approach", type=float, default=3.0, help="趋近前先退到多远(度)")
    ap.add_argument("--settle", type=float, default=0.6, help="停稳时间 s")
    ap.add_argument("--tail", type=float, default=0.2, help="取样窗口 s")
    args = ap.parse_args()

    poses = [float(x) for x in args.poses.split(",")]
    rig = Rig(args.deployment)
    print(f"起点 {rig.p0}，位姿 {poses}，每种 {args.cycles} 次", file=sys.stderr)

    uni, multi = {}, {}
    for p in poses:
        # ---- 单向：每次从 p - approach 侧趋近
        vals = []
        rig.move(p - args.approach, 0.6)
        for _ in range(args.cycles):
            rig.move(p, 0.7)
            vals.append(rig.settle_read(args.settle, args.tail))
            rig.move(p - args.approach, 0.6)
        uni[p] = stats(vals)

        if args.mode in ("multi", "both"):
            up, dn = [], []
            rig.move(p - args.approach, 0.6)
            for k in range(args.cycles):
                if k % 2 == 0:
                    rig.move(p - args.approach, 0.6)
                else:
                    rig.move(p + args.approach, 0.6)
                rig.move(p, 0.7)
                v = rig.settle_read(args.settle, args.tail)
                (up if k % 2 == 0 else dn).append(v)
            if up and dn:
                multi[p] = dict(mean=statistics.fmean(up) - statistics.fmean(dn),
                                spread=max(up + dn) - min(up + dn))

    print(f"{'位姿':>6s}{'单向均值°':>10s}{'σ(mdeg)':>10s}{'极差(mdeg)':>12s}{'RP(mdeg)':>10s}")
    for p in poses:
        s = uni[p]
        print(f"{p:>6.0f}{s['mean']:10.3f}{s['std']*1000:10.1f}"
              f"{s['rng']*1000:12.1f}{s['rp']*1000:10.1f}")
    if multi:
        print(f"\n{'位姿':>6s}{'多向均值差(mdeg)':>18s}{'总散布(mdeg)':>14s}")
        for p in poses:
            if p in multi:
                print(f"{p:>6.0f}{multi[p]['mean']*1000:18.1f}{multi[p]['spread']*1000:14.1f}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
