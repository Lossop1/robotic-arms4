# -*- coding: utf-8 -*-
"""单轴台架测试：多圈往返、往返重复性、驱动器限速参数。

装配前能做的全部空载测试。判据与输出都按"给客户看"的粒度：
  多圈往返  —— 同一目标两次到位的偏差（含反向差）
  重复性    —— 同一点 10 次往返的 σ（mdeg）与极差
  限速参数  —— 只读，供后续标定梯形限速

用法（香橙派，主站已起）：
    python3 bench_axis_tests.py --deployment arm3-idle --axis 1
"""
from __future__ import annotations

import argparse
import math
import socket
import statistics
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import arm_control as AC  # noqa: E402


def sdo(arm, slave, idx, sub=0):
    s = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    s.settimeout(2)
    try:
        s.connect(arm.cmd_sock)
        s.sendall(f"sdo_read {slave} {idx} {sub}\n".encode())
        return s.recv(4096).decode("utf-8", "replace").strip()
    finally:
        s.close()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--deployment", required=True)
    ap.add_argument("--axis", type=int, default=1)
    ap.add_argument("--turn-deg", type=float, default=180.0)
    ap.add_argument("--speed-deg-s", type=float, default=90.0)
    ap.add_argument("--repeat-deg", type=float, default=30.0)
    ap.add_argument("--cycles", type=int, default=10)
    ap.add_argument("--axes", type=int, default=3)
    args = ap.parse_args()

    def make_arm():
        a = AC.Arm(deployment=args.deployment, axes=args.axes, verbose=False)
        a.guard.follow = 8.0 * AC.CPD      # 高速下允许 8° 跟随差，测试用
        return a

    arm = make_arm()

    # 1) 只读：驱动器限速与齿轮
    print("== 驱动器参数（slave=%d） ==" % args.axis)
    arm._connect()
    for idx, name in (("0x6080", "最大速度 vel_limit"), ("0x60C5", "加速度 vel_ramp"),
                      ("0x607F", "最大轮廓速度"), ("0x6081", "轮廓速度"),
                      ("0x6091", "齿轮比")):
        print(f"  {name:16s} {idx}: {sdo(arm, args.axis, idx, 1 if idx == '0x6091' else 0)}")
    arm.power_off()

    # 2) 多圈往返：+deg / -deg 各一次，看回到起点的偏差
    print("\n== 多圈往返 ==" % ())
    arm = make_arm()
    arm.power_on()
    q0 = arm.joints(arm.status()["pos"])[args.axis - 1]
    secs = args.turn_deg / args.speed_deg_s
    arm.jog(args.axis, +args.turn_deg, secs)
    up = arm.joints(arm.status()["pos"])[args.axis - 1]
    arm.jog(args.axis, -args.turn_deg, secs)
    back = arm.joints(arm.status()["pos"])[args.axis - 1]
    print(f"  起点 {q0:+.3f}°  +{args.turn_deg:.0f}° -> {up:+.3f}°（{up - q0:+.3f}°）"
          f"  −{args.turn_deg:.0f}° -> {back:+.3f}°（回零差 {back - q0:+.3f}°）")

    # 3) 往返重复性：同一点来回 N 次
    print("\n== 往返重复性（%d 次，目标 +%.0f°） ==" % (args.cycles, args.repeat_deg))
    landings = []
    for i in range(args.cycles):
        arm.jog(args.axis, +args.repeat_deg, args.repeat_deg / args.speed_deg_s)
        time.sleep(0.5)
        landings.append(arm.joints(arm.status()["pos"])[args.axis - 1])
        arm.jog(args.axis, -args.repeat_deg, args.repeat_deg / args.speed_deg_s)
        time.sleep(0.5)
    arm.power_off()

    sigma = statistics.pstdev(landings) * 1000
    spread = (max(landings) - min(landings)) * 1000
    print(f"  落点 {['%.3f' % v for v in landings]}")
    print(f"  σ = {sigma:.1f} mdeg   极差 = {spread:.1f} mdeg   均值 = {statistics.mean(landings):+.3f}°")
    return 0


if __name__ == "__main__":
    sys.exit(main())
