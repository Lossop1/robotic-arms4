# -*- coding: utf-8 -*-
"""多轴 CSP 台架客户端：发目标位置，同时做主机侧保护。

在香橙派上跑，紧挨着主站。和 `bench_traj.py` 的区别：

  bench_traj.py   单轴，一条 S 曲线，保护只有"越界"和"跟随误差"两条硬编码判据
  bench_arm.py    N 轴，一帧写满全部轴，保护做成一层：限位 / 跟随误差 / 停滞 / 目标突变

保护都在这台客户端上，因为驱动器那侧的 0x607D 是 ±2e9（等于没设），
主站也不会替我们看住机械。

用法（先等主站 state=4 再起）：

    # 使能并保持当前位姿 3 秒，不运动
    python3 bench_arm.py --deployment <ID> --axes 3 --hold-ms 3000

    # 第 1 轴点动 +2°，再保持
    python3 bench_arm.py --deployment <ID> --axes 3 --jog 1:+2 --hold-ms 1500

    # 不连主站，用假被控对象把保护逻辑跑一遍
    python3 bench_arm.py --dry-run --axes 3 --jog 1:+2 --fault follow_err

退出码：0 正常 / 1 保护触发 / 2 用法或连接错误。
"""
from __future__ import annotations

import argparse
import os
import socket
import sys
import time
from pathlib import Path

EMASTER = Path(os.environ.get("EMASTER_SRC", "/home/orangepi/ethercat-master"))
sys.path.insert(0, str(EMASTER / "tools"))
try:
    from setpoint_send import encode_record, setpoint_socket_path  # noqa: E402
except ImportError:                                  # 离线核对时允许没有主站源码
    encode_record = None
    setpoint_socket_path = None

COUNTS_PER_DEG = 16384 * 28 / 360.0      # 良质：16384 编码器 × 28:1


# ---------------------------------------------------------------- 安全层
class Guard:
    """一帧一判：限位、跟随误差、停滞、目标突变。任何一条触发就 latch。"""

    def __init__(self, n, q_min_deg, q_max_deg, margin_deg=3.0,
                 follow_err_deg=2.0, stall_ms=300.0, jump_deg=5.0):
        self.n = n
        self.lo = [(q - margin_deg) * COUNTS_PER_DEG for q in q_min_deg]
        self.hi = [(q + margin_deg) * COUNTS_PER_DEG for q in q_max_deg]
        self.follow = follow_err_deg * COUNTS_PER_DEG
        self.stall_s = stall_ms / 1000.0
        self.jump = jump_deg * COUNTS_PER_DEG
        self.latched = False
        self.reason = ""
        self._last_pos = [None] * n
        self._last_cmd = [None] * n
        self._last_move_t = time.monotonic()      # 位置最后一次真正动过
        self._cmd_moving = False

    def check(self, t, pos, cmd):
        """pos/cmd 都是 counts 列表。返回 (ok, reason)。"""
        if self.latched:
            return False, self.reason
        cmd_moving = False
        for i in range(self.n):
            p, c = pos[i], cmd[i]
            if p is None or c is None:
                continue
            if p < self.lo[i] or p > self.hi[i]:
                return self._latch(f"轴{i+1} 越软限位 pos={p:.0f}")
            if abs(p - c) > self.follow:
                return self._latch(f"轴{i+1} 跟随误差 {abs(p - c) / COUNTS_PER_DEG:.2f}°")
            last_c = self._last_cmd[i]
            if last_c is not None:
                if abs(c - last_c) > self.jump:
                    return self._latch(
                        f"轴{i+1} 目标突变 {abs(c - last_c) / COUNTS_PER_DEG:.2f}°/拍")
                if abs(c - last_c) > 0.5:
                    cmd_moving = True
            self._last_cmd[i] = c
            last = self._last_pos[i]
            if last is not None and abs(p - last) > 1.0:
                self._last_move_t = t
            self._last_pos[i] = p
        # 停滞：给定在变、位置却 stall_s 没动过。给定和位置都静止（保持）不算。
        self._cmd_moving = cmd_moving or self._cmd_moving
        if cmd_moving and (t - self._last_move_t) > self.stall_s:
            return self._latch(f"停滞 {self.stall_s:.2f}s（有给定、无位移）")
        return True, ""

    def _latch(self, reason):
        self.latched = True
        self.reason = reason
        return False, reason


# ---------------------------------------------------------------- 通信
def command(cmd_sock, text, timeout=1.0):
    s = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    s.settimeout(timeout)
    try:
        s.connect(cmd_sock)
        s.sendall((text + "\n").encode())
        data = b""
        t0 = time.time()
        while time.time() - t0 < timeout:
            try:
                ch = s.recv(8192)
            except socket.timeout:
                break
            if not ch:
                break
            data += ch
            if data.endswith(b"\n"):
                break
        return data.decode("utf-8", "replace").strip()
    finally:
        s.close()


def parse_status(line, n):
    """把 'OK|...|a1:pos=..,vel=..|a2:..' 解析成每轴 dict。"""
    axes = [{} for _ in range(n)]
    for part in line.split("|"):
        if len(part) > 3 and part[0] == "a" and part[1].isdigit() and part[2] == ":":
            i = int(part[1]) - 1
            if 0 <= i < n:
                for kv in part[3:].split(","):
                    if "=" in kv:
                        k, v = kv.split("=", 1)
                        try:
                            axes[i][k] = float(v)
                        except ValueError:
                            axes[i][k] = v
    return axes


def as_counts(axes, key):
    out = []
    for a in axes:
        v = a.get(key)
        out.append(v if isinstance(v, float) else None)
    return out


# ---------------------------------------------------------------- 主流程
def main():
    ap = argparse.ArgumentParser(description="多轴 CSP 台架客户端（带主机侧保护）")
    ap.add_argument("--deployment")
    ap.add_argument("--axes", type=int, default=3)
    ap.add_argument("--hz", type=float, default=200.0)
    ap.add_argument("--mode", type=int, default=8, help="8=CSP")
    ap.add_argument("--hold-ms", type=int, default=2000)
    ap.add_argument("--jog", action="append", default=[],
                    help="轴:角度，例如 1:+2（可重复）")
    ap.add_argument("--q-min", default="-170,-90,-135", help="各轴软限位下限（度，逗号分隔）")
    ap.add_argument("--q-max", default="170,100,100", help="各轴软限位上限")
    ap.add_argument("--follow-err-deg", type=float, default=2.0)
    ap.add_argument("--stall-ms", type=float, default=300.0)
    ap.add_argument("--dry-run", action="store_true")
    ap.add_argument("--fault", choices=["", "follow_err", "stall", "limit", "jump"],
                    default="", help="dry-run 时注入故障，验证保护会触发")
    args = ap.parse_args()

    n = args.axes
    q_min = [float(v) for v in args.q_min.split(",")][:n]
    q_max = [float(v) for v in args.q_max.split(",")][:n]
    if len(q_min) != n or len(q_max) != n:
        print(f"--q-min/--q-max 要给 {n} 个值", file=sys.stderr)
        return 2

    guard = Guard(n, q_min, q_max,
                  follow_err_deg=args.follow_err_deg, stall_ms=args.stall_ms)

    if args.dry_run:
        return dry_run(args, guard)

    if not args.deployment:
        print("要 --deployment（或用 --dry-run）", file=sys.stderr)
        return 2
    if encode_record is None:
        print("找不到主站的 tools/setpoint_send.py，设 EMASTER_SRC 或加 --dry-run",
              file=sys.stderr)
        return 2

    cmd_sock = f"/tmp/emaster-{args.deployment}.sock"
    sp_sock = setpoint_socket_path(args.deployment)
    if not Path(sp_sock).exists():
        print(f"设点口不存在：{sp_sock}（主站要以 EMASTER_SETPOINT=1 启动）", file=sys.stderr)
        return 2

    st = command(cmd_sock, "status")
    axes = parse_status(st, n)
    pos = as_counts(axes, "pos")
    if any(p is None for p in pos):
        print(f"读不到 {n} 轴位置：{st[:200]}", file=sys.stderr)
        return 2

    target = list(pos)
    for spec in args.jog:
        i_s, deg_s = spec.split(":")
        i = int(i_s) - 1
        target[i] += float(deg_s) * COUNTS_PER_DEG

    print("起点 " + " ".join(f"{p:.0f}" for p in pos), file=sys.stderr)
    print("目标 " + " ".join(f"{t:.0f}" for t in target), file=sys.stderr)

    sp = socket.socket(socket.AF_UNIX, socket.SOCK_SEQPACKET)
    sp.connect(sp_sock)
    t0 = time.monotonic()
    dt = 1.0 / args.hz
    ticks = int(round(args.hold_ms / 1000.0 * args.hz))
    rc = 0

    for k in range(ticks):
        # 目标在 1 s 内用五次多项式过渡，避免阶跃
        u = min(1.0, (k * dt) / 1.0)
        s = 10 * u ** 3 - 15 * u ** 4 + 6 * u ** 5
        cmd = [pos[i] + (target[i] - pos[i]) * s for i in range(n)]

        try:
            sp.send(encode_record(k + 1, time.time_ns(),
                                  [(int(round(c)), 0, 0, 0, 0) for c in cmd],
                                  mode=args.mode))
        except OSError as e:
            print(f"设点口写失败：{e}", file=sys.stderr)
            rc = 2
            break

        if k % 2 == 0:                         # 100 Hz 读状态（命令口一次一条）
            axes = parse_status(command(cmd_sock, "status"), n)
            p = as_counts(axes, "pos")
            ok, why = guard.check(k * dt, p, cmd)
            if not ok:
                print("保护触发：" + why, file=sys.stderr)
                rc = 1
                break

        while time.monotonic() < t0 + (k + 1) * dt:
            time.sleep(0.0005)

    sp.close()
    if rc == 0:
        print(f"完成 {ticks} 拍（{args.hold_ms} ms），无触发", file=sys.stderr)
    return rc


def dry_run(args, guard):
    """假被控对象：一阶跟随 + 可选故障注入，验证保护逻辑。"""
    n, dt = args.axes, 1.0 / args.hz
    pos = [100000.0] * n
    target = list(pos)
    for spec in args.jog:
        i_s, deg_s = spec.split(":")
        target[int(i_s) - 1] += float(deg_s) * COUNTS_PER_DEG

    print(f"[dry-run] {n} 轴，{args.hold_ms} ms，故障注入={args.fault or '无'}")

    tau = 0.02
    for k in range(int(round(args.hold_ms / 1000.0 * args.hz))):
        u = min(1.0, (k * dt) / 1.0)
        s = 10 * u ** 3 - 15 * u ** 4 + 6 * u ** 5
        cmd = [pos0 + (target[i] - pos0) * s for i, pos0 in
               enumerate([100000.0] * n)]

        # 被控对象
        for i in range(n):
            pos[i] += (cmd[i] - pos[i]) * dt / tau

        if args.fault == "follow_err" and k == 40:
            pos[0] += args.follow_err_deg * 3 * COUNTS_PER_DEG
        if args.fault == "limit" and k == 40:
            pos[1] += 400 * COUNTS_PER_DEG
        if args.fault == "stall":
            if k == 41:
                frozen = pos[0]
            if k > 41:
                pos[0] = frozen                     # 卡死：位置不再变，给定照旧走
        if args.fault == "jump" and k == 40:
            cmd[0] += 20 * COUNTS_PER_DEG

        ok, why = guard.check(k * dt, pos, cmd)
        if not ok:
            print(f"[dry-run] 第 {k} 拍保护触发：{why}")
            return 1
    print("[dry-run] 全程无触发")
    return 0


if __name__ == "__main__":
    sys.exit(main())
