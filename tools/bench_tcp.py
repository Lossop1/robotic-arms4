# -*- coding: utf-8 -*-
"""底部坐标系交互：键盘输入毫米和度，机械臂按底座坐标去。

用户这边只看到三件事：末端在底座系的 (x, y, z) mm、工具自转角 roll 度、误差多少毫米。
内部：底座坐标 → tcp_ik 闭式逆解 → 关节 counts → 200 Hz 设点。

用法（香橙派上，主站已起、state=3）：

    python3 bench_tcp.py --deployment arm3-idle --axes 3

    p                 打印当前位置
    x 400             把 X 设成 400 mm（回车生效）
    +x 20 / -z 10     相对移动（mm）
    roll 90           工具自转角（度）
    home              目标回到当前末端
    q                 打印关节角与计数
    quit

注意：
  - 三个关节现在躺在机械臂上，末端的物理含义要等装配完成才对得上；
    在此之前它是"按模型算出来的点"，用来验证坐标约定和逆解链路。
  - 若某轴方向与模型相反，用 --sign 1,-1,1 翻转；零位偏差用 --offset 修正（度）。
  - 每拍只发位置（CSP），不发前馈；跟随误差超过 --follow-err-mm 就停。
"""
from __future__ import annotations

import argparse
import math
import os
import socket
import struct
import sys
import threading
import time
from pathlib import Path

EMASTER = Path(os.environ.get("EMASTER_SRC", "/home/orangepi/ethercat-master"))
sys.path.insert(0, str(EMASTER / "tools"))
sys.path.insert(0, str(Path(__file__).resolve().parent))
try:
    from setpoint_send import encode_record as _setpoint_send  # noqa: E402
except ImportError:
    _setpoint_send = None
import tcp_ik as T  # noqa: E402

COUNTS_PER_DEG = 16384 * 28 / 360.0

# 主站 wire.h 的记录格式（与 tools/setpoint_send.py 相同）；没有主站源码时用它打包。
_HEADER = struct.Struct("<2sBBHHQQ")
_AXIS = struct.Struct("<bBHiiiii")


def encode_record(seq, ts_ns, axes, mode=8):        # noqa: F811
    """本地实现，签名与 setpoint_send.encode_record 一致。"""
    rec = _HEADER.pack(b"ES", 1, 0, _HEADER.size + _AXIS.size * len(axes), len(axes), seq, ts_ns)
    return rec + b"".join(_AXIS.pack(mode, 0, 0, q, dq, tau, kp, kd)
                          for q, dq, tau, kp, kd in axes)


if _setpoint_send is not None:                      # 有主站源码时优先用它的实现
    encode_record = _setpoint_send


class State:
    def __init__(self, p_mm, roll_deg, q_deg):
        self.lock = threading.Lock()
        self.p = list(p_mm)             # 底座系目标，mm
        self.roll = roll_deg
        self.q_deg = list(q_deg)        # 当前解的关节角（度，模型系）
        self.stop = False
        self.msg = ""


def tcp_on():
    return os.environ.get("BENCH_TCP_TRANSPORT") == "tcp"


def cmd(sock_path, text, timeout=1.0):
    s = socket.socket(socket.AF_INET if tcp_on() else socket.AF_UNIX, socket.SOCK_STREAM)
    s.settimeout(timeout)
    try:
        if tcp_on():
            s.connect(("127.0.0.1", int(os.environ.get("BENCH_TCP_CMD_PORT", "47800"))))
        else:
            s.connect(sock_path)
        s.sendall((text + "\n").encode())
        buf = b""
        while not buf.endswith(b"\n"):
            ch = s.recv(16384)
            if not ch:
                break
            buf += ch
        return buf.decode("utf-8", "replace").strip()
    finally:
        s.close()


def parse_pos(line, n):
    pos = [None] * n
    for part in line.split("|"):
        if len(part) > 3 and part[0] == "a" and part[1].isdigit() and part[2] == ":":
            i = int(part[1]) - 1
            if 0 <= i < n:
                for kv in part[3:].split(","):
                    if kv.startswith("pos="):
                        try:
                            pos[i] = float(kv[4:])
                        except ValueError:
                            pass
    return pos


def apply_line(st, line, n):
    parts = line.strip().split()
    if not parts:
        return ""
    c = parts[0].lower()
    with st.lock:
        if c in ("q", "quit", "exit", "p", "home"):
            pass
        if c in ("x", "y", "z") and len(parts) == 2:
            st.p["xyz".index(c)] = float(parts[1])
            return f"目标 {st.p[0]:+.1f} {st.p[1]:+.1f} {st.p[2]:+.1f} mm  roll {st.roll:+.1f}°"
        if len(c) == 2 and c[0] in "+-" and c[1] in "xyz" and len(parts) == 2:
            i = "xyz".index(c[1])
            st.p[i] += (1 if c[0] == "+" else -1) * float(parts[1])
            return f"目标 {st.p[0]:+.1f} {st.p[1]:+.1f} {st.p[2]:+.1f} mm"
        if c == "roll" and len(parts) == 2:
            st.roll = float(parts[1])
            if n < 4:
                return f"roll {st.roll:+.1f}°（第 4 轴未接，不生效）"
            return f"roll {st.roll:+.1f}°"
        if c in ("quit", "exit"):
            st.stop = True
            return "退出"
        if c == "p":
            return "__P__"
        if c == "q":
            return "__Q__"
        if c == "home":
            return "__HOME__"
        return "命令：x/y/z <mm>、+x/-z <mm>、roll <度>、p、q、home、quit"


def main():
    ap = argparse.ArgumentParser(description="底座系末端交互（CSP）")
    ap.add_argument("--deployment")
    ap.add_argument("--axes", type=int, default=3)
    ap.add_argument("--hz", type=float, default=200.0)
    ap.add_argument("--sign", default="1,1,1,1", help="各轴方向，1/-1")
    ap.add_argument("--offset", default="0,0,0,0", help="各轴零位偏差（度）")
    ap.add_argument("--follow-err-mm", type=float, default=5.0)
    ap.add_argument("--dry-run", action="store_true")
    ap.add_argument("--transport", choices=["unix", "tcp"], default="unix")
    ap.add_argument("--cmd-port", type=int, default=47800)
    ap.add_argument("--sp-port", type=int, default=47801)
    args = ap.parse_args()

    n = args.axes
    sign = [float(v) for v in args.sign.split(",")][:n]
    offset = [float(v) for v in args.offset.split(",")][:n]

    def counts_of(q_deg):
        return [(q_deg[i] * sign[i] + offset[i]) * COUNTS_PER_DEG for i in range(n)]

    def q_of_counts(cnt):
        return [(cnt[i] / COUNTS_PER_DEG - offset[i]) * sign[i] for i in range(n)]

    if args.dry_run:
        return dry_run(args, n, counts_of, q_of_counts)

    if args.transport == "unix" and not args.deployment:
        print("unix 传输需要 --deployment", file=sys.stderr)
        return 2
    if args.transport == "tcp":
        os.environ["BENCH_TCP_TRANSPORT"] = "tcp"
        os.environ["BENCH_TCP_CMD_PORT"] = str(args.cmd_port)
        cmd_sock = "127.0.0.1"
        sp_sock = "127.0.0.1"
    else:
        cmd_sock = f"/tmp/emaster-{args.deployment}.sock"
        sp_sock = f"/tmp/emaster-{args.deployment}-sp.sock"
    if args.transport == "unix" and not Path(sp_sock).exists():
        print(f"设点口不存在：{sp_sock}", file=sys.stderr)
        return 2

    cnt0 = parse_pos(cmd(cmd_sock, "status"), n)
    if any(v is None for v in cnt0):
        print("读不到位置", file=sys.stderr)
        return 2
    q0 = q_of_counts(cnt0)
    q4 = list(q0) + [0.0] * max(0, 4 - n)
    p0 = T.fk([math.radians(v) for v in q4])

    st = State([v * 1000 for v in p0], math.degrees(q4[3]) if n > 3 else 0.0, q4)
    print(f"当前末端 {st.p[0]:+.1f} {st.p[1]:+.1f} {st.p[2]:+.1f} mm"
          f"（底座系，模型推算；{n} 轴在动）")

    def stdin_loop():
        for line in sys.stdin:
            msg = apply_line(st, line, n)
            with st.lock:
                if msg == "__P__":
                    q = [math.radians(v) for v in st.q_deg]
                    p = T.fk(q)
                    print(f"目标 {st.p[0]:+.1f} {st.p[1]:+.1f} {st.p[2]:+.1f} mm,"
                          f" 解出末端 {p[0]*1000:+.1f} {p[1]*1000:+.1f} {p[2]*1000:+.1f} mm,"
                          f" roll {st.roll:+.1f}°", flush=True)
                elif msg == "__Q__":
                    print("关节(度) " + " ".join(f"{v:+8.2f}" for v in st.q_deg[:n]), flush=True)
                elif msg == "__HOME__":
                    q = [math.radians(v) for v in st.q_deg]
                    p = T.fk(q)
                    st.p = [v * 1000 for v in p]
                    print(f"目标回到当前末端 {st.p[0]:+.1f} {st.p[1]:+.1f} {st.p[2]:+.1f} mm",
                          flush=True)
                elif msg:
                    print(msg, flush=True)
            if st.stop:
                return

    threading.Thread(target=stdin_loop, daemon=True).start()

    sp = socket.socket(socket.AF_INET if args.transport == "tcp" else socket.AF_UNIX,
                       socket.SOCK_STREAM if args.transport == "tcp" else socket.SOCK_SEQPACKET)
    sp.connect(("127.0.0.1", args.sp_port) if args.transport == "tcp" else sp_sock)
    dt = 1.0 / args.hz
    t0 = time.monotonic()
    q_cmd = list(st.q_deg)
    k = 0
    rc = 0
    last_print = 0.0

    while not st.stop:
        with st.lock:
            p_tgt = [v / 1000.0 for v in st.p]
            roll = math.radians(st.roll)
        reason = T.workspace_reason(p_tgt)
        res = T.ik(p_tgt, roll=roll, q_ref=[math.radians(v) for v in q_cmd])
        if not res["ok"]:
            with st.lock:
                st.msg = res["reason"]
            print("拒绝目标：" + res["reason"], flush=True)
            # 目标退回当前解，避免每拍重算
            q_now = [math.radians(v) for v in q_cmd]
            p_now = T.fk(q_now)
            with st.lock:
                st.p = [v * 1000 for v in p_now]
            res = T.ik(p_now, roll=roll, q_ref=q_now)
            if not res["ok"]:
                print("当前位姿也解不出来，停。", flush=True)
                break

        q_new = [math.degrees(v) for v in res["q"]]
        # 100 ms 内线性过渡到新解（200 Hz 下 20 拍）
        step = 20
        for _ in range(step):
            if st.stop:
                break
            a = 1.0 / step
            q_cmd = [q_cmd[i] + (q_new[i] - q_cmd[i]) * a for i in range(4)]
            cnt = [int(round(c)) for c in counts_of(q_cmd[:n])]
            sp.send(encode_record(k + 1, time.time_ns(),
                                  [(c, 0, 0, 0, 0) for c in cnt], mode=8))
            k += 1
            while time.monotonic() < t0 + k * dt:
                time.sleep(0.0005)
            if k % 10 == 0:
                pos = parse_pos(cmd(cmd_sock, "status"), n)
                if all(v is not None for v in pos):
                    q_act = q_of_counts(pos)
                    qa = [math.radians(v) for v in q_act] + [0.0] * max(0, 4 - n)
                    p_act = T.fk(qa)
                    with st.lock:
                        st.q_deg = q_cmd
                    err = math.dist([v * 1000 for v in p_act], st.p)
                    if err > args.follow_err_mm:
                        print(f"停：末端误差 {err:.1f} mm 超过 {args.follow_err_mm} mm", flush=True)
                        st.stop = True
                    if time.monotonic() - last_print > 0.5:
                        last_print = time.monotonic()
                        print(f"末端 {p_act[0]*1000:+7.1f} {p_act[1]*1000:+7.1f} {p_act[2]*1000:+7.1f}"
                              f" mm  误差 {err:5.1f} mm  奇异 {T.singular_margin(qa):.2f}", flush=True)

    sp.close()
    if rc == 0:
        print("结束", flush=True)
    return rc


def dry_run(args, n, counts_of, q_of_counts):
    """不开主站：把命令串走一遍解析 + 逆解，检查坐标约定与拒绝逻辑。"""
    st = State([0.0, 0.0, 0.0], 0.0, [0.0, 0.0, 0.0, 0.0])
    p0 = T.fk([0.0, 0.0, 0.0, 0.0])
    st.p = [v * 1000 for v in p0]
    print(f"零位末端（模型）{st.p[0]:+.1f} {st.p[1]:+.1f} {st.p[2]:+.1f} mm")
    for line in ("+x 20", "+y 10", "+z -5", "roll 30", "x 600", "y 400", "home"):
        msg = apply_line(st, line, n)
        with st.lock:
            p_tgt = [v / 1000.0 for v in st.p]
            roll = math.radians(st.roll)
        res = T.ik(p_tgt, roll=roll, q_ref=[math.radians(v) for v in st.q_deg])
        tag = "ok" if res["ok"] else res["reason"]
        print(f"> {line:8s} 目标 {st.p[0]:+7.1f} {st.p[1]:+7.1f} {st.p[2]:+7.1f} mm  {tag}")
        if res["ok"]:
            st.q_deg = [math.degrees(v) for v in res["q"]]
    return 0


if __name__ == "__main__":
    sys.exit(main())
