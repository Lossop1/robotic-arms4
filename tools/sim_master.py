# -*- coding: utf-8 -*-
"""假主站：顶替真主站的两个通道，用来在没有装配/通电时驱动客户端。

两种被控对象：
  --plant lag      每轴一阶环节（pos += (target-pos)*dt/tau）。只验证接口与格式。
  --plant mujoco   MuJoCo 刚体模型 + 位置执行器。验证运动学/动力学这一侧，
                   与客户端代码完全独立（模型来自 URDF/MJCF，不是自己写的积分）。

两种传输：
  --transport unix （默认，香橙派上）socket 路径 /tmp/emaster-<DEP>.sock 与 -sp.sock
  --transport tcp  Windows 上没有 AF_UNIX，改走 127.0.0.1 的两个端口

用法（Windows，物理仿真）：
    python tools/sim_master.py --plant mujoco --transport tcp
    python tools/bench_tcp.py --transport tcp --axes 3
"""
from __future__ import annotations

import argparse
import os
import socket
import struct
import sys
import threading
import time

HEADER = struct.Struct("<2sBBHHQQ")
AXIS = struct.Struct("<bBHiiiii")
COUNTS_PER_DEG = 16384 * 28 / 360.0
RAD_PER_COUNT = 1.0 / (COUNTS_PER_DEG * 180.0 / 3.141592653589793)


class LagPlant:
    """一阶跟随。"""

    def __init__(self, n, tau=0.02):
        self.n = n
        self.tau = tau
        self.pos = [0.0] * n
        self.target = [0.0] * n

    def set_target(self, counts):
        for i, c in enumerate(counts[: self.n]):
            self.target[i] = c

    def advance(self, dt):
        for i in range(self.n):
            self.pos[i] += (self.target[i] - self.pos[i]) * dt / self.tau

    def get_pos(self):
        return list(self.pos)


class MjPlant:
    """MuJoCo：位置执行器 + 刚体动力学。目标/输出都是 counts。"""

    def __init__(self, mjcf, n=3, substeps=8, kp=30000.0, kv=300.0):
        import mujoco
        self.mj = mujoco
        self.model = mujoco.MjModel.from_xml_path(str(mjcf))
        self.data = mujoco.MjData(self.model)
        self.n = min(n, self.model.nu)
        self.dt = float(self.model.opt.timestep)
        self.substeps = max(1, int(round(0.001 / self.dt)))  # 每 1 ms 推进 substeps 次
        self.target = [0.0] * self.n
        # 位置执行器改成本文这个 kp/kv：MJCF 里默认的 kp 太小，重力下垂会有 9 mm 的稳态误差，
        # 而真机 CSP 是带积分的硬位置环，不该有这种静差。
        for i in range(self.model.nu):
            self.model.actuator_gainprm[i, 0] = kp
            self.model.actuator_biasprm[i, 1] = -kp
            self.model.actuator_biasprm[i, 2] = -kv
        mujoco.mj_forward(self.model, self.data)
        # 初始就保持在当前位形，避免客户端连上之前先被重力压下去
        for i in range(self.n):
            self.data.ctrl[i] = self.data.qpos[i]
            self.target[i] = self.data.qpos[i] / RAD_PER_COUNT

    def set_target(self, counts):
        for i, c in enumerate(counts[: self.n]):
            self.target[i] = c
            self.data.ctrl[i] = c * RAD_PER_COUNT

    def advance(self, _dt=0.001):
        for _ in range(self.substeps):
            self.mj.mj_step(self.model, self.data)

    def get_pos(self):
        q = [float(self.data.qpos[i]) for i in range(self.n)]
        return [v / RAD_PER_COUNT for v in q]


class Server:
    def __init__(self, args):
        self.args = args
        self.plant = (MjPlant(args.mjcf, args.axes) if args.plant == "mujoco"
                      else LagPlant(args.axes, args.tau))
        self.lock = threading.Lock()
        self.stop = threading.Event()
        self.records = 0
        self.seq_last = 0
        self.state = 3
        self.cycles = 0

    # ---------------------------------------------------------------- 状态行
    def status(self):
        with self.lock:
            pos = self.plant.get_pos()
            tgt = list(getattr(self.plant, "target", [0.0] * self.args.axes))
        n = len(pos)
        parts = [f"OK|state={self.state} cycle={self.cycles} axes={n} "
                 f"enabled={1 if self.state == 4 else 0} completed=0,"
                 f"wkc={3*n},wkc_expect={3*n},wkc_err=0,no_frame=0,"
                 f"over_budget=0,deadline_missed=0,rejected=0,tgt_age_ms=0"]
        for i in range(n):
            parts.append(
                f"a{i+1}:pos={int(round(pos[i]))},vel=0,torque=0,"
                f"status=0x{(0x1237 if self.state == 4 else 0x1231):04x},"
                f"target_pos={int(round(tgt[i]))},planned={int(round(tgt[i]))},"
                f"err=0x0000,state={self.state},mode=8")
        return "|".join(parts) + "\n"

    # ---------------------------------------------------------------- 设点
    def feed(self, buf):
        """buf 可能含多条记录；返回剩余未消费的字节。"""
        while len(buf) >= HEADER.size:
            magic, ver, _r, rec_bytes, axis_count, seq, _t = HEADER.unpack_from(buf, 0)
            if magic != b"ES" or ver != 1 or rec_bytes > 4096:
                return b""
            if len(buf) < rec_bytes:
                return buf
            n = min(axis_count, self.args.axes)
            counts = []
            for i in range(n):
                off = HEADER.size + i * AXIS.size
                _mode, _flags, _res, q, _dq, _tau, _kp, _kd = AXIS.unpack_from(buf, off)
                counts.append(float(q))
            with self.lock:
                self.plant.set_target(counts)
                self.records += 1
                self.seq_last = seq
                self.state = 4
            buf = buf[rec_bytes:]
        return buf

    # ---------------------------------------------------------------- 时钟
    def clock(self):
        t0 = time.monotonic()
        while not self.stop.is_set():
            with self.lock:
                self.plant.advance(0.001)
                self.cycles += 1
            t_next = t0 + self.cycles * 0.001
            d = t_next - time.monotonic()
            if d > 0:
                time.sleep(d)

    # ---------------------------------------------------------------- 两个通道
    def serve_cmd(self, listener):
        listener.settimeout(0.2)
        while not self.stop.is_set():
            try:
                conn, _ = listener.accept()
            except socket.timeout:
                continue
            except OSError:
                break
            with conn:
                try:
                    conn.settimeout(1.0)
                    data = conn.recv(256).decode("utf-8", "replace").strip()
                except OSError:
                    continue
                if data.startswith("status"):
                    try:
                        conn.sendall(self.status().encode())
                    except OSError:
                        pass

    def serve_sp(self, listener):
        listener.settimeout(0.2)
        while not self.stop.is_set():
            try:
                conn, _ = listener.accept()
            except socket.timeout:
                continue
            except OSError:
                break
            buf = b""
            conn.settimeout(0.5)
            while not self.stop.is_set():
                try:
                    chunk = conn.recv(4096)
                except socket.timeout:
                    continue
                except OSError:
                    break
                if not chunk:
                    break
                buf += chunk
                buf = self.feed(buf)
            conn.close()


def main():
    ap = argparse.ArgumentParser(description="假主站（接口 / MuJoCo 两种被控对象）")
    ap.add_argument("--deployment", default="sim3")
    ap.add_argument("--axes", type=int, default=3)
    ap.add_argument("--plant", choices=["lag", "mujoco"], default="lag")
    ap.add_argument("--mjcf", default="data/models/r4_urdf/urdf/r4_mjcf.xml")
    ap.add_argument("--tau", type=float, default=0.02)
    ap.add_argument("--transport", choices=["unix", "tcp"], default="unix")
    ap.add_argument("--cmd-port", type=int, default=47800)
    ap.add_argument("--sp-port", type=int, default=47801)
    ap.add_argument("--seconds", type=float, default=30.0)
    args = ap.parse_args()

    srv = Server(args)
    threading.Thread(target=srv.clock, daemon=True).start()

    if args.transport == "unix":
        cmd_path = f"/tmp/emaster-{args.deployment}.sock"
        sp_path = f"/tmp/emaster-{args.deployment}-sp.sock"
        for p in (cmd_path, sp_path):
            try:
                os.unlink(p)
            except FileNotFoundError:
                pass
        l_cmd = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        l_cmd.bind(cmd_path)
        l_cmd.listen(8)
        l_sp = socket.socket(socket.AF_UNIX, socket.SOCK_SEQPACKET)
        l_sp.bind(sp_path)
        l_sp.listen(4)
        where = f"{cmd_path} / {sp_path}"
    else:
        l_cmd = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        l_cmd.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        l_cmd.bind(("127.0.0.1", args.cmd_port))
        l_cmd.listen(8)
        l_sp = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        l_sp.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        l_sp.bind(("127.0.0.1", args.sp_port))
        l_sp.listen(4)
        where = f"tcp {args.cmd_port} / {args.sp_port}"

    print(f"假主站就绪 [{where}]  plant={args.plant}  axes={args.axes}", file=sys.stderr, flush=True)
    threading.Thread(target=srv.serve_cmd, args=(l_cmd,), daemon=True).start()
    threading.Thread(target=srv.serve_sp, args=(l_sp,), daemon=True).start()

    try:
        time.sleep(args.seconds)
    except KeyboardInterrupt:
        pass
    srv.stop.set()
    time.sleep(0.3)
    print(f"收到记录 {srv.records} 条，最后 seq={srv.seq_last}，周期 {srv.cycles}，"
          f"末位置 " + " ".join(f"{p:.0f}" for p in srv.plant.get_pos()),
          file=sys.stderr, flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
