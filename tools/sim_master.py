# -*- coding: utf-8 -*-
"""假主站：在香橙派上顶替真主站的两个 socket，用来在没装配、没通电时验证客户端。

实现的是主站设点口/命令口的最小可用子集：
  /tmp/emaster-<DEP>-sp.sock   SOCK_SEQPACKET，只写不回，按主站 wire.h 的记录格式解包
  /tmp/emaster-<DEP>.sock      SOCK_STREAM，文本命令，目前只答 `status`

被控对象是三个一阶环节（时间常数 --tau），位置从目标值跟随，
所以它测的是"客户端 -> 记录格式 -> 目标 -> 读回 -> 显示"这条链，
测不到真实的动力学、延迟、齿隙。

用法：
    python3 sim_master.py --deployment sim3 --axes 3 &
    python3 bench_tcp.py --deployment sim3 --axes 3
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

HEADER = struct.Struct("<2sBBHHQQ")
AXIS = struct.Struct("<bBHi i i i i".replace(" ", ""))
COUNTS_PER_DEG = 16384 * 28 / 360.0


class Plant:
    def __init__(self, n, tau=0.02, dt=0.001):
        self.n = n
        self.tau = tau
        self.dt = dt
        self.pos = [0.0] * n
        self.target = [0.0] * n
        self.lock = threading.Lock()
        self.records = 0
        self.cycles = 0
        self.seq_last = 0
        self.state = 3          # 3 = 未使能（等第一条设点才进 4）
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        t0 = time.monotonic()
        while True:
            with self.lock:
                for i in range(self.n):
                    self.pos[i] += (self.target[i] - self.pos[i]) * self.dt / self.tau
            self.cycles += 1
            t_next = t0 + self.cycles * self.dt
            d = t_next - time.monotonic()
            if d > 0:
                time.sleep(d)

    def feed(self, payload):
        if len(payload) < HEADER.size:
            return
        magic, ver, _r, rec_bytes, axis_count, seq, _t = HEADER.unpack_from(payload, 0)
        if magic != b"ES" or ver != 1:
            return
        n = min(axis_count, self.n)
        with self.lock:
            for i in range(n):
                off = HEADER.size + i * AXIS.size
                mode, flags, _res, q, dq, tau, kp, kd = AXIS.unpack_from(payload, off)
                self.target[i] = float(q)
            self.records += 1
            self.seq_last = seq
            self.state = 4

    def status(self):
        with self.lock:
            pos = list(self.pos)
            tgt = list(self.target)
        parts = [f"OK|state={self.state} cycle={self.cycles} axes={self.n} "
                 f"enabled={1 if self.state == 4 else 0} completed=0,"
                 f"wkc={3*self.n},wkc_expect={3*self.n},wkc_err=0,no_frame=0,"
                 f"over_budget=0,deadline_missed=0,rejected=0,tgt_age_ms=0"]
        for i in range(self.n):
            parts.append(
                f"a{i+1}:pos={int(round(pos[i]))},vel=0,torque=0,"
                f"status=0x{(0x1237 if self.state == 4 else 0x1231):04x},"
                f"target_pos={int(round(tgt[i]))},planned={int(round(tgt[i]))},"
                f"err=0x0000,state={self.state},mode=8")
        return "|".join(parts) + "\n"


def serve_status(path, plant, stop):
    try:
        os.unlink(path)
    except FileNotFoundError:
        pass
    srv = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    srv.bind(path)
    srv.listen(8)
    srv.settimeout(0.2)
    while not stop.is_set():
        try:
            conn, _ = srv.accept()
        except socket.timeout:
            continue
        with conn:
            try:
                conn.settimeout(1.0)
                data = conn.recv(256).decode("utf-8", "replace").strip()
            except OSError:
                continue
            if data.startswith("status"):
                conn.sendall(plant.status().encode())
    srv.close()
    try:
        os.unlink(path)
    except FileNotFoundError:
        pass


def serve_setpoint(path, plant, stop):
    try:
        os.unlink(path)
    except FileNotFoundError:
        pass
    srv = socket.socket(socket.AF_UNIX, socket.SOCK_SEQPACKET)
    srv.bind(path)
    srv.listen(4)
    srv.settimeout(0.2)
    while not stop.is_set():
        try:
            conn, _ = srv.accept()
        except socket.timeout:
            continue
        conn.settimeout(0.5)
        while not stop.is_set():
            try:
                payload = conn.recv(4096)
            except socket.timeout:
                continue
            except OSError:
                break
            if not payload:
                break
            plant.feed(payload)
        conn.close()
    srv.close()
    try:
        os.unlink(path)
    except FileNotFoundError:
        pass


def main():
    ap = argparse.ArgumentParser(description="假主站（客户端联调用）")
    ap.add_argument("--deployment", default="sim3")
    ap.add_argument("--axes", type=int, default=3)
    ap.add_argument("--tau", type=float, default=0.02)
    ap.add_argument("--seconds", type=float, default=30.0)
    args = ap.parse_args()

    plant = Plant(args.axes, tau=args.tau)
    stop = threading.Event()
    cmd_sock = f"/tmp/emaster-{args.deployment}.sock"
    sp_sock = f"/tmp/emaster-{args.deployment}-sp.sock"

    ths = [threading.Thread(target=serve_status, args=(cmd_sock, plant, stop), daemon=True),
           threading.Thread(target=serve_setpoint, args=(sp_sock, plant, stop), daemon=True)]
    for t in ths:
        t.start()
    for _ in range(50):
        if os.path.exists(cmd_sock) and os.path.exists(sp_sock):
            break
        time.sleep(0.05)
    print(f"假主站就绪：{cmd_sock} / {sp_sock}（{args.axes} 轴，tau={args.tau*1000:.0f} ms）",
          file=sys.stderr, flush=True)

    t_end = time.monotonic() + args.seconds
    try:
        while time.monotonic() < t_end:
            time.sleep(0.5)
    except KeyboardInterrupt:
        pass
    stop.set()
    time.sleep(0.4)
    with plant.lock:
        print(f"收到记录 {plant.records} 条，最后 seq={plant.seq_last}，"
              f"仿真周期 {plant.cycles}，末位置 "
              + " ".join(f"{p:.0f}" for p in plant.pos), file=sys.stderr, flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
