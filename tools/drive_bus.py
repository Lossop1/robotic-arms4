# -*- coding: utf-8 -*-
"""驱动总线抽象：命令口（status / sdo_read）与设点口（位置流）。

两种实现都满足同一个协议：
  UnixEtherCATBus  香橙派上的真主站，AF_UNIX + SEQPACKET
  TcpBus           Windows/仿真的假主站（sim_master.py），127.0.0.1 两个端口

上层（Arm / bench_capture）只调用 status() / send() / sdo_read()，
换传输、换主站都不用改运动逻辑。纯标准库。
"""
from __future__ import annotations

import os
import re
import socket
import struct
import time
from pathlib import Path
from typing import Protocol, runtime_checkable

_HEADER = struct.Struct("<2sBBHHQQ")
_AXIS = struct.Struct("<bBHiiiii")


# --------------------------------------------------------------------- 设点帧
def encode_record(seq, ts_ns, axes, mode=8):
    """axes: [(q, dq, tau, kp, kd), ...]，单位 counts / counts·s⁻¹ / ..."""
    rec = _HEADER.pack(b"ES", 1, 0, _HEADER.size + _AXIS.size * len(axes),
                       len(axes), seq, ts_ns)
    return rec + b"".join(_AXIS.pack(mode, 0, 0, q, dq, tau, kp, kd)
                          for q, dq, tau, kp, kd in axes)


def encode_counts(seq, ts_ns, counts, mode=8):
    return encode_record(seq, ts_ns, [(int(round(c)), 0, 0, 0, 0) for c in counts],
                         mode=mode)


# --------------------------------------------------------------------- 状态行
def parse_status(line, n):
    """主站 status 行 → {top, axes, pos, enabled, state, wkc, wkc_expect}。"""
    top, axes = {}, [{} for _ in range(n)]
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
        elif "=" in part:
            for kv in re.split(r"[ ,]+", part):
                if "=" in kv:
                    k, v = kv.split("=", 1)
                    try:
                        top[k] = float(v)
                    except ValueError:
                        top[k] = v
    pos = [a.get("pos") for a in axes]
    return dict(top=top, axes=axes, pos=pos,
                enabled=bool(top.get("enabled", 0)),
                state=int(top.get("state", 0)),
                wkc=top.get("wkc"), wkc_expect=top.get("wkc_expect"))


def _recv_until_newline(sock, timeout):
    sock.settimeout(timeout)
    buf = b""
    t0 = time.time()
    while time.time() - t0 < timeout:
        try:
            ch = sock.recv(8192)
        except socket.timeout:
            break
        except OSError:
            break
        if not ch:
            break
        buf += ch
        if buf.endswith(b"\n"):
            break
    return buf.decode("utf-8", "replace").strip()


def command_cmd(sock_path, cmd, timeout=1.0):
    """一次性 AF_UNIX 命令（bench_traj 等历史调用方）。"""
    s = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    try:
        s.connect(sock_path)
        s.sendall((cmd + "\n").encode())
        return _recv_until_newline(s, timeout)
    except OSError:
        return ""
    finally:
        s.close()


@runtime_checkable
class DriveBus(Protocol):
    n: int

    def open(self) -> None: ...
    def close(self) -> None: ...
    def status(self) -> dict: ...
    def send(self, seq, ts_ns, counts, mode=8) -> None: ...
    def command(self, cmd, timeout=1.0) -> str: ...
    def sdo_read(self, slave, obj, sub=0) -> int | None: ...


# --------------------------------------------------------------------- 实现
class _BusBase:
    n: int
    sp = None

    def status(self):
        reply = self.command("status", timeout=2.0)
        return parse_status(reply, self.n)

    def send(self, seq, ts_ns, counts, mode=8):
        if self.sp is None:
            raise RuntimeError("总线未打开：先调用 open()")
        self._send(encode_counts(seq, ts_ns, counts, mode))

    def sdo_read(self, slave, obj, sub=0):
        r = self.command("sdo_read %d %s %d" % (slave, obj, sub), timeout=1.0)
        if not r:
            raise ConnectionError("sdo_read 无响应")
        m = re.search(r"(?:^|[|,\s])u=(-?\d+)", r)
        if m:
            return int(m.group(1))
        return None

    def close(self):
        sp, self.sp = self.sp, None
        if sp is not None:
            try:
                sp.close()
            except OSError:
                pass


class UnixEtherCATBus(_BusBase):
    def __init__(self, deployment, n):
        if not deployment:
            raise ValueError("unix 传输需要 deployment")
        self.n = n
        self.deployment = deployment
        self.cmd_path = f"/tmp/emaster-{deployment}.sock"
        self.sp_path = f"/tmp/emaster-{deployment}-sp.sock"

    def open(self):
        if not Path(self.sp_path).exists():
            raise SystemExit(f"设点口不存在：{self.sp_path}（主站要以 EMASTER_SETPOINT=1 起）")
        self.sp = socket.socket(socket.AF_UNIX, socket.SOCK_SEQPACKET)
        self.sp.connect(self.sp_path)

    def _send(self, payload):
        self.sp.send(payload)

    def command(self, cmd, timeout=1.0):
        s = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        try:
            s.connect(self.cmd_path)
            s.sendall((cmd + "\n").encode())
            return _recv_until_newline(s, timeout)
        except OSError:
            return ""
        finally:
            s.close()


class TcpBus(_BusBase):
    def __init__(self, n, cmd_port=None, sp_port=None, host="127.0.0.1"):
        self.n = n
        self.host = host
        self.cmd_port = int(cmd_port or os.environ.get("ARM_CMD_PORT", "47800"))
        self.sp_port = int(sp_port or os.environ.get("ARM_SP_PORT", "47801"))

    def open(self):
        self.sp = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.sp.connect((self.host, self.sp_port))

    def _send(self, payload):
        self.sp.sendall(payload)

    def command(self, cmd, timeout=1.0):
        s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        try:
            s.connect((self.host, self.cmd_port))
            s.sendall((cmd + "\n").encode())
            return _recv_until_newline(s, timeout)
        except OSError:
            return ""
        finally:
            s.close()
