# -*- coding: utf-8 -*-
"""高上层机器人链路（RobotLink）：只讲 IPC v1 语义，不碰现场总线。

    link = UdpRobotLink(profile, cmd_port=47850)
    link.connect(); link.enable(); link.hold(0.5)
    link.jog(axis=1, deg=2.0); link.disable()

它不知道 emaster、不知道驱动器、不解析 status 文本行。
真机/仿真的差异全部在实时层适配器里（`tools/rt_ref.py` 是 Phase 0 的参考实现）。
"""
from __future__ import annotations

import socket
import sys
import time
from dataclasses import dataclass, field
from pathlib import Path

ROOT = next((p for p in Path(__file__).resolve().parents if (p / ".git").exists()),
            Path(__file__).resolve().parent)
sys.path.insert(0, str(ROOT / "contracts" / "ipc" / "v1"))
sys.path.insert(0, str(Path(__file__).resolve().parent))

import ipc_v1 as ipc  # noqa: E402
from robot_profile import RobotProfile  # noqa: E402


class LinkError(RuntimeError):
    pass


@dataclass
class RobotState:
    state: str = "init"
    enabled: bool = False
    pos_counts: list[int] = field(default_factory=list)
    target_counts: list[int] = field(default_factory=list)
    fault_code: int = 0
    cmd_age_us: int = 0
    deadline_miss: int = 0
    cycle: int = 0
    t_mono_ns: int = 0

    def copy(self) -> "RobotState":
        return RobotState(self.state, self.enabled, list(self.pos_counts),
                          list(self.target_counts), self.fault_code,
                          self.cmd_age_us, self.deadline_miss, self.cycle,
                          self.t_mono_ns)


class UdpRobotLink:
    """IPC v1 的 UDP 客户端；命令 50 Hz，遥测按实时层节奏收。"""

    def __init__(self, profile: RobotProfile, cmd_port=47850, host="127.0.0.1",
                 timeout=3.0):
        self.profile = profile
        self.n = profile.n
        self.cpd = profile.counts_per_deg
        self.addr = (host, int(cmd_port))
        self.timeout = timeout
        self.sock = None
        self.seq = 0
        self.state = RobotState()
        self.samples: list[tuple[float, RobotState]] = []
        self.events: list[dict] = []
        self._connected = False
        self._hello = None
        self._target = None
        self.decode_errors = 0

    # ------------------------------------------------------------ 连接
    def connect(self):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("0.0.0.0", 0))
        self.sock.settimeout(0.01)
        deadline = time.monotonic() + self.timeout
        while time.monotonic() < deadline:
            self._send(ipc.CMD_HEARTBEAT, q=[0] * self.n)
            self._drain(0.05)
            if self._connected and self.state.pos_counts:
                self._target = list(self.state.pos_counts)
                return
        raise LinkError("连接超时：没有收到 hello/telemetry")

    def _check_hello(self, msg):
        if not (msg["min_version"] <= ipc.VERSION <= msg["max_version"]):
            raise LinkError(f"IPC 版本不兼容：RT 支持 "
                            f"{msg['min_version']}..{msg['max_version']}")
        if msg["schema_hash"] != ipc.schema_hash():
            raise LinkError("IPC schema_hash 不匹配")
        if msg["max_axes"] < self.n:
            raise LinkError(f"RT 最多 {msg['max_axes']} 轴，本机要 {self.n}")
        self._hello = msg

    # ------------------------------------------------------------ 收发
    def _send(self, flags, q=None):
        if self.sock is None:
            raise LinkError("未连接")
        if q is None:
            q = self._target if self._target is not None else [0] * self.n
        msg = dict(type="command", seq=self.seq, t_mono_ns=time.monotonic_ns(),
                   flags=int(flags),
                   axes=[dict(q_cmd_counts=int(round(c)), mode=8) for c in q])
        self.sock.sendto(ipc.encode(msg), self.addr)
        self.seq = (self.seq + 1) & 0xFFFFFFFF

    def _drain(self, seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            try:
                data, _ = self.sock.recvfrom(4096)
            except socket.timeout:
                continue
            except OSError:
                return
            try:
                msg = ipc.decode(data)
            except ipc.IpcError:
                self.decode_errors += 1
                continue
            self._handle(msg)

    def _handle(self, msg):
        typ = msg["type"]
        if typ == "hello":
            self._check_hello(msg)
            self._connected = True
        elif typ == "telemetry":
            info = msg["info"]
            axes = msg["axes"]
            self.state = RobotState(
                state=ipc.STATE_NAMES.get(info["state"], "unknown"),
                enabled=info["state"] == ipc.STATE_ENABLED,
                pos_counts=[a["pos_counts"] for a in axes],
                target_counts=[a["target_counts"] for a in axes],
                fault_code=info["fault_code"],
                cmd_age_us=info["cmd_age_us"],
                deadline_miss=info["deadline_miss"],
                cycle=info["cycle"],
                t_mono_ns=msg["t_mono_ns"])
            self.samples.append((time.monotonic(), self.state.copy()))
            if not self._connected:
                self._connected = True
        elif typ == "event":
            self.events.append(msg)

    # ------------------------------------------------------------ 高层动作
    def status(self) -> RobotState:
        return self.state

    def position_deg(self) -> list[float]:
        if len(self.state.pos_counts) != self.n:
            raise LinkError("还没有有效位置")
        return self.profile.joints_counts(self.state.pos_counts)

    def _wait_state(self, want, timeout=3.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if self.state.state == want:
                return
            if self.state.state in ("fault", "estop"):
                raise LinkError(f"实时层进入 {self.state.state}，fault=0x{self.state.fault_code:04x}")
            self._send(ipc.CMD_ENABLE if want == "enabled" else 0)
            self._drain(0.02)
        raise LinkError(f"等待状态 {want} 超时（当前 {self.state.state}）")

    def enable(self, timeout=3.0):
        self._wait_state("enabled", timeout)

    def hold(self, seconds):
        n = max(1, int(seconds * 50))
        for _ in range(n):
            self._send(ipc.CMD_ENABLE)
            self._drain(0.02)

    def _wait_near(self, axis, goal_deg, tol=0.1, hold_s=0.0, timeout=3.0):
        """保持使能并等它真正停稳；驱动器梯形限速下固定等 0.3 s 不够。

        hold_s > 0 表示必须连续在容差内保持这么久才返回，避免停在瞬态相位。
        """
        deadline = time.monotonic() + timeout
        stable_since = None
        last = None
        while time.monotonic() < deadline:
            self._send(ipc.CMD_ENABLE)
            self._drain(0.02)
            if self.state.state in ("fault", "estop"):
                raise LinkError(f"运动中进入 {self.state.state}，"
                                f"fault=0x{self.state.fault_code:04x}")
            pos = self.position_deg()
            cur = pos[axis]
            now = time.monotonic()
            stable = abs(cur - goal_deg) <= tol and (
                last is None or abs(cur - last) <= 0.01)
            if stable:
                if stable_since is None:
                    stable_since = now
                elif now - stable_since >= hold_s:
                    return True
            else:
                stable_since = None
            last = cur
        return False

    def jog(self, axis, deg, seconds=0.5, settle_tol_deg=0.1,
            settle_hold_s=0.0):
        if not (1 <= axis <= self.n):
            raise LinkError(f"轴 {axis} 不在这台机器上")
        i = axis - 1
        q0 = self.position_deg()
        q_goal = list(q0)
        q_goal[i] += float(deg)
        c0 = self.profile.counts(q0)
        cg = self.profile.counts(q_goal)
        n = max(2, int(seconds * 50))
        for k in range(1, n + 1):
            u = k / n
            s = 10 * u ** 3 - 15 * u ** 4 + 6 * u ** 5
            self._target = [c0[j] + (cg[j] - c0[j]) * s for j in range(self.n)]
            self._send(ipc.CMD_ENABLE)
            self._drain(0.02)
        self._target = cg
        if not self._wait_near(i, q_goal[i], tol=settle_tol_deg,
                               hold_s=settle_hold_s):
            print(f"注意：J{axis} 3 s 内未到 {q_goal[i]:.3f}°（当前 "
                  f"{self.position_deg()[i]:.3f}°）")
        return self.position_deg()[i] - q0[i]

    def disable(self, timeout=2.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            self._send(0)
            self._drain(0.02)
            if self.state.state == "idle":
                return
        raise LinkError(f"回 IDLE 超时（当前 {self.state.state}）")

    def close(self):
        if self.sock is not None:
            try:
                self.sock.close()
            finally:
                self.sock = None
