# -*- coding: utf-8 -*-
"""Phase 0 参考实时层（NOT production）。

实现 IPC v1 的实时侧语义（状态机 / 看门狗 / 故障 / 遥测），
通过 `DriveBus` 适配 emaster（unix）或 sim_master（tcp）。

    python tools/rt_ref.py --transport tcp --axes 3 --cmd-port 47850

它只用于验证契约与 Python 高上层；C++ 实时层落地后由同一组契约测试替换。
"""
from __future__ import annotations

import argparse
import socket
import sys
import time
from pathlib import Path

ROOT = next((p for p in Path(__file__).resolve().parents if (p / ".git").exists()),
            Path(__file__).resolve().parent)
sys.path.insert(0, str(ROOT / "contracts" / "ipc" / "v1"))
sys.path.insert(0, str(Path(__file__).resolve().parent))

import ipc_v1 as ipc  # noqa: E402
from drive_bus import TcpBus, UnixEtherCATBus  # noqa: E402
from robot_profile import DEFAULT_PROFILE, RobotProfile  # noqa: E402


def _int(v, default=0):
    if v is None:
        return default
    if isinstance(v, str):
        try:
            return int(v, 0)
        except ValueError:
            return default
    return int(round(v))


def status_to_telemetry(st, n, seq, t_mono_ns, cycle, state_code, fault,
                        deadline_miss, cmd_age_us):
    """驱动状态 → IPC v1 telemetry（唯一的 emaster 字段映射点）。"""
    axes = []
    for i in range(n):
        a = st["axes"][i] if i < len(st.get("axes", [])) else {}
        axes.append(dict(
            pos_counts=_int(a.get("pos")),
            target_counts=_int(a.get("target_pos")),
            vel_counts_s=_int(a.get("vel")),
            torque_permille=_int(a.get("torque")),
            status_word=_int(a.get("status")) & 0xFFFF,
            error_code=_int(a.get("err")) & 0xFFFF,
            mode=_int(a.get("mode"), 8)))
    info = dict(
        cycle=cycle, state=state_code,
        wkc=_int(st.get("wkc")), wkc_expect=_int(st.get("wkc_expect")),
        fault_code=fault, deadline_miss=deadline_miss,
        cmd_age_us=cmd_age_us, ring_drops=0)
    return dict(type="telemetry", seq=seq, t_mono_ns=t_mono_ns,
                info=info, axes=axes)


class ReferenceRt:
    def __init__(self, profile, bus, cmd_port=47850, hz=200.0,
                 telemetry_hz=50.0, command_timeout_ms=50.0, verbose=True):
        self.profile = profile
        self.bus = bus
        self.n = profile.n
        self.dt = 1.0 / float(hz)
        self.tele_every = max(1, int(round(float(hz) / float(telemetry_hz))))
        self.cmd_timeout_s = float(command_timeout_ms) / 1000.0
        self.verbose = verbose

        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.bind(("0.0.0.0", int(cmd_port)))
        self.sock.setblocking(False)

        self.client = None
        self.state = ipc.STATE_INIT
        self.fault = 0
        self.enabled = False
        self.target = None
        self.last_cmd = None
        self.cycle = 0
        self.tele_seq = 0
        self.deadline_miss = 0
        self.last_hello = 0.0
        self.last_event_state = None

    # ------------------------------------------------------------ 发送
    def _send(self, msg):
        if self.client is None:
            return
        try:
            self.sock.sendto(ipc.encode(msg), self.client)
        except OSError:
            pass

    def _hello(self):
        self.last_hello = time.monotonic()
        self._send(dict(
            type="hello", seq=0, t_mono_ns=time.monotonic_ns(),
            min_version=ipc.VERSION, max_version=ipc.VERSION,
            schema_hash=ipc.schema_hash(), max_axes=ipc.MAX_AXES,
            capabilities=ipc.CAP_UDP, command_timeout_ms=int(self.cmd_timeout_s * 1000),
            telemetry_hz=int(round(1.0 / (self.dt * self.tele_every))),
            rt_cycle_us=int(round(self.dt * 1e6))))

    def _event(self, code, detail=0):
        self._send(dict(type="event", seq=self.tele_seq,
                        t_mono_ns=time.monotonic_ns(),
                        event_code=code, detail=int(detail)))

    def _set_state(self, code):
        if code == self.state:
            return
        self.state = code
        self._event(ipc.EV_STATE_CHANGE, code)
        if self.verbose:
            print(f"[rt_ref] state -> {ipc.STATE_NAMES.get(code, code)}",
                  file=sys.stderr, flush=True)

    def _fault(self, code):
        self.fault = int(code)
        self.enabled = False
        self._set_state(ipc.STATE_FAULT)
        self._event(ipc.EV_FAULT_SET, self.fault)
        if self.verbose:
            print(f"[rt_ref] FAULT 0x{self.fault:04x}", file=sys.stderr, flush=True)

    def _clear_fault(self):
        self.fault = 0
        self.enabled = False
        self._set_state(ipc.STATE_IDLE)
        self._event(ipc.EV_FAULT_CLEARED, 0)

    # ------------------------------------------------------------ 命令
    def _limits_ok(self, counts):
        q = self.profile.joints_counts(counts)
        lo, hi = self.profile.q_limits_deg()
        m = self.profile.safety.q_margin_deg
        return all(lo[i] + m <= q[i] <= hi[i] - m for i in range(self.n))

    def _handle(self, msg, addr):
        self.client = addr
        if msg["type"] != "command":
            return
        now = time.monotonic()
        self.last_cmd = now
        flags = int(msg.get("flags", 0))

        if len(msg["axes"]) != self.n:
            self._fault(ipc.FAULT_CONFIG)
            return
        if flags & ipc.CMD_ESTOP:
            self.fault = ipc.FAULT_SW_ESTOP
            self.enabled = False
            self._set_state(ipc.STATE_ESTOP)
            self._event(ipc.EV_ESTOP, self.fault)
            return
        if flags & ipc.CMD_CLEAR_FAULT:
            if self.state in (ipc.STATE_FAULT, ipc.STATE_ESTOP):
                self._clear_fault()
            return
        if self.state in (ipc.STATE_FAULT, ipc.STATE_ESTOP):
            return

        enable = bool(flags & ipc.CMD_ENABLE)
        if not enable:
            if self.enabled:
                self.enabled = False
                self._set_state(ipc.STATE_IDLE)
            elif self.state == ipc.STATE_INIT:
                self._set_state(ipc.STATE_IDLE)
            return

        if not self.enabled:
            st = self.bus.status()
            if any(p is None for p in st["pos"]):
                self._fault(ipc.FAULT_BUS_LOSS)
                return
            self.target = list(st["pos"])
            self.enabled = True
            self._set_state(ipc.STATE_ENABLED)

        if not (flags & ipc.CMD_HEARTBEAT):
            target = [a["q_cmd_counts"] for a in msg["axes"]]
            if not self._limits_ok(target):
                self._fault(ipc.FAULT_LIMIT)
                return
            self.target = target

    # ------------------------------------------------------------ 周期
    def _tick(self, now):
        self.cycle += 1
        if self.enabled:
            age = None if self.last_cmd is None else now - self.last_cmd
            if age is None or age > self.cmd_timeout_s:
                self._fault(ipc.FAULT_WATCHDOG)
            else:
                self.bus.send(self.cycle, time.monotonic_ns(), self.target)

        st = self.bus.status()
        if any(p is None for p in st["pos"]):
            self._fault(ipc.FAULT_BUS_LOSS)

        if self.cycle % self.tele_every == 0 and self.client is not None:
            age_us = 999999 if self.last_cmd is None else int((now - self.last_cmd) * 1e6)
            self.tele_seq += 1
            self._send(status_to_telemetry(
                st, self.n, self.tele_seq, time.monotonic_ns(), self.cycle,
                self.state, self.fault, self.deadline_miss, age_us))

        if self.client is not None and now - self.last_hello > 1.0:
            self._hello()

    def run(self, duration):
        end = time.monotonic() + float(duration)
        next_tick = time.monotonic()
        while time.monotonic() < end:
            # 收完当前所有命令
            while True:
                try:
                    data, addr = self.sock.recvfrom(4096)
                except BlockingIOError:
                    break
                except OSError:
                    break
                try:
                    msg = ipc.decode(data)
                except ipc.IpcError:
                    continue
                self._handle(msg, addr)

            now = time.monotonic()
            if now < next_tick:
                time.sleep(min(0.002, next_tick - now))
                continue
            self._tick(now)
            next_tick += self.dt
            if now - next_tick > self.dt:
                self.deadline_miss += 1
                next_tick = now + self.dt
        self.bus.close()
        self.sock.close()


def main():
    ap = argparse.ArgumentParser(description="Phase 0 参考实时层（非生产）")
    ap.add_argument("--profile", default=str(DEFAULT_PROFILE))
    ap.add_argument("--axes", type=int, default=None)
    ap.add_argument("--transport", choices=["unix", "tcp"], default="unix")
    ap.add_argument("--deployment")
    ap.add_argument("--cmd-port", type=int, default=47850)
    ap.add_argument("--hz", type=float, default=200.0)
    ap.add_argument("--telemetry-hz", type=float, default=50.0)
    ap.add_argument("--command-timeout-ms", type=float, default=50.0)
    ap.add_argument("--duration", type=float, default=60.0)
    ap.add_argument("--quiet", action="store_true")
    args = ap.parse_args()

    profile = RobotProfile.load(args.profile)
    if args.axes is not None:
        profile = profile.with_overrides(axes=args.axes)
    if args.transport == "unix":
        bus = UnixEtherCATBus(args.deployment, profile.n)
    else:
        bus = TcpBus(profile.n)
    bus.open()

    rt = ReferenceRt(profile, bus, cmd_port=args.cmd_port, hz=args.hz,
                     telemetry_hz=args.telemetry_hz,
                     command_timeout_ms=args.command_timeout_ms,
                     verbose=not args.quiet)
    print(f"[rt_ref] 参考实时层就绪：udp:{args.cmd_port} {args.hz:.0f} Hz "
          f"（NOT production）", file=sys.stderr, flush=True)
    try:
        rt.run(args.duration)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            bus.close()
        except Exception:
            pass
    return 0


if __name__ == "__main__":
    sys.exit(main())
