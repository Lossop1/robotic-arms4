# -*- coding: utf-8 -*-
"""真机侧的运动控制外壳：使能状态机 + 回零 + 方向自检 + 底座系移动。

工业上这些是标准动作（PLCopen 的 MC_Power / MC_Home / MC_MoveAbsolute 那一层），
这里按同一套语义实现，接口尽量小：

    arm.power_on()                等驱动器进 Operation enabled（0x1237）
    arm.hold(seconds)             原地保持
    arm.home("datum")             操作员把臂摆到基准位，记录该轴的零位
    arm.home("stall", axis=1)     慢速顶到机械端，退 1°，记零位（无限位开关时用）
    arm.dircheck()                逐轴 +2°/-2°，报方向与 URDF 是否一致
    arm.move_abs(400, 0, 450)     底座系给点，内部逆解
    arm.move_rel(dx=10, dz=-5)    底座系相对移动
    arm.power_off()               停流、等目标超时、确认状态

通用性的三个接缝（换机器只换这三样）：
  RobotProfile  机器人档案（tools/profiles/*.json）+ 标定（tools/calibrations/*.json）
  DriveBus      驱动总线（drive_bus.py：unix EtherCAT / tcp 假主站）
  Kinematics    运动学后端（ik_backends.py：R4 闭式 / URDF 数值）
本文件只写状态机与保护逻辑，不再写死轴数、counts/度、限位或机型公式。

安全：每拍过 Guard（软限位 / 跟随误差 / 目标突变 / 停滞），另有急停文件
（`--estop-file`，文件存在即停）——真机还没接硬件急停，先用它当软件闸。
"""
from __future__ import annotations

import argparse
import json
import math
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from drive_bus import (DriveBus, TcpBus, UnixEtherCATBus,  # noqa: E402
                       command_cmd, encode_record, parse_status)
from ik_backends import build_kinematics  # noqa: E402
from robot_profile import DEFAULT_PROFILE, RobotProfile  # noqa: E402

# 兼容旧引用（tests / 脚本里的 AC.CPD）；实际换算以 profile 为准。
CPD = 16384 * 28 / 360.0


class Guard:
    """四个判据，全部在"关节角（度）"上判：软限位 / 跟随误差 / 目标突变 / 停滞。"""

    def __init__(self, n, qmin, qmax, follow_deg=2.0, jump_deg=5.0, stall_s=0.3,
                 use_limits=True):
        self.n = n
        self.use_limits = use_limits
        self.qmin = qmin
        self.qmax = qmax
        self.follow = follow_deg
        self.jump = jump_deg
        self.stall_s = stall_s
        self.latched = False
        self.reason = ""
        self._pos = [None] * n
        self._cmd = [None] * n
        self._moved = time.monotonic()

    def check(self, t, pos, cmd):
        if self.latched:
            return False, self.reason
        cmd_moving = False
        for i in range(self.n):
            p, c = pos[i], cmd[i]
            if p is None or c is None:
                continue
            if self.use_limits and (p < self.qmin[i] or p > self.qmax[i]):
                return self._latch(f"轴{i+1} 越软限位 {p:.2f}°")
            if abs(p - c) > self.follow:
                return self._latch(f"轴{i+1} 跟随误差 {abs(p - c):.2f}°")
            lastc = self._cmd[i]
            if lastc is not None:
                if abs(c - lastc) > self.jump:
                    return self._latch(f"轴{i+1} 目标突变 {abs(c - lastc):.2f}°/拍")
                if abs(c - lastc) > 0.05:
                    cmd_moving = True
            self._cmd[i] = c
            lastp = self._pos[i]
            if lastp is not None and abs(p - lastp) > 1.0:
                self._moved = t
            self._pos[i] = p
        if cmd_moving and (t - self._moved) > self.stall_s:
            return self._latch(f"停滞 {(t - self._moved):.2f}s（有给定、无位移）")
        return True, ""

    def _latch(self, why):
        self.latched = True
        self.reason = why
        return False, why


class Arm:
    def __init__(self, profile: RobotProfile | None = None, deployment=None,
                 axes=None, transport="unix", sign=None, offset=None,
                 qmin=None, qmax=None, hz=None, estop_file=None, verbose=True,
                 homed=None, bus: DriveBus | None = None):
        prof = profile or RobotProfile.load(DEFAULT_PROFILE)
        if axes is not None or sign is not None or offset is not None or hz is not None \
                or homed is not None:
            prof = prof.with_overrides(axes=axes, sign=sign, offset=offset,
                                       hz=hz, homed=homed)
        self.profile = prof
        self.n = prof.n
        self.dep = deployment
        self.transport = transport
        self.sign = [j.sign for j in prof.joints]
        self.offset = [j.offset_deg for j in prof.joints]
        self.qmin = list(qmin) if qmin is not None else [j.q_min_deg for j in prof.joints]
        self.qmax = list(qmax) if qmax is not None else [j.q_max_deg for j in prof.joints]
        self.hz = float(hz or prof.control_hz)
        self.cpd = prof.counts_per_deg
        self.estop_file = estop_file
        self.verbose = verbose
        self.homed = prof.homed
        self.guard = Guard(self.n, self.qmin, self.qmax,
                           follow_deg=prof.safety.follow_err_deg,
                           jump_deg=prof.safety.jump_deg,
                           stall_s=prof.safety.stall_s,
                           use_limits=self.homed)
        if not self.homed and verbose:
            print("未标零：软限位不生效（只剩跟随误差/停滞/突变保护）；标零后自动启用")
        self.kin = build_kinematics(prof, self.n)
        self.bus = bus or self._make_bus()
        self.seq = 0

    def _make_bus(self) -> DriveBus:
        if self.transport == "unix":
            return UnixEtherCATBus(self.dep, self.n)
        return TcpBus(self.n)

    # ------------------------------------------------------------ 通信
    def _connect(self):
        if getattr(self.bus, "sp", None) is None:
            self.bus.open()

    def status(self):
        return self.bus.status()

    def parse(self, line):
        """兼容旧调用：解析一行 status。"""
        return parse_status(line, self.n)

    # ------------------------------------------------------------ 单位换算
    def counts(self, q_deg):
        return [(q_deg[i] * self.sign[i] + self.offset[i]) * self.cpd
                for i in range(self.n)]

    def joints(self, pos_counts):
        return [(pos_counts[i] / self.cpd - self.offset[i]) * self.sign[i]
                for i in range(self.n)]

    # ------------------------------------------------------------ 流
    def _tick(self, targets, ticks, check=True):
        dt = 1.0 / self.hz
        t0 = time.monotonic()
        for k in range(ticks):
            if self.estop_file and Path(self.estop_file).exists():
                raise RuntimeError(f"急停文件存在：{self.estop_file}")
            self.seq += 1
            self.bus.send(self.seq, time.time_ns(), targets, mode=8)
            if check and k % 5 == 0:
                st = self.status()
                q_now = self.joints(st["pos"])
                q_cmd = self.joints(targets)
                ok, why = self.guard.check(k * dt, q_now, q_cmd)
                if not ok:
                    raise RuntimeError("保护触发：" + why)
            while time.monotonic() < t0 + (k + 1) * dt:
                time.sleep(0.0005)

    # ------------------------------------------------------------ 状态机
    def power_on(self, timeout=8.0):
        self._connect()
        st = self.status()
        if any(p is None for p in st["pos"]):
            raise RuntimeError("读不到位置，主站没起来？")
        hold = list(st["pos"])
        t_end = time.monotonic() + timeout
        ticks = int(0.05 * self.hz)
        while time.monotonic() < t_end:
            self._tick(hold, ticks)
            st = self.status()
            if st["enabled"] and st["state"] == 4:
                if self.verbose:
                    print(f"已使能：state={st['state']} wkc={st['wkc']}/{st['wkc_expect']} "
                          f"pos={[int(v) for v in st['pos']]}")
                return st
        raise RuntimeError("使能超时：驱动器没进 Operation enabled")

    def hold(self, seconds):
        st = self.status()
        self._tick(st["pos"], int(seconds * self.hz))
        if self.verbose:
            print(f"保持 {seconds:.1f}s 完成")

    def power_off(self, wait=0.6):
        self.bus.close()
        # 设点停发后，主站按 external_target_timeout_ms 处理；这里只确认状态回没回
        time.sleep(wait)
        st = self.status()
        if self.verbose:
            print(f"停流后：enabled={st['enabled']} state={st['state']}")
        return st

    # ------------------------------------------------------------ 零位 / 方向
    def home(self, kind="datum", axis=1, speed_deg_s=0.5, stall_deg=8.0, backoff_deg=1.0):
        if axis > self.n:
            raise SystemExit(f"第 {axis} 轴不在这台机器上（当前 {self.n} 轴）")
        st = self.status()
        if kind == "datum":
            q = self.joints(st["pos"])
            vals = {f"J{i+1}": round(q[i], 4) for i in range(self.n)}
            print("当前编码器读数（度）：", json.dumps(vals, ensure_ascii=False))
            print("把这个数写进标定文件 joints.<name>.offset_deg（取负）即为该位的零位。")
            return vals

        # stall：慢速顶到机械端
        i = axis - 1
        start = list(st["pos"])
        q = self.joints(start)
        q[i] += speed_deg_s * stall_deg          # 往一个方向走
        target = self.counts(q)
        ticks = int(stall_deg / speed_deg_s * self.hz)
        for k in range(ticks):
            a = (k + 1) / ticks
            self._tick([start[j] + (target[j] - start[j]) * a for j in range(self.n)], 1)
        stop = self.status()
        qs = self.joints(stop["pos"])
        qs[i] -= math.copysign(backoff_deg, speed_deg_s)
        self._tick(self.counts(qs), int(0.5 * self.hz))
        q_final = self.joints(self.status()["pos"])
        print(f"J{axis} 顶到端后退 {backoff_deg}°：{q_final[i]:.3f}°（把它的负值写进 offset）")
        return {f"J{axis}": round(q_final[i], 4)}

    def dircheck(self, deg=2.0):
        st = self.status()
        q0 = self.joints(st["pos"])
        report = []
        for i in range(self.n):
            d = []
            for s in (+1, -1):
                q_goal = list(q0)
                q_goal[i] += s * deg
                ticks = max(1, int(0.3 * self.hz))       # 0.3 s 斜坡，避免阶跃触发跟随误差保护
                for k in range(ticks):
                    a = (k + 1) / ticks
                    self._tick(self.counts([q0[j] + (q_goal[j] - q0[j]) * a
                                            for j in range(self.n)]), 1)
                self._tick(self.counts(q_goal), int(0.2 * self.hz))
                q1 = self.joints(self.status()["pos"])
                d.append(q1[i] - q0[i])
            sign_ok = d[0] > 0 and d[1] < 0
            report.append(dict(axis=i + 1, plus_deg=round(d[0], 3), minus_deg=round(d[1], 3),
                               sign_ok=sign_ok))
            print(f"J{i+1}: +{deg}° -> {d[0]:+.3f}°, -{deg}° -> {d[1]:+.3f}°  "
                  f"{'方向一致' if sign_ok else '方向相反（标定 sign 要改 -1）'}")
        return report

    # ------------------------------------------------------------ 停稳判据
    def wait_settled(self, tol_counts=2, window_s=0.1, timeout_s=3.0):
        """等到位置在 window_s 内变化 < tol_counts；超时返回 False。

        固定等 0.3 s 是不够的：实测 30° 移动在 0.3 s 时还差 0.26°，2 s 后才回到 0.06°。
        """
        t_end = time.monotonic() + timeout_s
        last = None
        while time.monotonic() < t_end:
            cur = self.status()["pos"]
            if last is not None and all(
                    cur[i] is not None and last[i] is not None
                    and abs(cur[i] - last[i]) <= tol_counts for i in range(self.n)):
                return True
            last = cur
            time.sleep(window_s)
        return False

    # ------------------------------------------------------------ 单轴点动
    def jog(self, axis, deg, seconds=0.5):
        """只动一个轴。没装配时这是唯一有物理意义的动作（不经过逆解）。"""
        if axis > self.n:
            raise SystemExit(f"第 {axis} 轴不在这台机器上（当前 {self.n} 轴）")
        i = axis - 1
        st = self.status()
        q0 = self.joints(st["pos"])
        q_goal = list(q0)
        q_goal[i] += deg
        ticks = max(1, int(seconds * self.hz))
        for k in range(ticks):
            a = (k + 1) / ticks
            self._tick(self.counts([q0[j] + (q_goal[j] - q0[j]) * a for j in range(self.n)]), 1)
        # 到位后等它真正停稳（实测固定 0.3 s 会读到还差 0.26° 的中间值）
        settled = self.wait_settled()
        if not settled:
            print("注意：3 s 内没停稳，读数含残余运动")
        st = self.status()
        q1 = self.joints(st["pos"])
        print(f"J{axis}: {q0[i]:+.3f}° -> {q1[i]:+.3f}°（命令 {deg:+.2f}°，实际 {q1[i]-q0[i]:+.3f}°）")
        return q1[i] - q0[i]

    # ------------------------------------------------------------ 底座系移动
    def _goto_tcp(self, p_mm, roll_deg, seconds, speed_deg_s=None):
        if self.profile.task == "position" and abs(roll_deg) > 1e-9:
            print("注意：profile.task=position，roll 被忽略")
            roll_deg = 0.0
        if self.n < 4 and abs(roll_deg) > 1e-9:
            print(f"注意：本机 {self.n} 轴，第 4 轴（工具滚转）未接，roll={roll_deg:+.1f}° 被忽略")
            roll_deg = 0.0
        st = self.status()
        q_cur = self.joints(st["pos"])
        q_ref = [math.radians(v) for v in q_cur]
        res = self.kin.ik([v / 1000.0 for v in p_mm], roll=math.radians(roll_deg),
                          q_ref=q_ref)
        if not res.get("ok"):
            raise RuntimeError("不可达：" + res.get("reason", ""))
        q_new = [math.degrees(v) for v in res["q"]]
        q_start = q_cur[:self.n]
        q_goal = q_new[:self.n]
        # 速度钳制：以"最慢的那根轴不能超过给定速度"为约束反推时长
        dq = max(abs(q_goal[i] - q_start[i]) for i in range(self.n))
        if speed_deg_s:
            vmax = [j.v_max_deg_s for j in self.profile.joints]
            over = [i + 1 for i in range(self.n)
                    if abs(q_goal[i] - q_start[i]) > 0
                    and abs(q_goal[i] - q_start[i]) / max(1e-6, dq) * speed_deg_s
                    > vmax[i]]
            if over:
                raise RuntimeError(f"超关节速度上限：{over}")
            seconds = max(0.05, dq / speed_deg_s)
        ticks = max(1, int(seconds * self.hz))
        if self.verbose:
            print(f"移动：关节最大行程 {dq:.2f}°，{seconds:.2f} s"
                  + (f"（{dq / seconds:.1f} °/s）" if seconds > 0 else ""))
        for k in range(ticks):
            a = (k + 1) / ticks
            q = [q_start[i] + (q_goal[i] - q_start[i]) * a for i in range(self.n)]
            self._tick(self.counts(q), 1)
        self.wait_settled()                                   # 等停稳再量误差
        st = self.status()
        q_end = self.joints(st["pos"])
        p_end = [v * 1000 for v in self.kin.fk([math.radians(v) for v in q_end])]
        err = math.dist(p_end, p_mm)
        print(f"目标 ({p_mm[0]:.1f},{p_mm[1]:.1f},{p_mm[2]:.1f}) mm  "
              f"实际 ({p_end[0]:.1f},{p_end[1]:.1f},{p_end[2]:.1f}) mm  误差 {err:.2f} mm")
        return err

    def move_abs(self, x, y, z, roll=0.0, seconds=1.0, speed_deg_s=None):
        return self._goto_tcp((x, y, z), roll, seconds, speed_deg_s)

    def move_rel(self, dx=0.0, dy=0.0, dz=0.0, droll=0.0, seconds=1.0, speed_deg_s=None):
        st = self.status()
        q = self.joints(st["pos"])
        p = [v * 1000 for v in self.kin.fk([math.radians(v) for v in q])]
        p = [p[0] + dx, p[1] + dy, p[2] + dz]
        print(f"相对移动 -> {p[0]:.1f},{p[1]:.1f},{p[2]:.1f}")
        return self._goto_tcp(p, droll, seconds, speed_deg_s)


def main():
    ap = argparse.ArgumentParser(description="真机运动外壳（状态机 / 回零 / 方向 / 底座系移动）")
    ap.add_argument("--profile", default=str(DEFAULT_PROFILE),
                    help="机器人档案 JSON（默认 tools/profiles/r4.json）")
    ap.add_argument("--deployment")
    ap.add_argument("--axes", type=int, default=3,
                    help="覆盖 profile 的轴数（台架三轴用 3；装配后传 4）")
    ap.add_argument("--transport", choices=["unix", "tcp"], default="unix")
    ap.add_argument("--sign", default=None, help="逗号分隔，覆盖标定方向，如 1,-1,1")
    ap.add_argument("--offset", default=None, help="逗号分隔，覆盖标定零位（度）")
    ap.add_argument("--estop-file", default="/tmp/arm-estop")
    ap.add_argument("--homed", action="store_true", default=None,
                    help="强制认为已标零（启用软限位）")
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("status")
    sub.add_parser("power-on")
    sub.add_parser("power-off")
    p = sub.add_parser("hold"); p.add_argument("--seconds", type=float, default=2.0)
    p = sub.add_parser("home")
    p.add_argument("--kind", choices=["datum", "stall"], default="datum")
    p.add_argument("--axis", type=int, default=1)
    sub.add_parser("dircheck")
    p = sub.add_parser("jog")
    p.add_argument("--axis", type=int, required=True)
    p.add_argument("--deg", type=float, required=True)
    p.add_argument("--seconds", type=float, default=0.5)
    p = sub.add_parser("abs"); p.add_argument("x", type=float); p.add_argument("y", type=float)
    p.add_argument("z", type=float); p.add_argument("--roll", type=float, default=0.0)
    p.add_argument("--seconds", type=float, default=1.0)
    p.add_argument("--speed", type=float, default=15.0, help="关节速度上限 °/s")
    p = sub.add_parser("rel")
    for k in ("dx", "dy", "dz", "droll"):
        p.add_argument("--" + k, type=float, default=0.0)
    p.add_argument("--seconds", type=float, default=1.0)
    p.add_argument("--speed", type=float, default=15.0, help="关节速度上限 °/s")

    args = ap.parse_args()
    sign = [float(v) for v in args.sign.split(",")] if args.sign else None
    offset = [float(v) for v in args.offset.split(",")] if args.offset else None
    prof = RobotProfile.load(args.profile)
    arm = Arm(profile=prof, deployment=args.deployment, axes=args.axes,
              transport=args.transport, sign=sign, offset=offset,
              estop_file=args.estop_file, homed=True if args.homed else None)

    if args.cmd == "status":
        st = arm.status()
        print(json.dumps(dict(state=st["state"], enabled=st["enabled"],
                              wkc=f"{st['wkc']}/{st['wkc_expect']}",
                              pos=[None if p is None else int(p) for p in st["pos"]]),
                         ensure_ascii=False))
        return 0
    if args.cmd == "power-on":
        arm.power_on(); arm.power_off(); return 0
    if args.cmd == "power-off":
        arm.power_off(); return 0
    if args.cmd == "hold":
        arm.power_on(); arm.hold(args.seconds); arm.power_off(); return 0
    if args.cmd == "home":
        arm.power_on(); arm.home(args.kind, args.axis); arm.power_off(); return 0
    if args.cmd == "jog":
        arm.power_on(); arm.jog(args.axis, args.deg, args.seconds); arm.power_off(); return 0
    if args.cmd == "dircheck":
        arm.power_on(); arm.dircheck(); arm.power_off(); return 0
    if args.cmd == "abs":
        arm.power_on()
        err = arm.move_abs(args.x, args.y, args.z, args.roll, args.seconds, args.speed)
        arm.power_off(); return 0 if err < 5 else 1
    if args.cmd == "rel":
        arm.power_on()
        err = arm.move_rel(args.dx, args.dy, args.dz, args.droll, args.seconds, args.speed)
        arm.power_off(); return 0 if err < 5 else 1
    return 2


if __name__ == "__main__":
    sys.exit(main())
