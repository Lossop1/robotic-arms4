# -*- coding: utf-8 -*-
"""通用性验收：换一台 6 轴臂，只加 URDF + profile + 标定，核心控制代码不动。

    python tests/test_generality.py

判据：
  1) 两个 profile 都能加载；r4 的 counts/度 = 1274.31，sim6 = 6 轴 + 数值逆解
  2) 数值 IK 在 20 个随机位形上位置残差 < 0.5 mm
  3) 同一个 Arm 状态机驱动 sim6（6 轴假主站）：
     power_on / hold / move_rel(+x 10 mm) / dircheck / jog / home / power_off 全过
"""
from __future__ import annotations

import os
import socket
import subprocess
import sys
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
sys.path.insert(0, str(ROOT / "src" / "robot"))

from ik_backends import build_kinematics  # noqa: E402
from robot_profile import RobotProfile  # noqa: E402


def check_profiles():
    r4 = RobotProfile.load(ROOT / "tools" / "profiles" / "r4.json")
    s6 = RobotProfile.load(ROOT / "tools" / "profiles" / "sim6.json")
    assert r4.n == 4, r4.n
    assert abs(r4.counts_per_deg - 1274.311111) < 1e-3, r4.counts_per_deg
    assert r4.kinematics == "r4-closed-form" and not r4.homed
    assert s6.n == 6, s6.n
    assert s6.kinematics == "numeric-dls" and s6.task == "position"
    assert s6.homed and s6.calibration_id == "sim6-nominal"
    assert s6.profile_sha256 and s6.source_label.endswith("sim6.json")
    print(f"profile: r4={r4.n}轴/{r4.counts_per_deg:.4f} counts/度  "
          f"sim6={s6.n}轴/{s6.kinematics} calibration={s6.calibration_id}")
    return s6


def check_numeric_ik(s6):
    kin = build_kinematics(s6)
    rng = np.random.default_rng(7)
    lo, hi = (np.array(v) for v in s6.q_limits_deg())
    worst = 0.0
    for _ in range(20):
        q = np.radians(rng.uniform(lo * 0.4, hi * 0.4))
        p = np.array(kin.fk(q))
        seed = q + rng.normal(0.0, 0.05, s6.n)
        res = kin.ik(p, q_ref=seed)
        assert res["ok"], res["reason"]
        err = float(np.linalg.norm(np.array(kin.fk(res["q"])) - p))
        worst = max(worst, err)
    assert worst < 5e-4, f"数值 IK 残差 {worst*1000:.3f} mm"
    print(f"数值 IK: 20 位形最大位置残差 {worst*1000:.3f} mm")


def check_arm_on_sim6(s6):
    socks = [socket.socket(socket.AF_INET, socket.SOCK_STREAM) for _ in range(2)]
    for s in socks:
        s.bind(("127.0.0.1", 0))
    cmd_port, sp_port = (s.getsockname()[1] for s in socks)
    for s in socks:
        s.close()
    env = dict(os.environ, PYTHONIOENCODING="utf-8",
               ARM_CMD_PORT=str(cmd_port), ARM_SP_PORT=str(sp_port))
    os.environ["ARM_CMD_PORT"] = str(cmd_port)
    os.environ["ARM_SP_PORT"] = str(sp_port)
    master = subprocess.Popen(
        [sys.executable, str(ROOT / "tools" / "sim_master.py"),
         "--plant", "lag", "--transport", "tcp", "--axes", "6",
         "--cmd-port", str(cmd_port), "--sp-port", str(sp_port), "--seconds", "50"],
        stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
        text=True, encoding="utf-8", errors="replace", env=env)
    time.sleep(2.0)

    import arm_control as AC  # noqa: E402

    arm = AC.Arm(profile=s6, transport="tcp", estop_file=None)
    rc = 0
    try:
        st = arm.power_on()
        assert st["enabled"] and st["state"] == 4
        arm.hold(0.4)

        err = arm.move_rel(dx=10.0)
        if err >= 2.0:
            print(f"FAIL: sim6 相对移动误差 {err:.2f} mm")
            rc = 1

        rep = arm.dircheck(deg=2.0)
        if not all(r["sign_ok"] for r in rep):
            print("FAIL: sim6 有轴方向相反")
            rc = 1

        got = arm.jog(1, 1.0, 0.3)
        if abs(got - 1.0) > 0.2:
            print(f"FAIL: sim6 jog 偏差 {got - 1.0:+.3f}°")
            rc = 1

        vals = arm.home("datum")
        if len(vals) != 6:
            print(f"FAIL: home 返回 {len(vals)} 轴")
            rc = 1
    finally:
        try:
            arm.power_off()
        except Exception as e:            # noqa: BLE001
            print("power_off 异常:", e)
        master.terminate()
        try:
            mout, _ = master.communicate(timeout=8)
        except subprocess.TimeoutExpired:
            master.kill()
            mout, _ = master.communicate()
        tail = (mout or "").strip().splitlines()[-1:] or [""]
        print("假主站:", tail[0])
    print("sim6 状态机:", "OK" if rc == 0 else "FAIL")
    return rc


def main():
    s6 = check_profiles()
    check_numeric_ik(s6)
    rc = check_arm_on_sim6(s6)
    print("结果:", "OK" if rc == 0 else "FAIL")
    return rc


if __name__ == "__main__":
    sys.exit(main())
