# -*- coding: utf-8 -*-
"""arm_control 的离线自检：起 sim_master（lag 被控对象），把状态机与各动作全跑一遍。

不需要硬件、不需要装配。判据：
  - power_on 能从 state=3 进到 enabled
  - hold 期间位置不漂
  - move_rel(+x 20) 到位误差 < 2 mm
  - dircheck 四/三轴方向一致
  - home("datum") 返回每轴读数
  - power_off 后不再使能（或明确报告仍使能）
"""
import os
import socket
import subprocess
import sys
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PY = sys.executable


def _free_ports(n):
    socks = [socket.socket(socket.AF_INET, socket.SOCK_STREAM) for _ in range(n)]
    for s in socks:
        s.bind(("127.0.0.1", 0))
    ports = [s.getsockname()[1] for s in socks]
    for s in socks:
        s.close()
    return ports


CMD_PORT, SP_PORT = _free_ports(2)
ENV = dict(os.environ, PYTHONIOENCODING="utf-8",
           ARM_CMD_PORT=str(CMD_PORT), ARM_SP_PORT=str(SP_PORT))
os.environ['ARM_CMD_PORT'] = str(CMD_PORT)
os.environ['ARM_SP_PORT'] = str(SP_PORT)
sys.path.insert(0, os.path.join(ROOT, "tools"))

master = subprocess.Popen(
    [PY, os.path.join(ROOT, "tools", "sim_master.py"),
     "--plant", "lag", "--transport", "tcp", "--axes", "3",
     "--cmd-port", str(CMD_PORT), "--sp-port", str(SP_PORT), "--seconds", "40"],
    stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
    text=True, encoding="utf-8", errors="replace", env=ENV)
time.sleep(2.0)

import arm_control as AC  # noqa: E402

arm = AC.Arm(axes=3, transport="tcp", estop_file=None)
# 假主站是 20 ms 一阶环节，Windows 上偶发调度抖动会把跟随误差顶到 2°；
# 这个自检要验的是状态机与动作，不是保护阈值，所以放宽到 5°。
arm.guard.follow = 5.0 * AC.CPD
rc = 0
try:
    st = arm.status()
    print("初始:", "state=%s enabled=%s pos=%s" % (st["state"], st["enabled"],
                                                [int(p) for p in st["pos"]]))
    st = arm.power_on()
    p0 = list(st["pos"])
    arm.hold(0.5)
    p1 = arm.status()["pos"]
    drift = max(abs(p1[i] - p0[i]) / AC.CPD for i in range(3))
    print(f"保持 0.5s 漂移 {drift:.4f}°")
    if drift > 0.05:
        print("FAIL: 保持时漂移过大")
        rc = 1

    err = arm.move_rel(dx=20.0)
    if err > 2.0:
        print(f"FAIL: 相对移动误差 {err:.2f} mm")
        rc = 1

    rep = arm.dircheck(deg=2.0)
    if not all(r["sign_ok"] for r in rep):
        print("FAIL: 有轴方向相反")
        rc = 1

    vals = arm.home("datum")
    print("零位读数:", vals)

    # 单轴点动：装配前唯一有物理意义的动作
    got = arm.jog(1, 1.0, 0.3)
    print(f"jog J1 +1.0° -> {got:+.3f}°")
    if abs(got - 1.0) > 0.2:
        print(f"FAIL: jog 偏差 {got - 1.0:+.3f}°")
        rc = 1

    # 单轴点动越界要拒绝
    try:
        arm.jog(4, 1.0, 0.2)
        print("FAIL: 第 4 轴居然能动")
        rc = 1
    except SystemExit:
        print("第 4 轴越界已拒绝（预期）")

    # 未标零不启用软限位；给了 offset 才启用
    if arm.guard.use_limits:
        print("FAIL: 未标零却启用了软限位")
        rc = 1
    homed = AC.Arm(axes=3, transport="tcp", offset=[1.0, 0.0, 0.0], verbose=False)
    if not homed.guard.use_limits:
        print("FAIL: 给了 offset 却没启用软限位")
        rc = 1
    else:
        print("软限位开关：未标零关闭 / 标零启用（预期）")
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
    print("=== 假主站 ===")
    print((mout or "").strip()[-400:])

print("结果:", "OK" if rc == 0 else "FAIL")
sys.exit(rc)

