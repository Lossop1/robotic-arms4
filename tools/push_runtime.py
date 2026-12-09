# -*- coding: utf-8 -*-
"""把真机运行时需要的文件整体推到香橙派 ~/arm-tools/。

    python tools/push_runtime.py

以前 pushrun.py 一次只推一个脚本；加了 profile / 标定 / 总线抽象后，
运行时是一组文件，整体推才不会漏：
  arm_control.py  drive_bus.py  ik_backends.py  robot_profile.py  tcp_ik.py
  bench_capture.py  bench_traj.py
  profiles/r4.json  calibrations/r4-bench-unhomed.json
"""
from __future__ import annotations

import sys
from pathlib import Path

from opssh import connect

ROOT = Path(__file__).resolve().parents[1]
REMOTE = "/home/orangepi/arm-tools"
# (仓库内路径, 设备上相对 ~/arm-tools 的路径)
FILES = [
    ("tools/arm_control.py", "arm_control.py"),
    ("tools/drive_bus.py", "drive_bus.py"),
    ("tools/ik_backends.py", "ik_backends.py"),
    ("tools/robot_profile.py", "robot_profile.py"),
    ("tools/robot_link.py", "robot_link.py"),
    ("tools/shm_link.py", "shm_link.py"),
    ("tools/rt_ref.py", "rt_ref.py"),
    ("tools/sim_master.py", "sim_master.py"),
    ("tools/tcp_ik.py", "tcp_ik.py"),
    ("tools/bench_capture.py", "bench_capture.py"),
    ("tools/bench_traj.py", "bench_traj.py"),
    ("tools/profiles/r4.json", "profiles/r4.json"),
    ("tools/calibrations/r4-bench-unhomed.json", "calibrations/r4-bench-unhomed.json"),
    ("contracts/ipc/v1/ipc_v1.py", "contracts/ipc/v1/ipc_v1.py"),
    ("contracts/ipc/v1/test_vectors.json", "contracts/ipc/v1/test_vectors.json"),
    ("tests/test_ipc_contract.py", "tests/test_ipc_contract.py"),
    ("tests/test_e2e_shm.py", "tests/test_e2e_shm.py"),
    ("rt/CMakeLists.txt", "rt/CMakeLists.txt"),
    ("rt/src/ipc_v1.hpp", "rt/src/ipc_v1.hpp"),
    ("rt/src/net.hpp", "rt/src/net.hpp"),
    ("rt/src/shm.hpp", "rt/src/shm.hpp"),
    ("rt/src/bus.hpp", "rt/src/bus.hpp"),
    ("rt/src/main.cpp", "rt/src/main.cpp"),
]
DIRS = ["profiles", "calibrations", "contracts", "contracts/ipc", "contracts/ipc/v1",
        "tests", "rt", "rt/src"]


def _ensure_dir(sftp, path):
    try:
        sftp.stat(path)
    except IOError:
        sftp.mkdir(path)


def main():
    c = connect()
    try:
        sftp = c.open_sftp()
        _ensure_dir(sftp, REMOTE)
        for sub in DIRS:
            _ensure_dir(sftp, f"{REMOTE}/{sub}")
        for rel, remote_rel in FILES:
            src = ROOT / rel
            if not src.exists():
                print(f"跳过（不存在）：{src}")
                continue
            dst = f"{REMOTE}/{remote_rel}"
            sftp.put(str(src), dst)
            print(f"put {rel} -> {dst}")
        sftp.close()
    finally:
        c.close()
    print("注意：推到设备的是 r4 档案；换机器时把新 profile/标定也加进 FILES。")
    return 0


if __name__ == "__main__":
    sys.exit(main())
