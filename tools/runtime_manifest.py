# -*- coding: utf-8 -*-
"""真机运行时的文件清单：push_runtime 与 bundle 共用，避免两处漂移。"""
from __future__ import annotations

# (仓库内路径, 设备上相对 ~/arm-tools 的路径)
RUNTIME_FILES = [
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
    ("VERSION", "VERSION"),
]

RUNTIME_DIRS = ["profiles", "calibrations", "contracts", "contracts/ipc",
                "contracts/ipc/v1", "tests", "rt", "rt/src"]
