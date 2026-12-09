# -*- coding: utf-8 -*-
"""统一门禁：构建 C++ 实时层 + 跑全部离线/仿真测试。

    python tools/check.py

本地与 CI 共用；硬件测试不在门禁内。
"""
from __future__ import annotations

import os
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
BUILD = ROOT / "build"
RT = BUILD / ("rt_cpp.exe" if os.name == "nt" else "rt_cpp")

TESTS = [
    "tests/test_model.py",
    "tests/test_ik.py",
    "tests/test_traj.py",
    "tests/test_tcp_ik.py",
    "tests/test_ipc_contract.py",
    "tests/test_status_adapter.py",
    "tests/test_arm_control.py",
    "tests/test_generality.py",
]
E2E = [
    ["tests/test_e2e_bench.py", "--backend", "sim", "--rt-exe", str(RT)],
    ["tests/test_e2e_shm.py"],
]


def run(cmd, env=None):
    print("+", " ".join(str(c) for c in cmd), flush=True)
    p = subprocess.run([str(c) for c in cmd], cwd=ROOT, env=env)
    if p.returncode != 0:
        raise SystemExit(f"FAIL: {' '.join(str(c) for c in cmd)}")


def build():
    BUILD.mkdir(exist_ok=True)
    cxx = os.environ.get("CXX", "g++")
    cmd = [cxx, "-std=c++17", "-O2", "-Wall", "-Wextra",
           "-o", str(RT), str(ROOT / "rt" / "src" / "main.cpp")]
    cmd += ["-lws2_32"] if os.name == "nt" else ["-lpthread"]
    run(cmd)


def main():
    build()
    env = dict(os.environ, RT_CPP_BIN=str(RT), PYTHONIOENCODING="utf-8")
    for t in TESTS:
        run([sys.executable, str(ROOT / t)], env=env)
    for t in E2E:
        run([sys.executable, str(ROOT / t[0]), *t[1:]], env=env)
    print("CHECK OK")
    return 0


if __name__ == "__main__":
    sys.exit(main())
