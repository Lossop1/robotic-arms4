# -*- coding: utf-8 -*-
"""IPC v1 契约测试：参考实现必须与冻结的测试向量逐字节一致。

    python tests/test_ipc_contract.py

C++/Rust 实时层的实现也必须跑同一组 test_vectors.json。
"""
from __future__ import annotations

import json
import os
import random
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "contracts" / "ipc" / "v1"))

import ipc_v1 as ipc  # noqa: E402


def check_vectors():
    rc = ipc.selftest()
    if rc != 0:
        raise SystemExit(rc)


def check_schema():
    # 布局变了就必须升 v2；这个值是跨语言约定的常量
    want = 0xC1300260
    got = ipc.schema_hash()
    if got != want:
        raise SystemExit(f"schema_hash 变了：0x{got:08x} != 0x{want:08x}（应升 v2）")
    print(f"schema_hash = 0x{got:08x}")


def check_max_axes():
    n = ipc.MAX_AXES
    cmd = dict(type="command", seq=0xFFFFFFFF, t_mono_ns=2**63,
               flags=ipc.CMD_ENABLE | ipc.CMD_HEARTBEAT,
               axes=[dict(q_cmd_counts=i * 100 - 700, mode=8) for i in range(n)])
    assert ipc.decode(ipc.encode(cmd)) == dict(cmd) | {
        "axes": [dict(q_cmd_counts=i * 100 - 700, dq_ff_counts_s=0,
                      tau_ff_permille=0, kp=0, kd=0, mode=8, flags=0)
                 for i in range(n)]}

    tel = dict(type="telemetry", seq=1, t_mono_ns=1,
               info=dict(cycle=1, state=ipc.STATE_ENABLED, wkc=3 * n,
                         wkc_expect=3 * n, fault_code=0, deadline_miss=0,
                         cmd_age_us=10, ring_drops=0),
               axes=[dict(pos_counts=i, target_counts=i, vel_counts_s=0,
                          torque_permille=0, status_word=0x1237,
                          error_code=0, mode=8) for i in range(n)])
    assert ipc.decode(ipc.encode(tel)) == tel
    print(f"{n} 轴 command/telemetry 回环 OK")


def check_bad_input():
    rng = random.Random(7)
    for _ in range(200):
        buf = bytes(rng.randrange(256) for _ in range(rng.randrange(0, 96)))
        try:
            ipc.decode(buf)
        except ipc.IpcError:
            pass
        else:
            raise SystemExit("随机字节居然解码成功")
    for n in (ipc.MAX_AXES + 1, 65535):
        try:
            ipc.encode(dict(type="command", seq=0, t_mono_ns=0, axes=[{}] * n))
        except ipc.IpcError:
            pass
        else:
            raise SystemExit(f"n_axes={n} 未被拒绝")
    print("非法输入 fail-closed OK")


def check_cpp():
    """可选：如果 C++ 骨架已构建，用同一组冻结向量验收它。"""
    exe = os.environ.get("RT_CPP_BIN")
    if not exe:
        for cand in (ROOT / "build" / "rt_cpp.exe", ROOT / "build" / "rt_cpp"):
            if cand.exists():
                exe = str(cand)
                break
    if not exe or not Path(exe).exists():
        print("C++ 实现未构建，跳过（build/rt_cpp[.exe]）")
        return
    data = json.loads((ROOT / "contracts" / "ipc" / "v1" / "test_vectors.json")
                      .read_text(encoding="utf-8"))
    for case in data["cases"]:
        p = subprocess.run([exe, "--selftest", case["hex"]], capture_output=True)
        got = p.stdout.decode("ascii", "replace").strip()
        if p.returncode != 0 or got != case["hex"].lower():
            raise SystemExit(f"C++ valid 向量失败：{case['name']} rc={p.returncode}")
    for case in data["invalid"]:
        p = subprocess.run([exe, "--selftest", case["hex"]], capture_output=True)
        if p.returncode == 0:
            raise SystemExit(f"C++ 接受了非法向量：{case['name']}")
    print(f"C++ IPC 向量 OK：{len(data['cases'])} valid + "
          f"{len(data['invalid'])} invalid")


def main():
    check_vectors()
    check_schema()
    check_max_axes()
    check_bad_input()
    check_cpp()
    print("结果: OK")
    return 0


if __name__ == "__main__":
    sys.exit(main())
