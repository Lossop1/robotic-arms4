# -*- coding: utf-8 -*-
"""状态映射测试：emaster/sim 的 status 行 → 语义字段 → IPC telemetry。

    python tests/test_status_adapter.py

fixture 目前录制自 sim_master（格式与 emaster 一致）；真机可用后替换为实拍行。
"""
from __future__ import annotations

import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
sys.path.insert(0, str(ROOT / "contracts" / "ipc" / "v1"))

import ipc_v1 as ipc  # noqa: E402
import rt_ref  # noqa: E402
from drive_bus import parse_status  # noqa: E402

FIXTURE = ROOT / "tests" / "fixtures" / "emaster_status" / "three_axis_idle.sim.txt"


def main():
    line = FIXTURE.read_text(encoding="utf-8").strip()
    st = parse_status(line, 3)

    assert st["state"] == 3, st["state"]
    assert st["enabled"] is False
    assert st["wkc"] == 9 and st["wkc_expect"] == 9
    assert len(st["axes"]) == 3 and st["pos"] == [0.0, 0.0, 0.0], st
    assert st["axes"][0]["status"] == "0x1231"
    assert st["axes"][0]["target_pos"] == 0.0

    tel = rt_ref.status_to_telemetry(
        st, 3, seq=1, t_mono_ns=123, cycle=1, state_code=ipc.STATE_IDLE,
        fault=0, deadline_miss=0, cmd_age_us=100)
    assert tel["type"] == "telemetry"
    assert tel["info"]["state"] == ipc.STATE_IDLE
    assert tel["info"]["wkc"] == 9 and tel["info"]["wkc_expect"] == 9
    assert len(tel["axes"]) == 3
    a = tel["axes"][0]
    assert a["pos_counts"] == 0 and a["target_counts"] == 0
    assert a["status_word"] == 0x1231 and a["error_code"] == 0 and a["mode"] == 8

    # 语义层生成的 telemetry 必须能被 IPC 编解码器原样回环
    raw = ipc.encode(tel)
    back = ipc.decode(raw)
    assert back == tel
    print("状态映射 OK：3 轴 idle，status_word=0x1231，telemetry 回环一致")
    return 0


if __name__ == "__main__":
    sys.exit(main())
