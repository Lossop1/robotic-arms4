# -*- coding: utf-8 -*-
"""生成 IPC v1 的规范测试向量（跨语言实现的共同验收物）。

    python contracts/ipc/v1/make_vectors.py

生成的 test_vectors.json 是“冻结的字节串”；修改字段布局必须升 v2，
然后同时更新生成器和所有实现。
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import ipc_v1 as ipc  # noqa: E402


def cmd(seq, t, axes, flags=0):
    return dict(type="command", seq=seq, t_mono_ns=t, flags=flags,
                axes=[dict(q_cmd_counts=q, dq_ff_counts_s=dq, tau_ff_permille=tau,
                           kp=kp, kd=kd, mode=mode, flags=0)
                      for (q, dq, tau, kp, kd, mode) in axes])


def telemetry(seq, t, info, axes):
    return dict(type="telemetry", seq=seq, t_mono_ns=t,
                info=dict(cycle=info[0], state=info[1], wkc=info[2],
                          wkc_expect=info[3], fault_code=info[4],
                          deadline_miss=info[5], cmd_age_us=info[6],
                          ring_drops=info[7]),
                axes=[dict(pos_counts=p, target_counts=tg, vel_counts_s=v,
                           torque_permille=tau, status_word=sw,
                           error_code=ec, mode=mode)
                      for (p, tg, v, tau, sw, ec, mode) in axes])


def main():
    # v1 已冻结：布局变了必须新建 v2，不能在原地重生成
    expected = 0xC1300260
    if ipc.schema_hash() != expected and "--force" not in sys.argv:
        raise SystemExit(f"schema_hash 0x{ipc.schema_hash():08x} != 0x{expected:08x}；"
                         "布局已变，应新建 contracts/ipc/v2")
    cases = [
        cmd(1, 1_000_000, [(12345, 100, 5, 10, 20, 8),
                           (-54321, -200, -5, 0, 0, 8)],
            flags=ipc.CMD_ENABLE | ipc.CMD_HEARTBEAT),
        cmd(0xFFFFFFFF, 2**63, [], flags=0),
        telemetry(7, 2_000_000,
                  (123456, ipc.STATE_ENABLED, 12, 12, 0, 0, 250, 3),
                  [(1000, 1100, 20, 15, 0x1237, 0, 8),
                   (2000, 2100, -20, -15, 0x1237, 0, 8),
                   (-3000, -2900, 5, 1, 0x1237, 0, 8),
                   (4000, 4000, 0, 0, 0x1237, 0, 8)]),
        telemetry(8, 2_100_000,
                  (123457, ipc.STATE_FAULT, 3, 3,
                   ipc.FAULT_FOLLOW | ipc.FAULT_WATCHDOG,
                   4, 60000, 12),
                  [(0, 0, 0, 0, 0x0008, 0x8611, 8)]),
        dict(type="hello", seq=0, t_mono_ns=3_000_000,
             min_version=1, max_version=1, schema_hash=ipc.schema_hash(),
             max_axes=ipc.MAX_AXES,
             capabilities=ipc.CAP_SHM | ipc.CAP_UDP | ipc.CAP_HW_ESTOP,
             command_timeout_ms=50, telemetry_hz=1000, rt_cycle_us=1000),
        dict(type="event", seq=9, t_mono_ns=4_000_000,
             event_code=ipc.EV_FAULT_SET,
             detail=ipc.FAULT_FOLLOW | ipc.FAULT_WATCHDOG),
    ]

    out = {"contract": "robot-control/ipc", "version": ipc.VERSION,
           "schema_hash": f"0x{ipc.schema_hash():08x}", "cases": [],
           "invalid": []}
    for k, msg in enumerate(cases):
        raw = ipc.encode(msg)
        out["cases"].append(dict(name=f"{msg['type']}_{k}", hex=raw.hex(),
                                 expect=ipc.decode(raw)))

    base = bytearray(ipc.encode(cases[0]))
    bad_magic = bytearray(base); bad_magic[0:4] = b"BAD!"
    bad_version = bytearray(base); bad_version[4:6] = (2).to_bytes(2, "little")
    bad_crc = bytearray(base); bad_crc[-1] ^= 0xFF
    truncated = base[:-1]
    out["invalid"] = [
        dict(name="bad_magic", hex=bytes(bad_magic).hex(), error="magic"),
        dict(name="bad_version", hex=bytes(bad_version).hex(), error="版本"),
        dict(name="bad_crc", hex=bytes(bad_crc).hex(), error="CRC"),
        dict(name="truncated", hex=bytes(truncated).hex(), error="长度"),
    ]

    dst = HERE / "test_vectors.json"
    dst.write_text(json.dumps(out, ensure_ascii=False, indent=2) + "\n",
                   encoding="utf-8")
    print(f"写 {dst}：{len(out['cases'])} valid + {len(out['invalid'])} invalid")
    return 0


if __name__ == "__main__":
    sys.exit(main())
