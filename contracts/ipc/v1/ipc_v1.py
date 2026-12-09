# -*- coding: utf-8 -*-
"""IPC v1 参考编解码器（规范实现）。

这是跨语言契约的可执行版本：
  - Python 上层与 C++/Rust 实时层都按本文件的字节布局实现；
  - contracts/ipc/v1/test_vectors.json 是双方共同的验收向量；
  - 任何布局变更必须升 v2，不得原地修改 v1。

纯标准库，无第三方依赖。用法：
    python contracts/ipc/v1/ipc_v1.py --selftest
"""
from __future__ import annotations

import json
import struct
import sys
import zlib

MAGIC = b"RCIP"
VERSION = 1
MAX_AXES = 16

# 消息类型
COMMAND = 1
TELEMETRY = 2
EVENT = 3
HELLO = 4
TYPE_NAMES = {COMMAND: "command", TELEMETRY: "telemetry",
              EVENT: "event", HELLO: "hello"}
NAME_TYPES = {v: k for k, v in TYPE_NAMES.items()}

# 全局命令 flags
CMD_ENABLE = 1 << 0
CMD_CLEAR_FAULT = 1 << 1
CMD_ESTOP = 1 << 2
CMD_HEARTBEAT = 1 << 3

# 实时层状态
STATE_INIT = 0
STATE_IDLE = 1
STATE_ENABLED = 2
STATE_FAULT = 3
STATE_ESTOP = 4
STATE_NAMES = {0: "init", 1: "idle", 2: "enabled", 3: "fault", 4: "estop"}

# 故障位（u32 位掩码）
FAULT_FOLLOW = 1 << 0
FAULT_OVER_SPEED = 1 << 1
FAULT_OVER_CURRENT = 1 << 2
FAULT_OVER_TORQUE = 1 << 3
FAULT_WATCHDOG = 1 << 4
FAULT_HW_ESTOP = 1 << 5
FAULT_BUS_LOSS = 1 << 6
FAULT_CONFIG = 1 << 7
FAULT_SW_ESTOP = 1 << 8
FAULT_LIMIT = 1 << 9
FAULT_OTHER = 1 << 15

# 能力位
CAP_SHM = 1 << 0
CAP_UDP = 1 << 1
CAP_HW_ESTOP = 1 << 2
CAP_BRAKE = 1 << 3

# 事件码
EV_FAULT_SET = 1
EV_FAULT_CLEARED = 2
EV_ESTOP = 3
EV_STATE_CHANGE = 4
EV_CONFIG = 5
EV_WATCHDOG = 6
EVENT_NAMES = {1: "fault_set", 2: "fault_cleared", 3: "estop",
               4: "state_change", 5: "config", 6: "watchdog"}

HEADER = struct.Struct("<4sHHIQHHII")
CMD_AXIS = struct.Struct("<iihhhHII")
TELEM_INFO = struct.Struct("<IHHHHIIIII")
TELEM_AXIS = struct.Struct("<iiiiHHHH")
HELLO_PAYLOAD = struct.Struct("<HHIIIIIII")
EVENT_PAYLOAD = struct.Struct("<IIQ")


class IpcError(ValueError):
    pass


def crc32(data: bytes) -> int:
    return zlib.crc32(data) & 0xFFFFFFFF


def _frame(msg_type: int, seq: int, t_mono_ns: int, n_axes: int,
           flags: int, payload: bytes) -> bytes:
    if not (0 <= seq <= 0xFFFFFFFF):
        raise IpcError("seq 越界")
    if not (0 <= n_axes <= MAX_AXES):
        raise IpcError("n_axes 越界")
    head = HEADER.pack(MAGIC, VERSION, msg_type, seq, t_mono_ns,
                       n_axes, flags, len(payload), 0)
    head = HEADER.pack(MAGIC, VERSION, msg_type, seq, t_mono_ns,
                       n_axes, flags, len(payload), crc32(head + payload))
    return head + payload


def encode(msg: dict) -> bytes:
    """dict → 字节。dict 的 type 为 command/telemetry/event/hello。"""
    typ = msg["type"]
    if typ == "command":
        axes = msg.get("axes", [])
        if len(axes) > MAX_AXES:
            raise IpcError(f"n_axes={len(axes)} 超过上限 {MAX_AXES}")
        payload = b"".join(CMD_AXIS.pack(
            int(a["q_cmd_counts"]), int(a.get("dq_ff_counts_s", 0)),
            int(a.get("tau_ff_permille", 0)), int(a.get("kp", 0)),
            int(a.get("kd", 0)), int(a.get("mode", 8)),
            int(a.get("flags", 0)), 0) for a in axes)
        return _frame(COMMAND, int(msg["seq"]), int(msg["t_mono_ns"]),
                      len(axes), int(msg.get("flags", 0)), payload)

    if typ == "telemetry":
        axes = msg.get("axes", [])
        if len(axes) > MAX_AXES:
            raise IpcError(f"n_axes={len(axes)} 超过上限 {MAX_AXES}")
        i = msg["info"]
        info = TELEM_INFO.pack(
            int(i.get("cycle", 0)), int(i.get("state", 0)),
            int(i.get("wkc", 0)), int(i.get("wkc_expect", 0)), 0,
            int(i.get("fault_code", 0)), int(i.get("deadline_miss", 0)),
            int(i.get("cmd_age_us", 0)), int(i.get("ring_drops", 0)), 0)
        axes = msg.get("axes", [])
        payload = info + b"".join(TELEM_AXIS.pack(
            int(a["pos_counts"]), int(a.get("target_counts", 0)),
            int(a.get("vel_counts_s", 0)), int(a.get("torque_permille", 0)),
            int(a.get("status_word", 0)), int(a.get("error_code", 0)),
            int(a.get("mode", 8)), 0) for a in axes)
        return _frame(TELEMETRY, int(msg["seq"]), int(msg["t_mono_ns"]),
                      len(axes), 0, payload)

    if typ == "hello":
        payload = HELLO_PAYLOAD.pack(
            int(msg.get("min_version", VERSION)), int(msg.get("max_version", VERSION)),
            int(msg.get("schema_hash", 0)), int(msg.get("max_axes", MAX_AXES)),
            int(msg.get("capabilities", 0)), int(msg.get("command_timeout_ms", 50)),
            int(msg.get("telemetry_hz", 1000)), int(msg.get("rt_cycle_us", 1000)), 0)
        return _frame(HELLO, int(msg.get("seq", 0)), int(msg["t_mono_ns"]), 0, 0, payload)

    if typ == "event":
        payload = EVENT_PAYLOAD.pack(int(msg["event_code"]), int(msg.get("detail", 0)),
                                     int(msg["t_mono_ns"]))
        return _frame(EVENT, int(msg.get("seq", 0)), int(msg["t_mono_ns"]), 0, 0, payload)

    raise IpcError(f"未知消息类型：{typ}")


def decode(buf: bytes) -> dict:
    if len(buf) < HEADER.size:
        raise IpcError("消息短于包头")
    (magic, ver, typ, seq, t_ns, n_axes, flags,
     payload_bytes, crc) = HEADER.unpack_from(buf, 0)
    if magic != MAGIC:
        raise IpcError("magic 不匹配")
    if ver != VERSION:
        raise IpcError(f"不支持的版本 {ver}")
    if typ not in TYPE_NAMES:
        raise IpcError(f"未知消息类型 {typ}")
    if n_axes > MAX_AXES:
        raise IpcError(f"n_axes={n_axes} 超过上限 {MAX_AXES}")
    if typ in (HELLO, EVENT) and n_axes != 0:
        raise IpcError("hello/event 的 n_axes 必须为 0")
    if typ != COMMAND and flags != 0:
        raise IpcError("只有 command 允许非零全局 flags")
    if len(buf) != HEADER.size + payload_bytes:
        raise IpcError("长度与 payload_bytes 不一致")
    payload = buf[HEADER.size:]
    head_zero = HEADER.pack(MAGIC, VERSION, typ, seq, t_ns, n_axes, flags,
                            payload_bytes, 0)
    if crc32(head_zero + payload) != crc:
        raise IpcError("CRC 不匹配")

    out = dict(type=TYPE_NAMES[typ], seq=seq, t_mono_ns=t_ns)

    if typ == COMMAND:
        expect = CMD_AXIS.size * n_axes
        if payload_bytes != expect:
            raise IpcError("command payload 长度错误")
        axes = []
        for k in range(n_axes):
            (q, dq, tau, kp, kd, mode, aflags, _r) = CMD_AXIS.unpack_from(
                payload, k * CMD_AXIS.size)
            axes.append(dict(q_cmd_counts=q, dq_ff_counts_s=dq,
                             tau_ff_permille=tau, kp=kp, kd=kd,
                             mode=mode, flags=aflags))
        out.update(flags=flags, axes=axes)
        return out

    if typ == TELEMETRY:
        if payload_bytes < TELEM_INFO.size:
            raise IpcError("telemetry payload 太短")
        info = TELEM_INFO.unpack_from(payload, 0)
        expect = TELEM_INFO.size + TELEM_AXIS.size * n_axes
        if payload_bytes != expect:
            raise IpcError("telemetry payload 长度错误")
        axes = []
        off = TELEM_INFO.size
        for k in range(n_axes):
            (pos, target, vel, tau, status, err, mode, _r) = TELEM_AXIS.unpack_from(
                payload, off + k * TELEM_AXIS.size)
            axes.append(dict(pos_counts=pos, target_counts=target,
                             vel_counts_s=vel, torque_permille=tau,
                             status_word=status, error_code=err, mode=mode))
        out.update(info=dict(cycle=info[0], state=info[1], wkc=info[2],
                             wkc_expect=info[3], fault_code=info[5],
                             deadline_miss=info[6], cmd_age_us=info[7],
                             ring_drops=info[8]),
                   axes=axes)
        return out

    if typ == HELLO:
        if payload_bytes != HELLO_PAYLOAD.size:
            raise IpcError("hello payload 长度错误")
        v = HELLO_PAYLOAD.unpack(payload)
        out.update(min_version=v[0], max_version=v[1], schema_hash=v[2],
                   max_axes=v[3], capabilities=v[4], command_timeout_ms=v[5],
                   telemetry_hz=v[6], rt_cycle_us=v[7])
        return out

    if typ == EVENT:
        if payload_bytes != EVENT_PAYLOAD.size:
            raise IpcError("event payload 长度错误")
        code, detail, et = EVENT_PAYLOAD.unpack(payload)
        out.update(event_code=code, detail=detail, t_mono_ns=et)
        return out

    raise IpcError("unreachable")


def schema_hash() -> int:
    """字段布局的稳定标识；RT 与 Python 启动握手时比对。"""
    blob = b"|".join([HEADER.format.encode(), CMD_AXIS.format.encode(),
                      TELEM_INFO.format.encode(), TELEM_AXIS.format.encode(),
                      HELLO_PAYLOAD.format.encode(), EVENT_PAYLOAD.format.encode()])
    return crc32(blob)


def selftest(path=None) -> int:
    from pathlib import Path
    p = Path(path or Path(__file__).with_name("test_vectors.json"))
    data = json.loads(p.read_text(encoding="utf-8"))
    for case in data["cases"]:
        raw = bytes.fromhex(case["hex"])
        got = decode(raw)
        if got != case["expect"]:
            print(f"FAIL decode {case['name']}:\n got {got}\n exp {case['expect']}")
            return 1
        if encode(case["expect"]).hex() != case["hex"].lower():
            print(f"FAIL encode {case['name']}")
            return 1
    for case in data.get("invalid", []):
        try:
            decode(bytes.fromhex(case["hex"]))
        except IpcError as e:
            if case["error"] not in str(e):
                print(f"FAIL invalid {case['name']}: {e}")
                return 1
        else:
            print(f"FAIL invalid {case['name']}: 居然解码成功")
            return 1
    print(f"IPC v1 selftest OK: {len(data['cases'])} valid + "
          f"{len(data.get('invalid', []))} invalid, schema_hash=0x{schema_hash():08x}")
    return 0


if __name__ == "__main__":
    if "--selftest" in sys.argv:
        sys.exit(selftest())
    print(__doc__)
