# Slice 0007 — 共享内存 + 1 kHz 实时层

- 状态：完成（Pi sim；真机 HIL 另开）
- 日期：2026-12-09
- 契约：IPC v1（消息不变，只换传输绑定）
- 前置：Slice 0003（C++ 骨架）

## Goal

把 C++ 骨架的 IPC 从 UDP 增加共享内存绑定，并让 RT 循环跑 1 kHz：

- 控制块 + 命令 seqlock 槽 + 遥测 SPSC 环 + 事件环（布局见 `docs/ipc-v1.md` §10.1）；
- Python `ShmRobotLink` 读写同一布局；
- RT 的总线状态轮询与 1 kHz 设点解耦（`--status-hz`），避免每拍同步查询。

## Observable

- 在香橙派上（sim，不动电机）：
  `test_e2e_shm.py` 完成 enable/hold/jog/disable，jog ±0.2°；
- RT 1 kHz 循环运行，遥测含 `deadline_miss`；
- CSV + sidecar 落盘；
- UDP 路径与现有测试不回归。

## Command

香橙派：

```bash
cd ~/arm-tools && python3 tests/test_e2e_shm.py
```

本地（Windows 无 `/dev/shm`）：自动跳过。

## Out of scope

- 真机 HIL（另开切片）；
- 总线状态 1 kHz（emaster 文本协议做不到，本切片只做设点 1 kHz + 状态降频）；
- 事件不丢的严格保证（骨架先计数）；
- 改 IPC 消息布局。

## Touches

- `rt/src/shm.hpp`（新增）、`rt/src/main.cpp`
- `tools/shm_link.py`（新增）
- `tests/test_e2e_shm.py`（新增）
- `tools/push_runtime.py`（部署新增文件）
- 本切片卡

## Contract changes

无消息布局变更；新增共享内存绑定，控制块字段与 §10.1 一致。

## Acceptance record

- 2026-12-09，香橙派 `orangepi6plus`（sim，不动电机）：
  `python3 tests/test_e2e_shm.py`
  → J1 `+2.000°`，2038 行，`deadline_miss=0`，无 fault；
  RT 1 kHz、遥测 1 kHz、状态轮询 50 Hz。
- Windows 自动跳过（无 `/dev/shm`）；UDP 路径 `test_e2e_bench --rt-exe` 回归通过。
- 待办：真机 shm HIL（Slice 0008 候选）。
