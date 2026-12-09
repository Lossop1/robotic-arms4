# Slice 0006 — 收紧 jog 停稳判据，重测重复性

- 状态：进行中
- 日期：2026-12-09
- 契约：IPC v1（已冻结）
- 前置：Slice 0005（10 循环基线，存在约 -0.079° 系统偏置）

## Goal

把 `RobotLink.jog` 的停稳判据从 0.1° 收紧到 0.05°（可配置），
重跑 10 个 `+2° / -2°` 循环，观察系统偏置是否收敛、重复性是否保持。

## Observable

- `+2°` 均值从 1.921° 向 2.0° 靠近；
- 重复性 σ 不明显变差（目标仍 ≤0.02°）；
- 每循环净漂移仍 ≤0.05°；
- 无 fault；`out/hil_repeat.csv` + `.meta.json` 重新落盘。

## Commands

主站与 RT 同 Slice 0005（`config-runtime-triple` / `orangepi-bench-triple-idle`），
主机侧增加：

```bash
python tests/test_hil_repeat.py --cycles 10 --deg 2.0 \
  --settle-tol 0.05 --rt-host 192.168.124.81 --cmd-port 47855
```

## Out of scope

- 其他轴/速度/角度；
- 长时间热漂；
- 共享内存/1 kHz；
- 改 IPC 契约或 profile schema。

## Touches

- `tools/robot_link.py`：`jog(..., settle_tol_deg=0.1)`，可配置停稳判据。
- `tests/test_hil_repeat.py`：`--settle-tol`，写入 sidecar。
- 本切片卡与验收记录。

## Contract changes

无。

## Drift check

- 只改停稳判据与测试参数；不动 IPC、profile、控制器。
- 真机配置使用已生成的 `config-runtime-triple`，不引入新的临时配置。
- 完成后确认工作区干净、硬件停止、临时文件删除。

## Safety / rollback

- 主站 `timeout 300`；RT 看门狗 50 ms；异常立即 `pkill -x rt_cpp` / `pkill -INT` 主站。
- 回退：`settle_tol_deg` 默认仍为 0.1，删除 `--settle-tol` 即恢复旧行为。

## Acceptance record

- 待填。
