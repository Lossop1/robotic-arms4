# Slice 0006 — 收紧 jog 停稳判据，重测重复性

- 状态：完成（结论：需按任务定义停稳判据；单纯收紧不是净收益）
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

同一台架、同一 J1、每组 10 循环（除非注明）：

| 组 | 判据 | +2° 均值/σ | -2° 均值/σ | 净漂移均值/最大 |
|---|---|---|---|---|
| A（Slice 0005） | 0.1°，无 hold | 1.921 / 0.009 | -1.923 / 0.013 | -0.002 / 0.028 |
| B | 0.05°，无 hold | 2.002 / 0.033 | -2.023 / 0.033 | -0.021 / 0.093 |
| C | 0.05°，hold 0.2 s | 2.022 / 0.018 | -2.018 / 0.021 | +0.004 / 0.088 |
| D | warm-up 1 + 0.05°，hold 0.2 s | 2.025 / 0.016 | -2.009 / 0.025 | +0.015 / 0.054 |

**结论（反漂移）**

- 收紧容差确实把“绝对偏置”从 A 的 -0.079° 拉回到 D 的 +0.02° 左右；
- 但 σ 从 A 的 0.009–0.013° 变差到 B–D 的 0.016–0.033°；
- 净漂移方向翻转：A 几乎回原位（均值 -0.002°），D 出现 +0.015°/循环的累计漂移；
- C 的首循环有 3 s 未到位离群；D 加 warm-up 后消失，但漂移仍比 A 大。

**这不是“调参成功”**：停稳判据与方向/齿隙耦合，交替 `+2° / -2°` 会把不同方向的
停止相位差累积成净漂移。若验收指标是“回到原位”，A 更好；若指标是“单次绝对
位移”，D 更好。必须先定义指标，再选判据。

- 代码保留旋钮：`jog(..., settle_tol_deg=0.1, settle_hold_s=0.0)` 默认不变；
  `test_hil_repeat.py` 暴露 `--settle-tol` / `--settle-hold` / `--warmup`。
- 数据：`out/hil_repeat_settle010.csv`（A）、`out/hil_repeat_settle005_nohold.csv`（B）、
  `out/hil_repeat_settle005_hold.csv`（C）、`out/hil_repeat.csv`（D）。
- 待办（Slice 0007）：定义验收指标；做单向趋近（README 的齿隙建议）重复性，
  把“停稳判据”从测量里分离出去。
