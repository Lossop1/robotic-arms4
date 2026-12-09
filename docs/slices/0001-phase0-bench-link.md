# Slice 0001 — Phase 0：用新边界跑通一次台架动作

- 状态：完成（sim 验收通过；emaster 真机验收待跑）
- 日期：2026-12-09
- 契约：IPC v1（已冻结，`contracts/ipc/v1`）

## Goal

Python 高上层通过 `RobotLink` 走 IPC v1（UDP），驱动参考实时层 `rt_ref`；
`rt_ref` 把命令映射到 emaster / sim 总线。完成：

```
enable → hold → jog(J1, +2°) → disable
```

并落一份逐拍 CSV + sidecar。

## Observable

- 状态：`init → enabled → idle`；
- J1 jog 实测 +2.0° ± 0.2°；
- 全程无 fault；
- `out/e2e_bench.csv` + `.meta.json`，sidecar 含
  `robot_id / profile / profile_sha256 / calibration_id`。

## Command

```bash
python tests/test_e2e_bench.py --backend sim
```

真机版本（后续）：

```bash
python tests/test_e2e_bench.py --backend emaster --deployment arm3-idle
```

## Out of scope

- C++ 实时层、共享内存、1 kHz 实时性；
- 第二台机器、标定变更、`bench_capture` 改造；
- 把 `rt_ref` 当作生产实时层（它是契约验证用的参考实现）。

## Touches

- `tools/robot_link.py`（新增，Python 高上层端口）
- `tools/rt_ref.py`（新增，参考实时层）
- `tests/test_e2e_bench.py`（新增，端到端验收）
- `tests/test_status_adapter.py` + fixture（新增，状态映射）
- `docs/ipc-v1.md`（语义澄清：ENABLE 为电平）
- `README.md`（只加验收命令指针）

## Contract changes

- 无字节布局变更，`schema_hash` 不变；
- 澄清 `ENABLE_REQUEST` 为电平语义：持续存在=请求使能，缺失=回 IDLE。

## Rollback

全部为新增文件；不修改现有 `Arm` / `bench_capture` 路径。删除新增文件即可回退。

## Acceptance record

- 2026-12-09，`python tests/test_e2e_bench.py --backend sim`：
  - `init → idle → enabled → idle`；
  - J1 jog `+2.0° -> +2.000°`（阈值 ±0.2°）；
  - 无 fault；
  - 约 90 行落到 `out/e2e_bench.csv`（行数随遥测节奏浮动），
    sidecar `schema 2 / r4 / r4-bench-unhomed`。
- 待办：`--backend emaster --deployment <部署>` 在香橙派上跑同一验收。
