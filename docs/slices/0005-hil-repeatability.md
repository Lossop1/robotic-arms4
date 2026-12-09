# Slice 0005 — 正式 idle 部署 + 重复性 HIL 基线

- 状态：完成
- 日期：2026-12-09
- 契约：IPC v1（已冻结）
- 前置：Slice 0004（单次真机 e2e 通过）

## Goal

1. 用 `ethercat-master` 的**正规生成配置**启动 3 从站 idle：
   `config-runtime-triple` / `orangepi-bench-triple-idle`
   （来源 `config/deployments/orangepi_bench_triple_idle.json`，
   `motion_profile_id=null`，不再使用临时 `config-runtime-hil`）。
2. 同一 J1 做 `N=10` 个 `+2° / -2°` 循环，记录每循环误差与净漂移，
   形成真机重复性基线。

## Observable

- 每个循环 `|Δ+ - 2°| ≤ 0.25°`、`|Δ- + 2°| ≤ 0.25°`；
- 无 fault；每循环净漂移单独报告；
- `out/hil_repeat.csv` + `.meta.json`（summary + stats + provenance）；
- 10 个循环全部完成。

## Commands

主站（香橙派）：

```bash
sudo env EMASTER_SETPOINT=1 setsid nohup timeout 300 \
  ~/ethercat-master/build/apps/master/emaster-master \
  --config-dir ~/ethercat-master/config-runtime-triple \
  --deployment orangepi-bench-triple-idle > /tmp/triple-idle.log 2>&1 &
```

外部实时层（香橙派）：

```bash
cd ~/arm-tools && setsid nohup ./rt/build/rt_cpp \
  --bus=unix --deployment=orangepi-bench-triple-idle --axes=3 \
  --counts-per-deg=1274.311111 \
  --q-min=-170,-90,-135 --q-max=170,100,100 \
  --sign=1,1,1 --offset=0,0,0 --margin=3 --homed=0 \
  --hz=200 --telemetry-hz=50 --timeout-ms=50 \
  --cmd-port=47855 --duration=180 < /dev/null > /tmp/rt_cpp.log 2>&1 &
```

主机侧：

```bash
python tests/test_hil_repeat.py --cycles 10 --deg 2.0 \
  --rt-host 192.168.124.81 --cmd-port 47855
```

## Out of scope

- 小时级连续运行、热漂；
- 其他轴/多轴联动；
- 绝对精度（需要外部测量基准）；
- 共享内存/1 kHz。

## Touches

- `tests/test_hil_repeat.py`（新增）
- 本切片卡与验收记录

## Contract changes

无。

## Safety / rollback

- 主站 `timeout 300`；RT 看门狗 50 ms；异常 `pkill -x rt_cpp` / `pkill -INT` 主站。
- 代码回退：删除新增测试即可；不影响运行时。

## Acceptance record

- 2026-12-09，`config-runtime-triple` / `orangepi-bench-triple-idle`（3 从站）：
  - 10 个 `+2° / -2°` 循环全部完成，无 fault；
  - `+2°`：均值 `1.921°`，σ `0.0086°`，范围 `1.903–1.934°`；
  - `-2°`：均值 `-1.923°`，σ `0.0127°`，范围 `-1.941–-1.903°`；
  - 每循环净漂移：均值 `-0.0016°`，最大绝对值 `0.0275°`；
  - `out/hil_repeat.csv` + `.meta.json`（10 行 + stats + provenance）。
- 观察：存在约 `-0.079°` 的系统偏置，来自 `jog` 的停稳判据（误差 ≤0.1° 即返回）；
  重复性本身很好。若要压偏置，可把判据收紧到 0.05°，代价是每循环更慢。
- 主站日志：安全停止并恢复 INIT；停机分类 `BUS_LINK_DROPPED`，整帧缺失 1 次
  （各站仍应答，控制结果正常）。
- 收尾：恢复 `bench-runtime-lz` 的原 catalog，删除临时 `config-runtime-hil`；
  真机配置统一使用正规生成的 `config-runtime-triple`。
