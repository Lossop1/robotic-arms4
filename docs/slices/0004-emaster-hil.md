# Slice 0004 — emaster 真机运动验收

- 状态：进行中
- 日期：2026-12-09
- 契约：IPC v1（已冻结）
- 前置：Slice 0003（C++ 骨架已在香橙派 aarch64 编译并通过向量）

## Goal

在香橙派 `arm3-idle`（3 从站，`bench-triple-slave`）上：

```
C++ rt_cpp (unix emaster)  ← IPC v1/UDP ←  主机 RobotLink
enable → hold → jog(J1, +2°) → disable
```

并落一份 CSV + sidecar。

## Observable

- 预检：`state=3 enabled=0 wkc=9/9`，3 轴位置可读；
- 状态 `init → idle → enabled → idle`；
- J1 jog `+2.0° ±0.2°`（梯形限速下允许更长停稳）；
- 全程无 fault；主站日志无错误；
- 主机侧 `out/e2e_bench.csv` + `.meta.json`。

## Commands

预检与主站（香橙派）：

```bash
sudo emaster-scan enp49s0                     # 期望 slaves=3
sudo env EMASTER_SETPOINT=1 setsid nohup timeout 180 \
  ~/ethercat-master/build/apps/master/emaster-master \
  --config-dir ~/bench-runtime-lz --deployment arm3-idle \
  > /tmp/arm3-idle.log 2>&1 &
```

外部实时层（香橙派）：

```bash
cd ~/arm-tools && nohup ./rt/build/rt_cpp \
  --bus=unix --deployment=arm3-idle --axes=3 \
  --counts-per-deg=1274.311111 \
  --q-min=-170,-90,-135 --q-max=170,100,100 \
  --sign=1,1,1 --offset=0,0,0 --margin=3 \
  --hz=200 --telemetry-hz=50 --timeout-ms=50 \
  --cmd-port=47855 --duration=60 > /tmp/rt_cpp.log 2>&1 &
```

主机侧验收：

```bash
python tests/test_e2e_bench.py --backend emaster --external-rt \
  --rt-host 192.168.124.81 --cmd-port 47855
```

收工：

```bash
pkill -f 'rt/build/rt_cpp'
sudo pkill -INT -f 'emaster-master --config-dir'
```

## Out of scope

- 其他轴/多轴联动、长时间循环、重复性统计；
- 硬件急停接线、功能安全；
- 标定变更、绝对精度；
- 共享内存/1 kHz。

## Touches

- `tests/test_e2e_bench.py`：`--external-rt` / `--rt-host` / `--cmd-port`。
- `tools/robot_link.py`：jog 停稳判据（3 s 内位置误差 ≤0.1° 且稳定）。
- 本切片卡与验收记录。

## Contract changes

无；IPC v1 布局/`schema_hash` 不变。

## Safety / rollback

- 主站 `timeout 180`；RT 看门狗 50 ms；命令停发 RT 进入 FAULT。
- 异常立即 `pkill -INT emaster-master`，驱动器失能（无刹车兜底，现场需扶住/固定）。
- 代码回退：去掉 `--external-rt` 即回到本地 sim/rt_ref 路径。

## Acceptance record

- 待填。
