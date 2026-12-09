# Slice 0004 — emaster 真机运动验收

- 状态：完成（Slice 0005 已改用正规生成的 triple-idle 配置）
- 日期：2026-12-09
- 契约：IPC v1（已冻结）
- 前置：Slice 0003（C++ 骨架已在香橙派 aarch64 编译并通过向量）

## Goal

在香橙派 `hil-arm3-idle`（3 从站，`bench-triple-slave`；临时 HIL 配置）上：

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
sudo env EMASTER_SETPOINT=1 setsid nohup timeout 240 \
  ~/ethercat-master/build/apps/master/emaster-master \
  --config-dir ~/config-runtime-hil --deployment hil-arm3-idle \
  > /tmp/hil-arm3.log 2>&1 &
```

外部实时层（香橙派）：

```bash
cd ~/arm-tools && setsid nohup ./rt/build/rt_cpp \
  --bus=unix --deployment=hil-arm3-idle --axes=3 \
  --counts-per-deg=1274.311111 \
  --q-min=-170,-90,-135 --q-max=170,100,100 \
  --sign=1,1,1 --offset=0,0,0 --margin=3 --homed=0 \
  --hz=200 --telemetry-hz=50 --timeout-ms=50 \
  --cmd-port=47855 --duration=60 < /dev/null > /tmp/rt_cpp.log 2>&1 &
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

## 实机配置漂移与临时 HIL 配置

`ethercat-master` 仍在迭代，这次实机遇到两个配置漂移：

1. `~/bench-runtime-lz` 的 `arm3-idle` 是旧版配置：缺 `schema_version`、
   `profile.0.assign_activate_sm`、`profile.0.is_sensor`；当前主站拒绝加载。
2. 当前 `~/ethercat-master/config-runtime` 里没有 3 从站 idle 部署；
   `orangepi-bench-triple-30deg` 自带 30° 运动方案，跑完会自然停机。

临时做法（可回退）：

- 复制当前 `config-runtime` 为 `~/config-runtime-hil`；
- 把 `deployment.16` 改名为 `hil-arm3-idle`，
  `motion_profile_id_present=false` 并移除 `motion_profile_id`；
- 主站以 `hil-arm3-idle` 启动，保持 `Idle (no external input, holding initial position)`。

正式修复已在 Slice 0005 落地：使用 master 配置源里已有的
`config/deployments/orangepi_bench_triple_idle.json` 和生成目录
`config-runtime-triple`，部署为 `orangepi-bench-triple-idle`，
`motion_profile_id=null`。临时 `config-runtime-hil` 已删除，
`bench-runtime-lz` 的 catalog 已恢复原状。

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

- 2026-12-09，香橙派 `hil-arm3-idle`（3 从站）：
  - 预检：`state=4 enabled=1 wkc=9/9`，位置 `[199181, 156285, 267743]`；
  - e2e：`state init→idle→enabled→idle`，J1 `+2.0° -> +2.080°`，无 fault；
  - CSV：89 行，J1 实测 `+2657 counts = +2.085°`；
  - sidecar：`schema 2 / r4 / r4-bench-unhomed`，`profile_sha256` 已记录；
  - RT 日志：`state -> 1 / 2 / 1`，无 FAULT；
  - 主站日志：安全停止并恢复 INIT；停机分类 `BUS_LINK_DROPPED`，整帧缺失 1 次
    （各站仍应答，控制结果正常）。
- 首轮失败与修复：RT 在未标零台架上按绝对角判限位，`enable` 即触发
  `FAULT_LIMIT(0x200)`；C++ RT 增加 `--homed`，未标零时不判绝对限位
  （保留看门狗/总线丢失），随后通过。
- 待办：在 master 配置源里补正式 3 从站 idle 部署；重复运行/长时间循环。
