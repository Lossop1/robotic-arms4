# 系统契约（System Contract）

- 状态：v0.1，2026-12-09
- 适用范围：本仓库的控制系统框架，以及它的第一个宿主 R4 / sim6
- 变更方式：修改本文件必须走 ADR；影响 IPC 的修改必须升 `contracts/ipc` 版本

## 1. 交付物定义

**核心交付物是一套可复用的机械臂控制系统框架**，不是某一台臂。
R4 和 sim6 是第一个宿主与验收夹具；实测数据是框架的证据，不是框架的目的。

“完成”的判据：

1. 第二台机器/第二个应用在不修改核心的前提下接入；
2. 公开契约（API、IPC、profile/sidecar schema）稳定且版本化；
3. 契约测试、实时性测试、故障注入、HIL 门禁全部通过；
4. 旧数据/旧 profile 在声明范围内可读、可回放。

## 2. 系统边界

**范围内**

- 高上层（Python）：公开 API、状态机、规划、运动学、标定、遥测、测试、应用。
- 实时层（C++20）：1 kHz 现场总线、伺服/插补、硬限位、看门狗、安全联锁、故障 latch。
- 两层之间的版本化 IPC 契约，以及 profile / calibration / schema。
- 工具链：仿真后端、契约测试、HIL 脚本、部署与回放。

**范围外（v0.x）**

- 云端/车队/多机器人调度；ROS2 互通；视觉、力控、碰撞检查。
- 功能安全认证（软件不承担安全功能，见 §4）。
- 厂商驱动内部实现；`ethercat-master` 的上游迭代。

**外部依赖**

- `ethercat-master`：**仍在迭代**。它只能作为实时层的受控适配器，不得成为 Python 侧协议；见 ADR 0002。
- 关节驱动器、ESI/PDO 配置、Linux 实时内核。

## 3. 运行时契约

| 项 | 契约 |
|---|---|
| 实时周期 | 1 kHz（1 ms），允许配置更高 |
| 周期抖动 | 目标硬件上 p99.9 ≤ 100 µs；deadline miss = 0（连续 8 h） |
| 实时进程 | 独立进程；PREEMPT_RT；隔离 CPU；SCHED_FIFO；mlockall；热路径无动态分配、无阻塞锁 |
| 上层周期 | 默认 200 Hz；可在契约范围内调整 |
| 命令新鲜度 | 默认 50 ms（可配置 10–200 ms）；超时 RT 进入受控停车/保持 |
| 遥测 | 1 kHz；最新状态始终可读；历史环可丢最旧，但必须计数 |
| 进程故障 | Python 崩溃不得把电机留在最后一条命令上；RT 独立存活并安全停车 |
| 启动顺序 | RT 先起，Python 后连；握手失败拒绝使能 |

## 4. 安全契约

- **硬件急停/安全继电器独立于软件**，直接作用于驱动器；软件急停只是补充。
- 实时层拥有硬限位、速度/力矩上限、看门狗、故障 latch 和受控停车。
- **未标零时绝对角没有物理意义**：RT 必须知道 `homed` 状态；未标零时不判绝对位置限位，
  只保留看门狗、总线丢失、跟随误差等与绝对角无关的保护。
- 上层拥有软限位、规划检查、逆解可达性检查；**不能覆盖或清除 RT 故障**。
- 故障复位：显式 `CLEAR_FAULT` 且条件安全；禁止自动复位。
- v0.x 不做功能安全认证；任何“安全”表述都指软件监控，不指认证安全功能。

## 5. 扩展契约

只开放以下扩展点，其余保持内部：

| 扩展点 | 位置 | 不变量 |
|---|---|---|
| `RobotLink` | Python port | 只暴露语义状态/命令，不暴露现场总线细节 |
| `Kinematics` | Python port | FK/IK 契约 + 极限/可达性语义 |
| `TrajectoryPlanner` | Python port | 时间律、限幅、同步语义 |
| `SafetyPolicy` | Python/RT | 判据与故障码语义 |
| `CalibrationStore` | Python port | 标定按机器人序列号版本化 |
| `TelemetrySink` | Python port | 逐拍数据 + sidecar  provenance |
| `DriveBus` | **RT 内部** | status/send/sdo 的现场总线适配，不跨 IPC |

加一台机器：URDF + profile + calibration，核心不改。
加一种总线：RT 适配器，Python 不改。
加一个应用：只用公开 API，不 import 适配器。

## 6. 版本与兼容

- 框架：语义化版本（semver）。
- IPC：`contracts/ipc/v1` 冻结；布局变更升 v2；读者拒绝其他 major。
- profile / calibration / sidecar：各自 `schema_version`，旧数据至少可读一个 major。
- 插件 API：与框架版本解耦，单独版本号。
- `ethercat-master`：按 commit 固定，不承诺 semver；升级必须重跑适配器契约测试。

## 7. 验收门禁

| 门禁 | 内容 | 现在 |
|---|---|---|
| G0 契约 | IPC 测试向量双语言通过；profile/sidecar schema 校验 | Python 参考实现已有 |
| G1 一致性 | 任何 profile 过同一套 FK/IK/限位/标定检查 | 雏形（sim6） |
| G2 实时 | 目标硬件抖动/deadline miss 预算 | 未建 |
| G3 故障 | 杀上层、断心跳、坏 CRC、总线丢失 → 安全状态 | 未建 |
| G4 HIL | 真驱动器 + 逻辑分析仪/示波器 | 未建 |
| G5 应用验收 | 臂的精度/节拍/任务指标 | 部分台架数据 |
| G6 兼容 | 旧 sidecar/profile 回放 | 未建 |

G0–G4 是框架“完成”的定义；G5 是 R4 发布门禁，不是框架定义。

## 8. 非目标

- 不做“万能机器人 OS”；变化域限定为串联旋转臂 + CiA402 位置/速度模式。
- 不在 v1 引入 ROS2/DDS；需要时作为适配器，不作为核心。
- 不把 Python 放进实时/安全路径。

## 9. 开放问题

1. 实时层最终是继续扩展 `ethercat-master`，还是在新 IPC 契约后重写？
2. 是否需要功能安全认证？若需要，安全功能必须移到认证 PLC/安全继电器。
3. 目标产品形态：内部工具、产品 SDK、还是对外销售的控制器？
4. 长期是否支持第二种现场总线（CANopen/串口）？

## 10. 变更流程

- 架构决策写 `docs/adr/NNNN-*.md`。
- IPC 修改：先改契约与测试向量，再改两端实现；同一提交内两端都过 G0。
- profile/sidecar 修改：升 `schema_version`，提供迁移/读取兼容。
- `ethercat-master` 升级：记录 commit，更新适配器 fixtures，跑 G3/G4。
