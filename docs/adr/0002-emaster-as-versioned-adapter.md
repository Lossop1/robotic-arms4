# ADR 0002：把 `ethercat-master` 当作受控适配器

- 状态：Accepted
- 日期：2026-12-09
- 决策者：项目维护者
- 相关：`docs/ipc-v1.md` §13、`docs/system-contract.md` §6

## 背景

`ethercat-master` 仍在迭代：状态行字段、设点帧、启动参数都可能变化。
当前 Python 侧直接解析它的 `status` 文本行和 `ES` 帧，这会让 Python 与一个
**不稳定的外部协议**耦合，违背“控制系统是核心交付物”的定位。

## 决策

1. `ethercat-master` 只是实时层的一个**适配器实现**；`contracts/ipc/v1` 才是稳定契约。
2. Python 侧永远不解析 emaster 的 `status` 行或 `ES` 帧；只消费语义 IPC 消息。
3. 适配器只声明支持一个**最小字段子集**：
   - 顶层：`state`、`enabled`、`wkc`、`wkc_expect`、`axes`；
   - 每轴：`pos`、`target_pos`、`status`/`error`、`mode`；
   - 设点：位置 counts、速度前馈、力矩前馈。
   其余文本/日志字段忽略。
4. emaster 按 commit 固定（不是 semver）；升级必须：
   - 更新适配器 fixtures；
   - 重跑 G3 故障注入与 G4 HIL；
   - 若字段缺失/格式变化，适配器 **fail-fast**（`config` 故障），不得静默降级。
5. 长期若重写实时层，IPC 契约不变，替换适配器实现即可。

## 后果

- Python 与 emaster 解耦；emaster 迭代不会穿透到上层 API/测试。
- 需要维护适配器与录制 fixtures；这是一笔明确的、可控的成本。
- 适配器成为实时层里最接近外部依赖的模块，必须保持薄、可测、无业务逻辑。

## 备选方案

- **让 Python 直接适配 emaster**：拒绝；耦合会随 emaster 迭代不断泄漏。
- **冻结 emaster 协议**：不可行；上游仍在迭代。
- **立即重写实时层**：风险高；先用适配器 + 契约，逐步替换。

## 落地检查

- 适配器代码只依赖 emaster 的最小字段子集；未知字段忽略并计数。
- 仓库内保存 `tests/fixtures/emaster_status/` 录制样本（升级时更新）。
- Python 侧 grep 不到 `emaster`/`status` 行解析逻辑；只出现 `RobotLink` 语义接口。
