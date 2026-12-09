# IPC v1 契约（Python 上层 ↔ 实时层）

- 状态：v1.0，2026-12-09
- 规范实现：`contracts/ipc/v1/ipc_v1.py`
- 验收向量：`contracts/ipc/v1/test_vectors.json`
- 兼容策略：v1 冻结；任何字段布局变更升 v2，不得原地修改

本契约与传输无关：本机共享内存、远程 UDP 使用**同一组消息**。
字节序固定小端，结构体无隐式填充（`struct` 格式已显式控制）。

## 1. 角色与通道

- **Python 上层**：产生 `command`，消费 `telemetry` / `event`，发起握手。
- **实时层**：消费 `command`，产生 `telemetry` / `event` / `hello`，拥有状态机与安全联锁。

| 通道 | 方向 | 语义 |
|---|---|---|
| command | Python → RT | 最新值优先；旧命令可被覆盖；新鲜度由 RT 判定 |
| telemetry | RT → Python | 1 kHz 周期快照；允许丢最旧，必须计数 |
| event | RT → Python | 故障/急停/状态变化等边沿事件；不丢 |
| hello | RT → Python | 能力、版本、schema、超时参数；启动握手 |

## 2. 通用包头（32 字节）

| 偏移 | 大小 | 字段 | 类型 | 说明 |
|---:|---:|---|---|---|
| 0 | 4 | magic | bytes | `RCIP` |
| 4 | 2 | version | u16 | 当前 1 |
| 6 | 2 | msg_type | u16 | 1 command / 2 telemetry / 3 event / 4 hello |
| 8 | 4 | seq | u32 | 发送方递增；回绕合法 |
| 12 | 8 | t_mono_ns | u64 | 发送方单调时钟（ns）；同机共享同一时钟域 |
| 20 | 2 | n_axes | u16 | 轴数；hello/event 为 0 |
| 22 | 2 | flags | u16 | 仅 command 使用 |
| 24 | 4 | payload_bytes | u32 | 不含包头 |
| 28 | 4 | crc32 | u32 | 对“CRC 置 0 的包头 + payload”做 IEEE CRC32 |

## 3. command（Python → RT）

payload = n_axes × 24 字节。

| 偏移 | 大小 | 字段 | 类型 | 说明 |
|---:|---:|---|---|---|
| 0 | 4 | q_cmd_counts | i32 | 目标位置（counts） |
| 4 | 4 | dq_ff_counts_s | i32 | 速度前馈（counts/s） |
| 8 | 2 | tau_ff_permille | i16 | 力矩前馈（‰ 额定） |
| 10 | 2 | kp | i16 | 预留：上层不建议写增益 |
| 12 | 2 | kd | i16 | 预留 |
| 14 | 2 | mode | u16 | 驱动器模式，默认 8（CSP） |
| 16 | 4 | flags | u32 | 轴级 flags，v1 全 0 |
| 20 | 4 | reserved | u32 | 必须 0 |

全局 flags（包头）：

| 位 | 名称 | 语义 |
|---:|---|---|
| 0 | ENABLE_REQUEST | **电平**：持续存在=请求使能；缺失=回 IDLE |
| 1 | CLEAR_FAULT | 请求清除 latch（条件安全时） |
| 2 | ESTOP_REQUEST | 软件急停请求 |
| 3 | HEARTBEAT | 仅维持新鲜度，不改变目标 |
| 4–15 | 保留 | 必须 0 |

## 4. telemetry（RT → Python）

payload = 32 字节 info + n_axes × 24 字节。

### 4.1 info（32 字节）

| 偏移 | 大小 | 字段 | 类型 | 说明 |
|---:|---:|---|---|---|
| 0 | 4 | cycle | u32 | RT 周期计数 |
| 4 | 2 | state | u16 | 0 init / 1 idle / 2 enabled / 3 fault / 4 estop |
| 6 | 2 | wkc | u16 | 工作时钟 |
| 8 | 2 | wkc_expect | u16 | 期望 WKC |
| 10 | 2 | reserved | u16 | 0 |
| 12 | 4 | fault_code | u32 | 位掩码，见 §6 |
| 16 | 4 | deadline_miss | u32 | 累计超时周期数 |
| 20 | 4 | cmd_age_us | u32 | 最近有效命令年龄 |
| 24 | 4 | ring_drops | u32 | 遥测环累计丢弃 |
| 28 | 4 | reserved | u32 | 0 |

### 4.2 每轴（24 字节）

| 偏移 | 大小 | 字段 | 类型 |
|---:|---:|---|---|
| 0 | 4 | pos_counts | i32 |
| 4 | 4 | target_counts | i32 |
| 8 | 4 | vel_counts_s | i32 |
| 12 | 4 | torque_permille | i32 |
| 16 | 2 | status_word | u16 |
| 18 | 2 | error_code | u16 |
| 20 | 2 | mode | u16 |
| 22 | 2 | reserved | u16 |

## 5. hello（RT → Python，32 字节）

| 偏移 | 大小 | 字段 | 类型 | 说明 |
|---:|---:|---|---|---|
| 0 | 2 | min_version | u16 | 支持的最低 IPC 版本 |
| 2 | 2 | max_version | u16 | 支持的最高版本 |
| 4 | 4 | schema_hash | u32 | 布局哈希（参考实现提供） |
| 8 | 4 | max_axes | u32 | 最大轴数 |
| 12 | 4 | capabilities | u32 | 位掩码，见 §6 |
| 16 | 4 | command_timeout_ms | u32 | 命令新鲜度阈值 |
| 20 | 4 | telemetry_hz | u32 | 遥测频率 |
| 24 | 4 | rt_cycle_us | u32 | RT 周期 |
| 28 | 4 | reserved | u32 | 0 |

## 6. event（16 字节）与枚举

| 偏移 | 大小 | 字段 | 类型 |
|---:|---:|---|---|
| 0 | 4 | event_code | u32 |
| 4 | 4 | detail | u32 |
| 8 | 8 | t_mono_ns | u64 |

事件码：1 fault_set / 2 fault_cleared / 3 estop / 4 state_change / 5 config / 6 watchdog。

故障位（`fault_code`）：
`follow` bit0、`over_speed` bit1、`over_current` bit2、`over_torque` bit3、
`watchdog` bit4、`hw_estop` bit5、`bus_loss` bit6、`config` bit7、
`sw_estop` bit8、`limit` bit9、`other` bit15。

能力位（`capabilities`）：`shm` bit0、`udp` bit1、`hw_estop` bit2、`brake` bit3。

## 7. 状态机与故障语义

```
INIT --握手成功、配置装载--> IDLE
IDLE --ENABLE_REQUEST 且所有轴就绪--> ENABLED
ENABLED --故障/急停/命令超时--> FAULT / ESTOP
FAULT --CLEAR_FAULT 且条件安全--> IDLE
ESTOP --硬件急停释放 + CLEAR_FAULT--> IDLE
```

- 状态由 RT 拥有；Python 只能请求，不能直接写状态。
- FAULT/ESTOP 下除 `CLEAR_FAULT`/`ESTOP_REQUEST` 外的命令忽略。
- 任何故障先 latch，再进入受控停车；不允许自动恢复。
- `CLEAR_FAULT` 在故障源仍存在时必须被拒绝，并在 `event.detail` 里返回原因。

## 8. 时序、新鲜度、背压

- command 是**最新值**语义：RT 每周期读最近一条；旧命令可被覆盖。
- RT 用收到命令的本地单调时间计算年龄；超过 `command_timeout_ms`：
  触发 `watchdog`，进入受控停车（FAULT 或 IDLE，取决于配置）。
- heartbeat 只维持新鲜度，不改变目标；上层无运动时也必须按 ≤ 超时/2 发送。
- telemetry 1 kHz；共享内存环满时丢最旧并增加 `ring_drops`；
  **RT 永不阻塞在 Python 上**。
- event 不丢；环满视为契约违反，RT 置 `config`/`other` 故障。

## 9. 握手与版本

1. RT 启动后写 `hello`（共享内存控制块 + UDP 广播到配置地址）。
2. Python 校验 `min_version ≤ 1 ≤ max_version`、`schema_hash` 匹配、轴数一致。
3. Python 发送首条 command（HEARTBEAT）表示就绪。
4. 不兼容：Python 拒绝启动；RT 保持 IDLE，不使能。

`schema_hash` 由字段布局计算；参考实现见 `ipc_v1.schema_hash()`。
修改布局 = 升 v2 + 更新向量；v1 实现必须拒绝未知 major。

## 10. 传输绑定

### 10.1 共享内存（本机默认）

建议布局（实现可调整，但必须在控制块暴露同等信息）：

```
Control block
  magic "RCIPSHM", version, schema_hash, max_axes
  rt_pid, rt_state, hb_rt_ns, hb_py_ns
  cmd: seqlock 保护的最新值槽（seq 偶/奇，512 B）
  telem: SPSC 环（capacity 1024，slot 512 B，head/tail u64，drops u64）
```

- 命令槽用 seqlock：读者重试直到前后 seq 一致；写者不阻塞。
- 遥测环 SPSC：RT 写 head，Python 读 tail；满则覆盖最旧并计数。
- 可选 eventfd 唤醒；RT 允许按 1 kHz 轮询，不依赖唤醒。
- 内存序：acquire/release；禁止在 RT 侧做 futex 等待。
- 路径：`/dev/shm/robotctl-<name>`，权限 0660，同用户/组。

### 10.2 UDP（远程/调试）

- 一条消息一个 datagram；最大 16 轴，单包 < 512 B，不依赖分片。
- 失序/丢包用 seq 检测；不重传，按最新值语义处理。
- v1 仅用 CRC，不做加密/认证；默认只绑定 loopback 或受信网段。

## 11. 安全与错误处理

- 解码前校验长度；任何非法消息：丢弃 + 计数；连续非法达到阈值 → `config` 故障。
- CRC/长度/magic/版本错误一律 fail-closed，不执行部分命令。
- RT 不信任上层：轴数、限位、速度、力矩在 RT 侧再校验一次。
- 急停路径：硬件急停 > RT 监控 > 上层软件急停；上层失联由 RT 看门狗兜底。

## 12. 一致性测试

- 参考实现：`python contracts/ipc/v1/ipc_v1.py --selftest`
- 测试向量：`contracts/ipc/v1/test_vectors.json`（6 valid + 4 invalid）
- C++/Rust 实现必须：
  1. 对每个 valid 向量解码结果与 `expect` 一致；
  2. 重新编码得到完全相同的字节；
  3. 对每个 invalid 向量拒绝并给出对应错误。
- 额外测试：seq 回绕、0/16 轴、CRC 翻转、截断、magic/version 错误。

## 13. 与 `ethercat-master` 的关系

`ethercat-master` 仍在迭代，**它的状态行/ES 帧格式不是本契约的一部分**。

- 实时层里的适配器把 emaster 的 `status` 行和设点帧映射为本契约的语义消息；
- Python 侧永远不解析 emaster 文本/二进制协议；
- emaster 按 commit 固定；升级后重跑适配器 fixtures 与 G3/G4；
- 如果 emaster 的格式变化，适配器 fail-fast（`config` 故障），不得静默降级；
- 长期若重写实时层，本契约保持不变，替换的是适配器实现。

## 14. Phase 0 参考实时层

`tools/rt_ref.py` 是本契约的**参考实现**，用于在 C++ 实时层存在之前验证
Python 上层、IPC 编解码和 emaster 适配语义。它不是生产实时层：

- 单线程、200 Hz、UDP，不做共享内存与 1 kHz 抖动保证；
- 状态机/看门狗/故障语义按本契约实现；
- 真机路径只通过 `DriveBus` 适配器，不把 emaster 文本协议泄漏给上层；
- C++ 实时层落地后，用同一组契约测试替换它，Python 上层不变。
