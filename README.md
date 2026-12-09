# R4 四轴机械臂

4 台 LZ12028CH 关节模组搭的四轴臂。CAD → URDF → 模型 → 逆解 → 轨迹 → 伺服 → 台架，
一条链，全部可复跑。

## 机器

| 关节 | 轴 | 原点 (mm) | 软件限位 |
|---|---|---|---|
| J1 腰转 | +Z | (0, 0, 110) | ±170° |
| J2 肩 | +Y | (0, 0, 270) | −90°…+100° |
| J3 肘 | +Y | (0, 36, 530) | −135°…+100° |
| J4 腕滚 | +X | (240, 0, 530) | ±180° |

- 连杆 260 / 304 mm，总质量 19.336 kg，零位末端 (304, 0, 530) mm，
  包围盒与 STEP 独立源偏差 0.00 mm。
- 关节**没有机械限位**，可连续转；上表是软件限位（防绕线/自碰）。
- 工作空间：到 J2 轴 44–564 mm，方位 ±170°，背后 20° 死角 → 绕基座转整圈做不到。
- 驱动器：16384 counts/电机圈、28:1、0.000785 °/count、CSP/CSV（无 CST/MIT）、
  力矩单位 ‰ of 10 N·m、最大 660 °/s（= 110 rpm）。
- 逆解是 157 行闭式解，配套控制栈 1055 行。4 轴对 4 维任务，无冗余、无需数值迭代
  ——这是机型给的便利，不是通用性。

## 跑起来

```
pip install cadquery trimesh numpy scipy vtk fast-simplification matplotlib Pillow paramiko

python tools/check.py                  # 一键门禁：构建 C++ + 离线/仿真测试
python tools/bundle.py                 # 打运行时包到 build/（tar.gz + manifest）
python src/robot/demos/run_all.py      # 三组自检 + 三个 demo，图在 out/，约 40 s
python tests/test_tcp_ik.py            # 纯 Python 逆解 vs r4ctl，2973 位形，3 s
python tests/test_arm_control.py       # 状态机 / jog / 回零 / 限位开关，假主站，15 s
python tests/test_generality.py        # 通用性验收：6 轴 sim6 + 数值 IK，约 15 s
python tests/test_ipc_contract.py      # IPC v1 契约：冻结字节向量 + 非法输入，< 1 s
python tests/test_e2e_bench.py --backend sim  # Phase 0 端到端：Link→IPC→RT→sim，约 5 s
python tools/validate_urdf.py --deep   # 几何/惯量 vs STEP，约 35 s
python tools/export_viewer.py          # 然后双击 tools/viewer/index.html
```

台架（香橙派 `orangepi@192.168.124.81`）：`python tools/opssh.py "hostname"`

Windows 控制台先 `chcp 65001` 并设 `PYTHONIOENCODING=utf-8`，否则中文乱码、`µ` 类字符直接崩。

## 台架跑一遍的流程

全部在香橙派上（`python tools/opssh.py --file <脚本>` 可从本机远程跑）。前提：`enp49s0` 有载波、关节已固定。

**1. 扫码**（确认几台、身份一致）

```
sudo ~/ethercat-master/build/apps/diagnose_slave/emaster-scan enp49s0
```

期望：`slaves=N`，每台 `vendor=0x000C0B00 product=0x00080117 revision=0x00000001`。

**2. 起主站**（外部设点模式；`timeout 180` 是保险，到点自己停）

```
sudo pkill -INT -f 'emaster-master --config-dir'; sleep 1.5; sudo rm -f /tmp/emaster-*.sock
sudo env EMASTER_SETPOINT=1 setsid nohup timeout 180 \
  ~/ethercat-master/build/apps/master/emaster-master \
  --config-dir ~/bench-runtime-lz --deployment arm3-idle > /tmp/arm3-idle.log 2>&1 &
```

等两个 socket 出现：`/tmp/emaster-arm3-idle.sock`、`/tmp/emaster-arm3-idle-sp.sock`。

**3. 查状态**（未使能）

```
python3 - <<'PY'
import socket; s=socket.socket(socket.AF_UNIX,socket.SOCK_STREAM); s.settimeout(3)
s.connect('/tmp/emaster-arm3-idle.sock'); s.sendall(b'status\n'); print(s.recv(16384).decode())
PY
```

期望：`state=3 enabled=0 wkc=N/N`，每轴 `why=disabled`。

**4. 使能并保持**（不动；先用状态里的 `pos` 当目标）

```
python3 ~/ethercat-master/tools/setpoint_send.py --deployment arm3-idle \
  --hold <pos1> <pos2> <pos3> --hz 200 --duration 3
```

期望：`state=4 enabled=1`，状态字 `0x1237`，跑完位置与开始时相同（漂移 < 0.001°）。

**5. 动**：同一条通道，目标 = 当前位置 ± 角度 × 1274.31（`16384 × 28 / 360`，counts/度），200 Hz 发。启动前主站拒收"离当前位置太远"的目标（`external_target_max_offset`，现在 180°）。

**6. 关**：`sudo pkill -INT -f 'emaster-master --config-dir'`，日志应出现"已安全停止并恢复 INIT"。

**三条硬约束**：设点停发超过 200 ms 会标 `why=timeout`；驱动器任何失能（含故障）都没有刹车兜底；`0x607D` 是 ±2e9，等于没设，软限位只在客户端（`tools/bench_arm.py`）。

## 装好之后的顺序（`tools/arm_control.py`）

工业上这一层是 PLCopen 的 `MC_Power` / `MC_Home` / `MC_MoveAbsolute`；这里给了同样的语义，一条命令一个动作：

```
python3 arm_control.py --deployment <三轴部署> status
python3 arm_control.py --deployment <三轴部署> power-on      # 等 state=4 且 enabled=1
python3 arm_control.py --deployment <三轴部署> hold --seconds 3
python3 arm_control.py --deployment <三轴部署> jog --axis 1 --deg 2   # 单轴点动（没装配时只能这样动）
python3 arm_control.py --deployment <三轴部署> dircheck      # 逐轴 ±2°，判方向对不对
python3 arm_control.py --deployment <三轴部署> home --kind datum   # 摆到基准位，读零位读数
python3 arm_control.py --deployment <三轴部署> abs 350 0 450        # 底座系给点
python3 arm_control.py --deployment <三轴部署> rel --dx 10 --dz -5  # 底座系相对
```

装配当天的顺序：**扫码 → `power-on` → `hold` → `dircheck` → `home --kind datum` → 把读到的零位写进标定文件 `tools/calibrations/<机器人>.json`、方向不符的把 `sign` 改成 `-1` → `abs` 小位移 → 收工**。临时也可以继续用 `--offset` / `--sign` 覆盖。

- `--profile` 选机器人档案（默认 `tools/profiles/r4.json`）；`--axes` 覆盖轴数（台架三轴用 3，装配后传 4）。
- `dircheck` 报“方向相反”的轴，把标定里的 `sign` 改成 `-1`（或临时 `--sign`）；三个轴都一致之前不要跑 `abs`。
- `home --kind datum` 只记录，不改任何东西；`--kind stall` 是慢速顶机械端再退 1°，没有基准工装时用。
- 软件急停：任何动作期间，建一个 `/tmp/arm-estop`（或 `--estop-file` 指定的文件）即停，删掉恢复。
- **驱动器不是“直接控制”**：三台的输入模式 `0x2002:1` 都是 **5（梯形曲线）**，不是默认的 1（直接控制）。梯形模式下阶跃目标由驱动器按自己的速度/加减速曲线走过去——实测一步跳 100 counts、保持 1 s 只走了 3 counts，说明梯形限速被设得极低。按厂商手册 `docs/lz-joint/良质关节驱动协议手册.md` §309/§1339，改 `0x70/0x72`（trap 速度/加减速限值，CAN 命令 0x11/0x12）或把 `0x2002:1` 改回 1（直接控制，但跳变会用满速，危险）。
- **没标零之前软限位不生效**（counts/1274.31 得到的绝对角没有物理意义，比下去必然误报）：只有跟随误差、停滞、目标突变三个保护；标零或加 `--homed` 后才检查限位。

**离线自检**（不需要硬件）：`python tests/test_arm_control.py` 起假主站把上面全跑一遍，判据是使能成功、保持漂移 0、相对移动 20 mm 误差 < 2 mm、三轴方向一致。

## 现在能用

现场只跑 CSP 位置模式：不发力矩前馈、不读力矩反馈、不做力控。目标是**位置准**。

| 项 | 数 | 口径 |
|---|---|---|
| **单轴台架（2026-11-09）** | 暖机后 10 次 ±15°：散布 72–111 mdeg、反向差 −12~+92 mdeg；±180° 回零差 −24 mdeg | **真机，空载，未标零**；到位后有约 0.003°/s 漂移（未解释） |
| **三轴首测（2026-11-04）** | 保持 3 s 漂移 0/0/0.0008°，+8° 跟随 0.695°，`wkc=9/9` | **真机 CSP，3 台良质**（`data/bench/arm3-first-poweron.json`） |
| 逆解回代（4978 个随机位形） | 5.98e-16 m，0 次换支 | 几何 |
| 轨迹 | S 曲线四轴同步，0 越限 | 关节指令 |
| 台架单轴 ±10° | 峰值 0.521°、RMS 0.166°、稳态滞后 0.144° | **真机 CSP** |
| 等效延迟 | 50 ms（1 Hz 相位滞后 18° 反推） | 真机 |
| 误差预测 | 8 °/s → 0.40° ≈ 3.5 mm @500 mm | 延迟模型 |
| 重复性（8° 位姿，单向 20 次） | σ 1.3 mdeg | 真机 |
| 反向差（8° 位姿，多向趋近） | 121 mdeg ≈ 7 arcmin ≈ 1.1 mm @500 mm | 真机 |
| 编码器量化 | 0.000785° = 6.9 µm @500 mm | 硬件 |
| 仿真跟踪（ctc，力矩级） | RMS 0.0385° | 仿真，**不代表真机** |

## 位置误差从哪来

真机的位置不准，四笔加起来：

1. **跟随误差（运动时）= 延迟 × 速度**，约 50 ms。这一笔最大，也最容易压。
2. **停稳后的重复性**：8° 位姿 σ 1.3 mdeg 很干净；0°/4° 位姿被散布污染成 38–70 mdeg，测不干净。
3. **绝对精度**：URDF 是 CAD 名义尺寸，零位和杆长没标过，可能比重复性还大，现在等于未知。
4. **齿隙**：8° 位姿量到反向差 121 mdeg（7 arcmin，≈1.1 mm @500 mm）。定位任务一律单向趋近就能避开这一笔。

## 下一步（只动位置）

1. `0x60FF` 速度前馈同向重测（`tools/bench_traj.py --vel-ff`）：上次 0.521° → 0.290°，但两向反了，不算数。
2. 降速 / 加密设点兜底：位置环增益写不进去（`0x2008` 厂家对象，改不了），带宽 1.2–1.8 Hz 是硬约束，
   跟随误差只能靠「动得慢 + 点更密」来压（设点现在 200 Hz，可试 500 Hz）。
3. 零位 + TCP 标定：绝对精度这一笔，重复性救不了。
4. 趋近方向统一（单向定位），把齿隙那 1.1 mm 从落点里拿掉。

其余（圆角过渡、圆弧精度、整机 ISO 9283）在各次提交与 `tools/` 脚本里。

## 现在不能用

- **台架 +36°/5 s** 那组（终点 0.014°）：原始 CSV 没入库，只有记录。
- **摩擦前馈**：仿真里负收益，现场本来不用，先放着。
- **力矩的绝对 N·m**：按 100 N·m 当量级用，不标定，不影响上面任何一条。
- **标定**（DH / TCP / 零位）、**碰撞检查**、**整机四轴**：都没有。

## 控制系统架构（契约优先）

核心交付物是**控制系统框架**，R4 / sim6 是宿主。两层：

```
Python 上层：API / 规划 / 运动学 / 标定 / 遥测 / 测试
        │  版本化 IPC（共享内存 / UDP）
C++20 实时层：1 kHz 现场总线 / 伺服 / 安全联锁
```

规范以文档和契约文件为准，README 只放指针：

- `docs/system-contract.md`：实时、安全、扩展、版本、验收门禁。
- `docs/ipc-v1.md`：消息布局与语义；参考实现 `contracts/ipc/v1/ipc_v1.py`。
- `docs/adr/0001-two-language-control-stack.md`：语言与分层决策。
- `docs/adr/0002-emaster-as-versioned-adapter.md`：`ethercat-master` 仍在迭代，只做受控适配器；Python 不解析它的协议。
- `rt/`：C++ 实时层骨架（Phase 0）；构建见 `rt/CMakeLists.txt`。

契约测试双语言共用同一组字节向量：`python tests/test_ipc_contract.py`。

## 通用性：换机器只换三样

运动核心（`Arm` / `Guard` / 状态机 / `bench_capture`）不写死轴数、counts/度、限位或机型公式。换机器只动三个接缝：

| 接缝 | 文件 | 管什么 |
|---|---|---|
| 机器人档案 + 标定 | `tools/profiles/*.json`、`tools/calibrations/*.json` | URDF、轴数与关节限位、counts 换算、运动学后端、安全阈值、零位/方向/TCP |
| 驱动总线 | `tools/drive_bus.py` | unix EtherCAT 真主站 / tcp 假主站，统一 `status` / `send` / `sdo_read` |
| 运动学后端 | `tools/ik_backends.py` | `r4-closed-form`（这台 4 轴） / `numeric-dls`（任意串联臂，numpy，离线/仿真） |

加一台机器：写 URDF → 填 `tools/profiles/<id>.json` → 填 `tools/calibrations/<id>.json`。核心代码一行不改。

**验收方法**（不需要硬件）：`python tests/test_generality.py`。它加载 r4 与 sim6 两份档案，用数值 IK 在 20 个位形上回代，再用**同一个** `Arm` 状态机驱动 6 轴假主站跑 `power_on / hold / move_rel / dircheck / jog / home`。核心文件里搜不到“6 轴”或“sim6”——这是通用性的验收标准。

真机部署整体推运行时：`python tools/push_runtime.py`（脚本 + 总线/档案/IK 模块 + `profiles/`、`calibrations/`）。

## 约定

- **一条测试记录 = CSV + sidecar**：逐拍 CSV 只装数据，配置放同名 `.meta.json`（`schema_version` / `robot_id` / `profile` / `calibration_id`、设备/部署/拓扑与主站状态、每轴驱动器参数、轨迹与速度、零点、软件版本、时间）。`bench_capture.py` 会自动写 sidecar；拓扑默认记“轴数 @ 部署”，从站型号/编号用 `--topology` 写明。手工跑的要补。
- **测试必须落盘**：每次真机测试都要有逐拍 CSV。跑法：
  `python3 ~/arm-tools/bench_capture.py --deployment <部署> --kind {quad45,base20,j1_180} --out /tmp/x.csv`，
  再用 `python tools/fetch_bench.py /tmp/x.csv data/bench/x_<日期>.csv` 拉回仓库（CSV 与同名 `.meta.json` 一起拉，sidecar 里的 `csv` 字段会改写成入库文件名）。
  2026-11-09 第一批测试只在终端里丢掉过，逐拍数据已不可恢复：`quad45_20261109.csv`、`j1_180_90degs_20261109.csv`、`base20_20261109.csv` 是重跑后的。

- README 是唯一**用户说明书**；架构决策与 IPC 契约以 `docs/`、`contracts/` 为准，README 只放指针，同一事实不重复写。
- 目录按角色入桶：`src/ tests/ tools/ data/ external/`；架构与契约另放 `docs/`、`contracts/`；路径从仓库根派生，不写死。
- 实测数据源：`data/bench/joint-test-result.json`，`config.py` 从它派生。

MIT，Copyright (c) 2026 Lossop1。
