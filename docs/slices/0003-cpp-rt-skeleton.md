# Slice 0003 — C++ 实时层骨架

- 状态：完成（Windows/MinGW + sim；香橙派 aarch64 编译/向量通过）；emaster 运动验收待现场确认
- 日期：2026-12-09
- 契约：IPC v1（已冻结）

## Goal

用 C++ 实现 IPC v1 的实时侧骨架：

- `hello / command / telemetry / event` 编解码；
- 状态机、看门狗、故障 latch、限位；
- 总线适配：`tcp` sim_master、`unix` emaster；
- 通过同一组冻结向量和同一套端到端验收，替换 Python `rt_ref` 的位置。

## Observable

- C++ 对 6 个 valid 向量解码/重编码逐字节一致，拒绝 4 个 invalid 向量；
- `python tests/test_e2e_bench.py --backend sim --rt-exe <binary>`：
  `init → enabled → idle`，J1 jog `+2.0° ±0.2°`，无 fault，CSV+sidecar 落盘。

## Commands

Windows（MinGW）：

```bash
mkdir -p build
g++ -std=c++17 -O2 -Wall -Wextra -o build/rt_cpp.exe rt/src/main.cpp -lws2_32
python tests/test_ipc_contract.py
python tests/test_e2e_bench.py --backend sim --rt-exe build/rt_cpp.exe
```

Linux / 香橙派：

```bash
cmake -S rt -B build/rt -DCMAKE_BUILD_TYPE=Release
cmake --build build/rt -j
RT_CPP_BIN=build/rt/rt_cpp python3 tests/test_ipc_contract.py
python3 tests/test_e2e_bench.py --backend sim --rt-exe build/rt/rt_cpp
```

真机（香橙派，同一二进制）：

```bash
python3 tests/test_e2e_bench.py --backend emaster --deployment arm3-idle \
  --rt-exe build/rt/rt_cpp
```

## Out of scope

- 共享内存、1 kHz 实时性、持久化 PDO/DC 同步；
- C++ 侧 profile JSON 解析（Phase 0 用 CLI 传限位/换算）；
- 真实 emaster HIL、硬件急停、功能安全；
- 用 `rt_cpp` 替换生产实时层（当前是骨架）。

## Touches

- `rt/`（新增：`ipc_v1.hpp` / `net.hpp` / `bus.hpp` / `main.cpp` / `CMakeLists.txt`）
- `tests/test_ipc_contract.py`（可选 C++ 向量验收）
- `tests/test_e2e_bench.py`（`--rt-exe`）
- `.gitignore`（`build/`）
- `README.md`（架构段落加指针）

## Contract changes

无；字节布局与 `schema_hash=0xc1300260` 不变。

## Rollback

删除 `rt/`、去掉 `--rt-exe` 即可回到 Python `rt_ref`；`tests/test_ipc_contract.py`
在未构建 C++ 时会自动跳过。

## Acceptance record

- 2026-12-09，MinGW g++ 8.1（C++17）：
  - `build/rt_cpp.exe --selftest`：6 valid + 4 invalid 全部符合冻结向量；
  - `test_e2e_bench --backend sim --rt-exe build/rt_cpp.exe`：
    `jog J1 +2.0° -> +2.000°`，无 fault，CSV+sidecar 落盘，`结果: OK`。
- 2026-12-09，香橙派 6plus（aarch64，g++ 13.3 / cmake 3.28）：
  - `cmake -S rt -B rt/build -DCMAKE_BUILD_TYPE=Release` 编译通过；
  - `RT_CPP_BIN=rt/build/rt_cpp python3 tests/test_ipc_contract.py`
    → `6 valid + 4 invalid` 全部通过。
- 待办：运动 e2e（`--backend emaster`）需要主站启动、关节固定和现场确认（Slice 0004）。

## Notes

- 本机 MinGW 8.1 只支持到 C++17；代码避开 C++20 专属特性。CMake 目标 C++17，
  香橙派/CI 可自行升到 C++20。
- 骨架里 `status()` 每次新建 TCP 连接（sim_master 的实现如此），因此遥测率低于
  50 Hz；这正好说明它不是生产实时层。真实实时层应直接读 PDO/共享内存。
- `UnixBus` 用 `#ifndef _WIN32` 隔离，Windows 构建不包含。
