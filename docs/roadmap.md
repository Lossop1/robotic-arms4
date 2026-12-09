# 路线图与当前状态

> 唯一当前状态页。历史细节在 git 历史、commit、CSV+sidecar；
> 这里不重复数据表。

## 定位

核心交付物 = 可复用的机械臂控制系统框架；R4 / sim6 是宿主。
两层：Python 上层 ↔ IPC v1 ↔ C++ 实时层。

## 已冻结

- IPC v1：`contracts/ipc/v1`，`schema_hash 0xc1300260`
- profile / calibration / sidecar：schema v2

## 已完成（一行一项）

| 日期 | 提交 | 内容 | 验收 |
|---|---|---|---|
| 12-09 | b05ade0 | profile / DriveBus / IK 后端 / 标定数据化 | `test_generality` |
| 12-09 | 3aa7fcc | 系统契约 + IPC v1 + ADR | `test_ipc_contract` |
| 12-09 | 047ac52 | Phase 0：RobotLink + rt_ref + e2e | `test_e2e_bench --sim` |
| 12-09 | ae293a3 | C++ 实时层骨架 | 冻结向量 + sim e2e |
| 12-09 | aed51d9 | 真机单次 HIL | J1 `+2.08°` |
| 12-09 | e1c8d11 | 10 循环重复性基线 | A 组数据 |
| 12-09 | 38ac9d5/75d570e | 停稳判据旋钮 + A/B/C/D 对比 | 结论：非净收益 |
| 12-09 | 6c026e7 | 共享内存 + 1 kHz 实时层 | Pi sim：+2.000°，2038 行，deadline_miss=0 |

## 当前状态

- Sim：全部门禁绿；共享内存 + 1 kHz 在香橙派 sim 上通过。
- 真机：单次与 10 循环均通过；硬件已停，无 socket。
- 已知：台架未标零，RT 关闭绝对限位；配置用正规 `config-runtime-triple`。
- 门禁：统一为 `python tools/check.py`；GitHub Actions 已通过。
- 打包：`VERSION 0.1.0`；`tools/bundle.py` 生成带 manifest 的 tar.gz；
  CI 上传 artifact。

## 下一步

**版本化发布：给 v0.1.0 打 tag，CI 产出 release artifact。**
之后如需可安装 Python 包再做；真机 shm HIL 作为发布前验证。

R4 的标定与精度属于宿主验收，不进入框架主线，也不作为路线选项。

## 记录规则

- 本页是唯一状态；不新增状态页。
- 不维护切片卡；验收结果写在本页一行 + commit。
- 数据只留一组 canonical CSV+sidecar；变体比较写进 commit，不在 `out/` 扩散。
- 每次只做一项；结束给验收命令和结果，然后停，等确认。
