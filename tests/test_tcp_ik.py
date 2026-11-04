# -*- coding: utf-8 -*-
"""tcp_ik（香橙派上用的纯 Python 版）与 r4ctl.ik（numpy 版）的交叉校验。

两处公式必须一致：末端交互在主站侧解算，仿真/规划在 r4ctl 侧解算，
一旦分叉，界面说"到 (400, 0, 400)"，真机却停在别处。

判据：
  - 位置：tcp_ik.fk(tcp_ik.ik(p)) 与 p 的偏差 < 1e-9 m
  - 与 r4ctl 解出来的关节角：在远离限位处完全一致（< 1e-9 rad）
  - 与 r4ctl 的位置复现：两边都要 < 1e-9 m
"""
import math
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src" / "robot"))
sys.path.insert(0, str(ROOT / "tools"))

import tcp_ik as T  # noqa: E402
from r4ctl import ik as IK  # noqa: E402
from r4ctl.model import chain  # noqa: E402

ch = chain()
rng = np.random.default_rng(11)

n = 0
worst_pos = 0.0
worst_q = 0.0
worst_cross = 0.0
mismatch = 0

for _ in range(3000):
    q = rng.uniform(ch.q_min + 0.1, ch.q_max - 0.1)
    if IK.singular_margin(q) > 0.99:
        continue
    p = IK.fk(q)
    n += 1

    res_t = T.ik(tuple(p), roll=q[3], q_ref=tuple(q))
    if not res_t["ok"]:
        mismatch += 1
        continue

    # 1) 自己的 FK 回到 p
    p_back = np.array(T.fk(res_t["q"]))
    worst_pos = max(worst_pos, float(np.linalg.norm(p_back - p)))

    # 2) 与 r4ctl 的关节角比（同一参考下应当同解）
    res_r = IK.ik(p, roll=q[3], q_ref=q)
    if res_r.ok:
        worst_q = max(worst_q, float(np.abs(np.array(res_t["q"]) - res_r.q).max()))
        pc = np.array(T.fk(res_r.q))
        worst_cross = max(worst_cross, float(np.linalg.norm(pc - p)))

print(f"位形 {n} 个（跳过奇异），ok=False {mismatch}")
print(f"tcp_ik 自身位置复现   最大 {worst_pos:.2e} m")
print(f"与 r4ctl 关节角最大差 {worst_q:.2e} rad")
print(f"用 r4ctl 的 q 走 tcp_ik 的 FK，与 p 最大差 {worst_cross:.2e} m")

ok = worst_pos < 1e-9 and worst_q < 1e-9 and worst_cross < 1e-9 and mismatch == 0
print("结论:", "OK" if ok else "不一致")
sys.exit(0 if ok else 1)
