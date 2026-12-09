# -*- coding: utf-8 -*-
"""通用数值逆解：阻尼最小二乘（带种子偏置），支持位置或完整位姿任务。

为什么需要它：闭式解只对这台 4-DOF（4 维任务）成立；换一台 6/7 轴臂时，
任务与关节不再一一对应，只能迭代。接口与闭式解保持一致：

    ok/q/reason/iterations/err

只依赖 r4ctl.model.Chain（FK + 雅可比），不绑定具体机型。
"""
from __future__ import annotations

import numpy as np


def _vee(S):
    """反对称矩阵 → 旋转向量（0.5·vee 即 sin(θ)·axis）。"""
    return 0.5 * np.array([S[2, 1] - S[1, 2],
                           S[0, 2] - S[2, 0],
                           S[1, 0] - S[0, 1]], float)


def ik(chain, p_target, R_target=None, q_ref=None, max_iter=200, tol=1e-5,
       damping=1e-3, seed_weight=1e-5, step_max=0.2, use_limits=True):
    """数值逆解。

    chain     r4ctl.model.Chain（关节限位已由 profile 写入）
    p_target  工具点目标（m）
    R_target  工具姿态目标（3×3）；None = 只做位置
    q_ref     种子/连续解参考；None = 关节区间中点
    """
    p_target = np.asarray(p_target, float).reshape(3)
    n = chain.n
    lo, hi = chain.q_min.copy(), chain.q_max.copy()

    if q_ref is None:
        q_ref = 0.5 * (lo + hi)
    q_seed = np.asarray(q_ref, float).reshape(-1)[:n]
    q = np.clip(q_seed.copy(), lo, hi)

    best_q, best_err = q.copy(), float("inf")
    for it in range(1, max_iter + 1):
        p, R = chain.tool_frame(q)
        e_p = p_target - p
        if R_target is None:
            e = e_p
            J = chain.jacobian(q)[:3]
        else:
            R_err = np.asarray(R_target, float) @ R.T
            e = np.concatenate([e_p, _vee(R_err - R_err.T)])
            J = chain.jacobian(q)

        err = float(np.linalg.norm(e))
        if err < best_err:
            best_err, best_q = err, q.copy()
        if err < tol:
            return dict(ok=True, q=q, reason="", iterations=it, err=err)

        H = J.T @ J + (damping ** 2) * np.eye(n) + seed_weight * np.eye(n)
        g = J.T @ e + seed_weight * (q_seed - q)
        try:
            dq = np.linalg.solve(H, g)
        except np.linalg.LinAlgError:
            dq = np.linalg.lstsq(H, g, rcond=None)[0]
        step = float(np.linalg.norm(dq))
        if step > step_max:
            dq *= step_max / step
        q_new = q + dq
        if use_limits:
            q_new = np.clip(q_new, lo, hi)
        if float(np.linalg.norm(q_new - q)) < 1e-12:
            break
        q = q_new

    p, R = chain.tool_frame(q)
    err = float(np.linalg.norm(p_target - p))
    if err >= best_err:
        q, err = best_q, best_err
    ok = err < max(tol * 10.0, 1e-4)
    return dict(ok=ok, q=q,
                reason="" if ok else "未收敛：位置残差 %.2f mm" % (err * 1000.0),
                iterations=max_iter, err=err)
