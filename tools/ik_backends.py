# -*- coding: utf-8 -*-
"""运动学后端：同一套 Arm 代码，按 profile 选择闭式解或数值解。

  R4Kinematics          这台 4-DOF 的闭式解（纯 math，香橙派可用）
  UrdfNumericKinematics 任意串联臂的 URDF + 阻尼最小二乘（需要 numpy，离线/仿真用）

两者返回同一个字典：ok / q(rad) / reason（+ 后端自己的诊断字段）。
"""
from __future__ import annotations

import math
import sys
from pathlib import Path
from typing import Protocol

from robot_profile import RobotProfile, repo_root


class Kinematics(Protocol):
    n: int
    task: str

    def fk(self, q_rad): ...
    def ik(self, p_m, roll=0.0, q_ref=None, use_limits=True) -> dict: ...


class R4Kinematics:
    """r4ctl / tcp_ik 的闭式解，限位由 profile 传入。"""

    def __init__(self, profile: RobotProfile, n: int):
        sys.path.insert(0, str(Path(__file__).resolve().parent))
        import tcp_ik as T  # noqa: E402

        self._T = T
        self.n = n
        self.task = "position+roll"
        qmin, qmax = profile.q_limits_deg()
        self.q_min_deg = qmin[:n]
        self.q_max_deg = qmax[:n]
        self.margin_deg = profile.safety.q_margin_deg

    def fk(self, q_rad):
        q = list(q_rad) + [0.0] * max(0, 4 - len(q_rad))
        return self._T.fk(q)

    def ik(self, p_m, roll=0.0, q_ref=None, use_limits=True):
        ref = list(q_ref or [0.0] * self.n)
        ref += [0.0] * max(0, 4 - len(ref))
        res = self._T.ik(tuple(p_m), roll=roll, q_ref=ref,
                         use_limits=use_limits, margin_deg=self.margin_deg,
                         q_min_deg=self.q_min_deg, q_max_deg=self.q_max_deg)
        out = dict(res)
        out["q"] = list(res["q"])[:self.n] if res.get("q") is not None else None
        return out


class UrdfNumericKinematics:
    """通用串联臂：URDF 建模 + 数值逆解。仅在线下/仿真环境使用。"""

    def __init__(self, profile: RobotProfile, n: int):
        import numpy as np  # noqa: F401  （明确报错信息）

        root = repo_root()
        sys.path.insert(0, str(root / "src" / "robot"))
        from r4ctl.model import Chain  # noqa: E402
        from r4ctl import ik_numeric  # noqa: E402

        self._np = np
        self._num = ik_numeric
        self.chain = Chain(profile.urdf_path(), limits=profile.model_limits())
        if self.chain.n < n:
            raise ValueError(f"URDF 只有 {self.chain.n} 个运动关节，profile 要 {n}")
        self.n = n
        self.task = profile.task

    def fk(self, q_rad):
        return self.chain.tool_point(q_rad)

    def ik(self, p_m, roll=0.0, q_ref=None, use_limits=True):
        R_target = None
        if self.task == "pose" and abs(roll) > 1e-12:
            q0 = q_ref if q_ref is not None else [0.0] * self.n
            _, R0 = self.chain.tool_frame(q0)
            c, s = math.cos(roll), math.sin(roll)
            Rz = self._np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
            R_target = R0 @ Rz
        res = self._num.ik(self.chain, p_m, R_target=R_target, q_ref=q_ref,
                           use_limits=use_limits)
        out = dict(res)
        out["q"] = list(res["q"])[:self.n]
        return out


def build_kinematics(profile: RobotProfile, n: int | None = None) -> Kinematics:
    n = profile.n if n is None else int(n)
    if profile.kinematics == "r4-closed-form":
        return R4Kinematics(profile, n)
    if profile.kinematics == "numeric-dls":
        return UrdfNumericKinematics(profile, n)
    raise ValueError(f"未知运动学后端：{profile.kinematics}")
