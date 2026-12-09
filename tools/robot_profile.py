# -*- coding: utf-8 -*-
"""机器人档案（RobotProfile）：把“这台机器是什么”从代码里挪到数据里。

一个 profile 管住换机器时会变的东西：
  - URDF / 自由度 / 关节顺序与轴向
  - 软件限位、速度/加速度/加加速度上限
  - 执行器换算（counts/度、减速比）
  - 运动学后端（闭式 / 数值）与任务类型（位置 / 位置+工具滚转）
  - 安全阈值、控制频率、默认速度
标定另存一份 JSON（零位、方向、TCP、齿隙），按机器人序列号引用；
加载时把标定合并进关节，profile_sha256 记录“配置+标定”的精确状态。

纯标准库，香橙派上可直接 import；不依赖 numpy、不依赖 r4ctl。
"""
from __future__ import annotations

import hashlib
import json
import math
from dataclasses import dataclass, replace
from pathlib import Path

SCHEMA_VERSION = 2
KINEMATICS = ("r4-closed-form", "numeric-dls")
TASKS = ("position+roll", "position", "pose")
DEFAULT_PROFILE = Path(__file__).resolve().parent / "profiles" / "r4.json"


def repo_root(start: Path | str | None = None) -> Path:
    """向上找 .git；找不到就返回脚本目录的上级（设备上部署时没有 .git）。"""
    p = Path(start or __file__).resolve()
    for d in (p, *p.parents):
        if (d / ".git").exists():
            return d
    return p.parent


@dataclass(frozen=True)
class JointSpec:
    name: str
    axis: tuple[float, float, float]
    q_min_deg: float
    q_max_deg: float
    v_max_rad_s: float = 1.5
    a_max_rad_s2: float = 6.0
    j_max_rad_s3: float = 40.0
    zeta: float = 1.0
    sign: float = 1.0
    offset_deg: float = 0.0

    @property
    def v_max_deg_s(self) -> float:
        return math.degrees(self.v_max_rad_s)


@dataclass(frozen=True)
class ActuatorSpec:
    model: str
    gear_ratio: float
    counts_per_motor_rev: float
    counts_per_output_rev: float
    counts_per_deg: float
    v_out_max_deg_s: float
    torque_permille_base_nm: float = 10.0


@dataclass(frozen=True)
class SafetySpec:
    q_margin_deg: float = 3.0
    follow_err_deg: float = 2.0
    jump_deg: float = 5.0
    stall_s: float = 0.3
    watchdog_ms: float = 200.0


@dataclass
class RobotProfile:
    schema_version: int
    robot_id: str
    name: str
    topology: str
    urdf: str
    kinematics: str
    task: str
    actuator: ActuatorSpec
    joints: tuple[JointSpec, ...]
    safety: SafetySpec
    control_hz: float
    default_speed_deg_s: float
    calibration_id: str | None
    calibration: dict
    homed: bool
    source_path: str
    source_label: str
    profile_sha256: str = ""

    # ------------------------------------------------------------ 常用视图
    @property
    def n(self) -> int:
        return len(self.joints)

    @property
    def counts_per_deg(self) -> float:
        return self.actuator.counts_per_deg

    def q_limits_deg(self) -> tuple[list[float], list[float]]:
        return ([j.q_min_deg for j in self.joints], [j.q_max_deg for j in self.joints])

    def v_max_deg_s(self) -> list[float]:
        return [j.v_max_deg_s for j in self.joints]

    def urdf_path(self) -> Path:
        p = Path(self.urdf)
        return p if p.is_absolute() else repo_root(self.source_path) / p

    # ------------------------------------------------------------ 单位换算
    def counts(self, q_deg) -> list[float]:
        cpd = self.counts_per_deg
        return [(q_deg[i] * j.sign + j.offset_deg) * cpd for i, j in enumerate(self.joints)]

    def joints_counts(self, pos_counts) -> list[float]:
        cpd = self.counts_per_deg
        return [(pos_counts[i] / cpd - j.offset_deg) * j.sign
                for i, j in enumerate(self.joints)]

    def model_limits(self) -> dict:
        """给 r4ctl.model.Chain 用的关节约束（SI）。"""
        return dict(
            q_min_deg=[j.q_min_deg for j in self.joints],
            q_max_deg=[j.q_max_deg for j in self.joints],
            v_max_rad_s=[j.v_max_rad_s for j in self.joints],
            a_max_rad_s2=[j.a_max_rad_s2 for j in self.joints],
            j_max_rad_s3=[j.j_max_rad_s3 for j in self.joints],
        )

    # ------------------------------------------------------------ 加载 / 校验
    @classmethod
    def load(cls, path: Path | str | None = None) -> "RobotProfile":
        path = Path(path or DEFAULT_PROFILE).expanduser().resolve()
        if not path.exists():
            raise FileNotFoundError(f"机器人档案不存在：{path}")
        raw = json.loads(path.read_text(encoding="utf-8"))

        cal = {}
        cal_rel = raw.get("calibration")
        if cal_rel:
            cp = Path(cal_rel)
            if not cp.is_absolute():
                # 先按 profile 同目录找，再按 profiles/ 的上级（tools/）找
                cand = [path.parent / cp, path.parent.parent / cp]
                cp = next((p for p in cand if p.exists()), cand[0])
            if not cp.exists():
                raise FileNotFoundError(f"标定文件不存在：{cp}（profile: {path}）")
            cal = json.loads(cp.read_text(encoding="utf-8"))

        joints = []
        cal_joints = cal.get("joints") or {}
        unknown = set(cal_joints) - {jd["name"] for jd in raw["joints"]}
        if unknown:
            raise ValueError(f"标定文件引用了不存在的关节：{sorted(unknown)}")
        for jd in raw["joints"]:
            ov = cal_joints.get(jd["name"], {})
            joints.append(JointSpec(
                name=jd["name"],
                axis=tuple(float(v) for v in jd["axis"]),
                q_min_deg=float(jd["q_min_deg"]),
                q_max_deg=float(jd["q_max_deg"]),
                v_max_rad_s=float(jd.get("v_max_rad_s", 1.5)),
                a_max_rad_s2=float(jd.get("a_max_rad_s2", 6.0)),
                j_max_rad_s3=float(jd.get("j_max_rad_s3", 40.0)),
                zeta=float(jd.get("zeta", 1.0)),
                sign=float(ov.get("sign", jd.get("sign", 1.0))),
                offset_deg=float(ov.get("offset_deg", jd.get("offset_deg", 0.0))),
            ))

        a = raw["actuator"]
        cpr = float(a["counts_per_motor_rev"])
        ratio = float(a["gear_ratio"])
        cpor = float(a.get("counts_per_output_rev", cpr * ratio))
        cpd = float(a.get("counts_per_deg", cpor / 360.0))
        actuator = ActuatorSpec(
            model=str(a.get("model", "unknown")),
            gear_ratio=ratio,
            counts_per_motor_rev=cpr,
            counts_per_output_rev=cpor,
            counts_per_deg=cpd,
            v_out_max_deg_s=float(a.get("v_out_max_deg_s", 0.0)),
            torque_permille_base_nm=float(a.get("torque_permille_base_nm", 10.0)),
        )

        sec = raw.get("safety") or {}
        safety = SafetySpec(
            q_margin_deg=float(sec.get("q_margin_deg", 3.0)),
            follow_err_deg=float(sec.get("follow_err_deg", 2.0)),
            jump_deg=float(sec.get("jump_deg", 5.0)),
            stall_s=float(sec.get("stall_s", 0.3)),
            watchdog_ms=float(sec.get("watchdog_ms", 200.0)),
        )
        ctl = raw.get("control") or {}

        root = repo_root(path)
        try:
            label = path.relative_to(root).as_posix()
        except ValueError:
            label = path.name

        prof = cls(
            schema_version=int(raw.get("schema_version", SCHEMA_VERSION)),
            robot_id=str(raw["robot_id"]),
            name=str(raw.get("name", raw["robot_id"])),
            topology=str(raw.get("topology", "")),
            urdf=str(raw.get("urdf", "")),
            kinematics=str(raw.get("kinematics", "r4-closed-form")),
            task=str(raw.get("task", "position+roll")),
            actuator=actuator,
            joints=tuple(joints),
            safety=safety,
            control_hz=float(ctl.get("hz", 200.0)),
            default_speed_deg_s=float(ctl.get("default_speed_deg_s", 15.0)),
            calibration_id=(cal.get("calibration_id") or raw.get("calibration_id")),
            calibration=cal,
            homed=bool(cal.get("homed",
                              any(abs(j.offset_deg) > 1e-9 for j in joints))),
            source_path=str(path),
            source_label=label,
        )
        prof.validate()
        prof._seal()
        return prof

    def validate(self) -> None:
        if self.schema_version != SCHEMA_VERSION:
            raise ValueError(f"profile schema {self.schema_version} != {SCHEMA_VERSION}")
        if not self.robot_id:
            raise ValueError("profile 缺 robot_id")
        if self.kinematics not in KINEMATICS:
            raise ValueError(f"未知运动学后端：{self.kinematics}（可选 {KINEMATICS}）")
        if self.task not in TASKS:
            raise ValueError(f"未知任务类型：{self.task}（可选 {TASKS}）")
        if not self.joints:
            raise ValueError("profile 至少要有一个关节")
        if len({j.name for j in self.joints}) != self.n:
            raise ValueError("关节名重复")
        if self.actuator.counts_per_deg <= 0:
            raise ValueError("counts_per_deg 必须 > 0")
        for j in self.joints:
            if not (j.q_min_deg < j.q_max_deg):
                raise ValueError(f"{j.name}: q_min_deg 必须小于 q_max_deg")
            if j.v_max_rad_s <= 0:
                raise ValueError(f"{j.name}: v_max_rad_s 必须 > 0")
        if self.kinematics == "r4-closed-form" and self.n > 4:
            raise ValueError("r4-closed-form 只支持 ≤4 轴")
        if self.kinematics == "numeric-dls" and not self.urdf_path().exists():
            raise FileNotFoundError(f"numeric-dls 需要 URDF：{self.urdf_path()}")

    def _seal(self) -> None:
        self.profile_sha256 = hashlib.sha256(
            json.dumps(self._canonical(), sort_keys=True, ensure_ascii=False)
            .encode("utf-8")).hexdigest()

    def _canonical(self) -> dict:
        return dict(
            schema_version=self.schema_version,
            robot_id=self.robot_id,
            topology=self.topology,
            urdf=self.urdf,
            kinematics=self.kinematics,
            task=self.task,
            actuator=dict(
                model=self.actuator.model,
                gear_ratio=self.actuator.gear_ratio,
                counts_per_motor_rev=self.actuator.counts_per_motor_rev,
                counts_per_output_rev=self.actuator.counts_per_output_rev,
                counts_per_deg=self.actuator.counts_per_deg,
                v_out_max_deg_s=self.actuator.v_out_max_deg_s,
                torque_permille_base_nm=self.actuator.torque_permille_base_nm,
            ),
            joints=[dict(
                name=j.name, axis=list(j.axis), q_min_deg=j.q_min_deg, q_max_deg=j.q_max_deg,
                v_max_rad_s=j.v_max_rad_s, a_max_rad_s2=j.a_max_rad_s2,
                j_max_rad_s3=j.j_max_rad_s3, zeta=j.zeta, sign=j.sign,
                offset_deg=j.offset_deg) for j in self.joints],
            safety=dict(
                q_margin_deg=self.safety.q_margin_deg,
                follow_err_deg=self.safety.follow_err_deg,
                jump_deg=self.safety.jump_deg,
                stall_s=self.safety.stall_s,
                watchdog_ms=self.safety.watchdog_ms,
            ),
            control_hz=self.control_hz,
            default_speed_deg_s=self.default_speed_deg_s,
            calibration_id=self.calibration_id,
            homed=self.homed,
            tcp_mm=self.calibration.get("tcp_mm"),
            backlash_deg=self.calibration.get("backlash_deg"),
        )

    # ------------------------------------------------------------ 运行时覆盖
    def with_overrides(self, axes=None, sign=None, offset=None, hz=None,
                       homed=None) -> "RobotProfile":
        n = self.n if axes is None else int(axes)
        if n < 1 or n > self.n:
            raise ValueError(f"axes={axes} 超出 profile（{self.n} 轴）")
        joints = list(self.joints[:n])
        if sign is not None:
            if len(sign) < n:
                raise ValueError("sign 长度不足")
            joints = [replace(j, sign=float(sign[i])) for i, j in enumerate(joints)]
        if offset is not None:
            if len(offset) < n:
                raise ValueError("offset 长度不足")
            joints = [replace(j, offset_deg=float(offset[i])) for i, j in enumerate(joints)]

        cal_id = self.calibration_id
        if sign is not None or offset is not None:
            cal_id = (cal_id or "none") + "+cli"
        new_homed = self.homed if homed is None else bool(homed)
        if offset is not None and any(abs(float(v)) > 1e-9 for v in offset[:n]):
            new_homed = True

        prof = replace(self, joints=tuple(joints), control_hz=float(hz or self.control_hz),
                       calibration_id=cal_id, homed=new_homed)
        prof._seal()
        return prof
