# -*- coding: utf-8 -*-
"""4 轴闭式逆解的纯 Python 版（只用 math，不依赖 numpy）。

香橙派上没有 numpy，而末端的交互（“往前 10 mm”）必须在主站那一侧就地解算，
所以这里把 `src/robot/r4ctl/ik.py` 的公式与选支规则原样搬一份。

两处必须一致，`tests/test_tcp_ik.py` 用同一组随机位形对两者做交叉校验：
  - 面内模型  u = L1·sin q2 + L3·cos(q2+q3)，z = Z_J2 + L1·cos q2 − L3·sin(q2+q3)
  - 选支规则  4 支候选（肘前/肘后 × 腰 0°/180°）→ 先过软件限位（含 3° 裕度）→ 取离 q_ref 最近的
实测该面内模型与 URDF 链的偏差 1.6e-16 m（J3/J4 上那对 ±36 mm 的 Y 偏置互相抵消）。

单位：米、弧度。对外接口的 mm/度换算由调用方做。
"""
from __future__ import annotations

import math

L1 = 0.260                      # J2 → J3（面内）
L3 = 0.304                      # J3 → 工具点（面内，含法兰 64 mm）
Z_J2 = 0.270                    # J2 轴点高度
R_MIN = abs(L3 - L1)
R_MAX = L1 + L3

# 软件限位，与 config.JOINTS 一致（度）
Q_MIN_DEG = (-170.0, -90.0, -135.0, -180.0)
Q_MAX_DEG = (170.0, 100.0, 100.0, 180.0)
MARGIN_DEG = 3.0


def wrap_near(q, q_ref):
    """把每个角折到离 q_ref 最近的等价角（±2π），避开跨 ±180° 跳变。"""
    if q_ref is None:
        return list(q)
    return [v + 2 * math.pi * round((r - v) / (2 * math.pi)) for v, r in zip(q, q_ref)]


def fk(q):
    """关节角（弧度）→ 工具点（底座坐标，米）。"""
    q1, q2, q3 = q[0], q[1], q[2]
    u = L1 * math.sin(q2) + L3 * math.cos(q2 + q3)
    z = Z_J2 + L1 * math.cos(q2) - L3 * math.sin(q2 + q3)
    return (u * math.cos(q1), u * math.sin(q1), z)


def _planar(du, dz, elbow):
    """面内 2R。返回 (q2, q3, r, sin q3)；不可达返回 None。"""
    r2 = du * du + dz * dz
    r = math.sqrt(r2)
    s = (L1 * L1 + L3 * L3 - r2) / (2.0 * L1 * L3)
    if s > 1.0 or s < -1.0:
        return None
    s = max(-1.0, min(1.0, s))
    q3 = math.asin(s) if elbow > 0 else math.pi - math.asin(s)
    c3 = math.cos(q3)
    phi = math.atan2(dz, du)
    a1 = phi - math.atan2(-L3 * c3, L1 - L3 * s)
    q2 = math.pi / 2.0 - a1
    return q2, q3, r, s


def ik(p, roll=0.0, q_ref=None, elbow="auto", use_limits=True, margin_deg=MARGIN_DEG,
       q_min_deg=None, q_max_deg=None):
    """底座坐标 p=(x,y,z) 米 + 工具自转 roll(弧度) → 关节角。

    返回 dict：ok / q / reason / branch / flip / r / sin_q3 / candidates。
    ok=False 时 q 是"最接近限位"的一支，仅供诊断，不要拿去发。
    """
    x, y, z = p
    q1_0 = math.atan2(y, x)
    u0 = math.hypot(x, y)
    dz = z - Z_J2
    qmin = list(Q_MIN_DEG if q_min_deg is None else q_min_deg)
    qmax = list(Q_MAX_DEG if q_max_deg is None else q_max_deg)
    qmin += list(Q_MIN_DEG[len(qmin):])          # 不足 4 轴时用默认值补齐
    qmax += list(Q_MAX_DEG[len(qmax):])
    lo = [math.radians(v + margin_deg) for v in qmin]
    hi = [math.radians(v - margin_deg) for v in qmax]

    cands = []
    yaws = [(q1_0, u0)]
    if use_limits:
        yaws.append((q1_0 + math.pi, -u0))
    for q1, u in yaws:
        branches = (1, -1) if elbow == "auto" else (elbow,)
        for e in branches:
            pl = _planar(u, dz, e)
            if pl is None:
                continue
            q2, q3, r, s = pl
            q = wrap_near([q1, q2, q3, roll], q_ref)
            cands.append(dict(q=q, e=e, flip=(u < 0), r=r, s=s))

    if not cands:
        r = math.hypot(u0, dz)
        return dict(ok=False, q=None, candidates=0,
                    reason=f"不可达：到 J2 轴 {r*1000:.1f} mm，可达 {R_MIN*1000:.0f}..{R_MAX*1000:.0f} mm")

    def in_lim(q):
        return all(lo[i] <= q[i] <= hi[i] for i in range(4))

    def dist(c):
        return 0.0 if q_ref is None else sum(abs(a - b) for a, b in zip(c["q"], q_ref))

    valid = [c for c in cands if in_lim(c["q"])]
    if valid:
        valid.sort(key=lambda c: (dist(c), 0 if c["e"] > 0 else 1))
        c = valid[0]
        return dict(ok=True, q=c["q"], reason="", branch=c["e"], flip=c["flip"],
                    r=c["r"], sin_q3=c["s"], candidates=len(cands))

    def excess(c):
        return sum(max(0.0, lo[i] - c["q"][i]) + max(0.0, c["q"][i] - hi[i]) for i in range(4))

    c = min(cands, key=excess)
    bad = [(i + 1, round(math.degrees(c["q"][i]), 1)) for i in range(4)
           if not (lo[i] <= c["q"][i] <= hi[i])]
    return dict(ok=False, q=c["q"], reason=f"关节超限 {bad}", bad=bad,
                branch=c["e"], flip=c["flip"], r=c["r"], sin_q3=c["s"],
                candidates=len(cands))


def singular_margin(q):
    """0 = 条件良好，1 = 奇异（q3 = ±90°）。"""
    return max(0.0, 1.0 - abs(math.cos(q[2])))


def workspace_reason(p, radius_mm=(R_MIN * 1000, R_MAX * 1000), az_deg=170.0):
    """底座系下的可达性说明；合法返回 ""。"""
    x, y, z = p
    r = math.hypot(x, y)
    if not (radius_mm[0] <= r <= radius_mm[1]):
        return f"水平距离 {r:.0f} mm 不在 {radius_mm[0]:.0f}..{radius_mm[1]:.0f} mm"
    az = math.degrees(math.atan2(y, x))
    if abs(az) > az_deg:
        return f"方位 {az:.0f}° 超出 ±{az_deg:.0f}°"
    return ""
