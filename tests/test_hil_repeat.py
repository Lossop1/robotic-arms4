# -*- coding: utf-8 -*-
"""HIL 重复性：同一轴做 N 个 +deg/-deg 循环，统计误差与净漂移。

    python tests/test_hil_repeat.py --cycles 10 --deg 2.0 \
        --rt-host 192.168.124.81 --cmd-port 47855

要求实时层已由调用方启动（sim 或 emaster）；本脚本只跑 Link。
"""
from __future__ import annotations

import argparse
import csv
import statistics
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
sys.path.insert(0, str(ROOT / "contracts" / "ipc" / "v1"))

import bench_capture as BC  # noqa: E402
import robot_link as RL  # noqa: E402
from robot_profile import DEFAULT_PROFILE, RobotProfile  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--cycles", type=int, default=10)
    ap.add_argument("--warmup", type=int, default=0,
                    help="记录前先跑几个不计入统计的 +deg/-deg 循环")
    ap.add_argument("--deg", type=float, default=2.0)
    ap.add_argument("--axis", type=int, default=1)
    ap.add_argument("--rt-host", default="127.0.0.1")
    ap.add_argument("--cmd-port", type=int, required=True)
    ap.add_argument("--profile", default=str(DEFAULT_PROFILE))
    ap.add_argument("--axes", type=int, default=3)
    ap.add_argument("--tol-deg", type=float, default=0.25)
    ap.add_argument("--settle-tol", type=float, default=0.05,
                    help="jog 停稳判据（度）")
    ap.add_argument("--settle-hold", type=float, default=0.2,
                    help="在容差内连续保持多久才停（秒）")
    ap.add_argument("--out", default=str(ROOT / "out" / "hil_repeat.csv"))
    args = ap.parse_args()

    profile = RobotProfile.load(args.profile).with_overrides(axes=args.axes)
    link = RL.UdpRobotLink(profile, cmd_port=args.cmd_port, host=args.rt_host)
    rows = []
    rc = 0
    t0 = time.monotonic()
    try:
        link.connect()
        print("连接：state=%s pos=%s" % (link.state.state, link.state.pos_counts))
        link.enable()
        for w in range(1, args.warmup + 1):
            link.jog(args.axis, +args.deg, seconds=0.6,
                     settle_tol_deg=args.settle_tol,
                     settle_hold_s=args.settle_hold)
            link.jog(args.axis, -args.deg, seconds=0.6,
                     settle_tol_deg=args.settle_tol,
                     settle_hold_s=args.settle_hold)
            print(f"warmup {w}/{args.warmup} 完成")
        for i in range(1, args.cycles + 1):
            q_start = link.position_deg()
            d_plus = link.jog(args.axis, +args.deg, seconds=0.6,
                              settle_tol_deg=args.settle_tol,
                              settle_hold_s=args.settle_hold)
            q_plus = link.position_deg()
            d_minus = link.jog(args.axis, -args.deg, seconds=0.6,
                               settle_tol_deg=args.settle_tol,
                               settle_hold_s=args.settle_hold)
            q_end = link.position_deg()
            row = dict(cycle=i, plus_deg=d_plus, minus_deg=d_minus,
                       net_drift_deg=q_end[args.axis - 1] - q_start[args.axis - 1],
                       fault_code=link.state.fault_code)
            rows.append(row)
            print(f"[{i:02d}] +{args.deg:.2f}° -> {d_plus:+.3f}°   "
                  f"-{args.deg:.2f}° -> {d_minus:+.3f}°   "
                  f"净漂移 {row['net_drift_deg']:+.3f}°   "
                  f"J{args.axis}={q_end[args.axis - 1]:.3f}°")
            if abs(d_plus - args.deg) > args.tol_deg or \
                    abs(d_minus + args.deg) > args.tol_deg:
                rc = 1
                print(f"FAIL: 第 {i} 循环超出 ±{args.tol_deg}°")
                break
    except Exception as e:                # noqa: BLE001
        print("FAIL:", e)
        rc = 1
    finally:
        try:
            link.disable()
        except Exception as e:            # noqa: BLE001
            print("disable 异常:", e)
        link.close()

    if not rows:
        print("结果: FAIL（没有有效循环）")
        return 1

    plus = [r["plus_deg"] for r in rows]
    minus = [r["minus_deg"] for r in rows]
    drift = [r["net_drift_deg"] for r in rows]
    stats = dict(
        cycles=len(rows),
        plus_mean=statistics.mean(plus), plus_std=statistics.pstdev(plus),
        plus_min=min(plus), plus_max=max(plus),
        minus_mean=statistics.mean(minus), minus_std=statistics.pstdev(minus),
        minus_min=min(minus), minus_max=max(minus),
        drift_mean=statistics.mean(drift), drift_abs_max=max(abs(v) for v in drift),
    )
    print("统计:", {k: round(v, 4) if isinstance(v, float) else v
                   for k, v in stats.items()})

    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    with open(out, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["cycle", "plus_deg", "minus_deg", "net_drift_deg", "fault_code"])
        for r in rows:
            w.writerow([r["cycle"], f"{r['plus_deg']:.4f}", f"{r['minus_deg']:.4f}",
                        f"{r['net_drift_deg']:.4f}", r["fault_code"]])
    meta = dict(
        schema_version=profile.schema_version,
        date=time.strftime("%Y-%m-%d %H:%M:%S"),
        host="hil-repeat",
        robot_id=profile.robot_id,
        profile=profile.source_label,
        profile_sha256=profile.profile_sha256,
        calibration_id=profile.calibration_id,
        deployment="external",
        topology="hil-repeat",
        axes=profile.n,
        kind="hil_repeat",
        axis=args.axis,
        deg=args.deg,
        cycles=args.cycles,
        warmup=args.warmup,
        tolerance_deg=args.tol_deg,
        settle_tol_deg=args.settle_tol,
        settle_hold_s=args.settle_hold,
        stats=stats,
        software=BC.software_info(),
        csv=out.name,
        rows=len(rows),
    )
    BC.write_json(str(out) + ".meta.json", meta)
    print(f"落盘 {len(rows)} 循环 -> {out}（耗时 {time.monotonic()-t0:.1f}s）")
    print("结果:", "OK" if rc == 0 else "FAIL")
    return rc


if __name__ == "__main__":
    sys.exit(main())
