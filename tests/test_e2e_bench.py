# -*- coding: utf-8 -*-
"""Phase 0 端到端验收：RobotLink → IPC v1 → 参考实时层 → emaster/sim。

    python tests/test_e2e_bench.py --backend sim
    python tests/test_e2e_bench.py --backend emaster --deployment arm3-idle

判据（Slice 0001）：
  - 状态 init → enabled → idle；
  - J1 jog +2° 实测 ±0.2°；
  - 无 fault；
  - out/e2e_bench.csv + .meta.json 落盘，sidecar 带 robot/profile/calibration id。
"""
from __future__ import annotations

import argparse
import os
import socket
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
sys.path.insert(0, str(ROOT / "contracts" / "ipc" / "v1"))

import bench_capture as BC  # noqa: E402
import robot_link as RL  # noqa: E402
from robot_profile import DEFAULT_PROFILE, RobotProfile  # noqa: E402


def free_tcp_ports(n):
    socks = [socket.socket(socket.AF_INET, socket.SOCK_STREAM) for _ in range(n)]
    for s in socks:
        s.bind(("127.0.0.1", 0))
    ports = [s.getsockname()[1] for s in socks]
    for s in socks:
        s.close()
    return ports


def free_udp_port():
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.bind(("127.0.0.1", 0))
    port = s.getsockname()[1]
    s.close()
    return port


def start_sim(cmd_port, sp_port):
    env = dict(os.environ, PYTHONIOENCODING="utf-8",
               ARM_CMD_PORT=str(cmd_port), ARM_SP_PORT=str(sp_port))
    p = subprocess.Popen(
        [sys.executable, str(ROOT / "tools" / "sim_master.py"),
         "--plant", "lag", "--transport", "tcp", "--axes", "3",
         "--cmd-port", str(cmd_port), "--sp-port", str(sp_port),
         "--seconds", "40"],
        stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
        text=True, encoding="utf-8", errors="replace", env=env)
    return p, env


def start_rt(backend, deployment, env, cmd_port, rt_exe=None,
             sim_cmd_port=None, sim_sp_port=None, profile=None):
    if rt_exe:
        cmd = [rt_exe, f"--cmd-port={cmd_port}", f"--axes={profile.n}",
               f"--counts-per-deg={profile.counts_per_deg}",
               "--q-min=" + ",".join(str(j.q_min_deg) for j in profile.joints),
               "--q-max=" + ",".join(str(j.q_max_deg) for j in profile.joints),
               "--sign=" + ",".join(str(j.sign) for j in profile.joints),
               "--offset=" + ",".join(str(j.offset_deg) for j in profile.joints),
               f"--margin={profile.safety.q_margin_deg}",
               f"--homed={1 if profile.homed else 0}",
               "--hz=200", "--telemetry-hz=50", "--timeout-ms=50",
               "--duration=30"]
        if backend == "sim":
            cmd += ["--bus=tcp", f"--sim-cmd-port={sim_cmd_port}",
                    f"--sim-sp-port={sim_sp_port}"]
        else:
            if not deployment:
                raise SystemExit("--backend emaster 需要 --deployment")
            cmd += ["--bus=unix", f"--deployment={deployment}"]
    else:
        cmd = [sys.executable, str(ROOT / "tools" / "rt_ref.py"),
               "--profile", str(ROOT / "tools" / "profiles" / "r4.json"),
               "--axes", "3", "--cmd-port", str(cmd_port), "--duration", "30"]
        if backend == "sim":
            cmd += ["--transport", "tcp"]
        else:
            if not deployment:
                raise SystemExit("--backend emaster 需要 --deployment")
            cmd += ["--transport", "unix", "--deployment", deployment]
    return subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                            text=True, encoding="utf-8", errors="replace", env=env)


def write_capture(profile, link, path, backend):
    path.parent.mkdir(parents=True, exist_ok=True)
    samples = link.samples
    if len(samples) < 2:
        raise RuntimeError("遥测样本不足")
    t0 = samples[0][0]
    rows = []
    for t, s in samples:
        if len(s.pos_counts) != profile.n:
            continue
        rows.append([round(t - t0, 4), "e2e"]
                    + list(s.target_counts) + list(s.pos_counts) + list(s.target_counts))
    if not rows:
        raise RuntimeError("没有完整遥测行")
    BC.write_csv(str(path), rows, profile.n)
    meta = dict(
        schema_version=profile.schema_version,
        date=time.strftime("%Y-%m-%d %H:%M:%S"),
        host="e2e",
        robot_id=profile.robot_id,
        profile=profile.source_label,
        profile_sha256=profile.profile_sha256,
        calibration_id=profile.calibration_id,
        deployment=backend,
        topology="e2e %s" % backend,
        axes=profile.n,
        kind="e2e",
        speed_deg_s=2.0,
        counts_per_deg=profile.counts_per_deg,
        start_pos_counts=rows[0][2 + profile.n:2 + 2 * profile.n],
        temp_zero_deg=None,
        zero_note="e2e 验收临时零点",
        params={},
        master_status={},
        software=BC.software_info(),
        csv=path.name,
        rows=len(rows))
    BC.write_json(str(path) + ".meta.json", meta)
    return len(rows), meta


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--backend", choices=["sim", "emaster"], default="sim")
    ap.add_argument("--deployment")
    ap.add_argument("--rt-exe", default=os.environ.get("RT_CPP_BIN"),
                    help="C++ 实时层可执行文件；不给则用 Python rt_ref")
    ap.add_argument("--external-rt", action="store_true",
                    help="实时层与仿真由调用方预先启动；本测试只跑 Link")
    ap.add_argument("--rt-host", default="127.0.0.1",
                    help="外部实时层的 UDP 地址")
    ap.add_argument("--cmd-port", type=int, default=0,
                    help="外部实时层的 UDP 命令端口（--external-rt 必填）")
    args = ap.parse_args()
    if args.external_rt and not args.cmd_port:
        raise SystemExit("--external-rt 需要 --cmd-port")
    if args.rt_exe:
        if not Path(args.rt_exe).exists():
            raise SystemExit(f"--rt-exe 不存在：{args.rt_exe}")
        args.rt_exe = str(Path(args.rt_exe).resolve())

    sim = rt = None
    link = None
    rc = 0
    try:
        env = dict(os.environ, PYTHONIOENCODING="utf-8")
        profile = RobotProfile.load(DEFAULT_PROFILE).with_overrides(axes=3)
        if args.external_rt:
            rt_cmd = args.cmd_port
            print(f"external-rt: {args.rt_host}:{rt_cmd}（不启动 sim/RT）")
        else:
            sim_cmd, sim_sp = free_tcp_ports(2)
            rt_cmd = free_udp_port()
            print(f"ports: sim={sim_cmd}/{sim_sp} rt-udp={rt_cmd}")
            if args.backend == "sim":
                sim, env = start_sim(sim_cmd, sim_sp)
                time.sleep(1.5)
            rt = start_rt(args.backend, args.deployment, env, rt_cmd,
                          rt_exe=args.rt_exe, sim_cmd_port=sim_cmd,
                          sim_sp_port=sim_sp, profile=profile)
            time.sleep(1.2)

        link = RL.UdpRobotLink(profile, cmd_port=rt_cmd, host=args.rt_host)
        link.connect()
        print("连接：state=%s pos=%s" % (link.state.state, link.state.pos_counts))

        link.enable()
        if link.state.state != "enabled":
            print("FAIL: 未进入 enabled")
            rc = 1
        link.hold(0.3)
        p0 = link.position_deg()
        got = link.jog(1, 2.0, seconds=0.6)
        print(f"jog J1 +2.0° -> {got:+.3f}°")
        if abs(got - 2.0) > 0.2:
            print(f"FAIL: jog 偏差 {got - 2.0:+.3f}°")
            rc = 1
        if link.state.fault_code:
            print(f"FAIL: fault=0x{link.state.fault_code:04x}")
            rc = 1

        link.disable()
        if link.state.state != "idle":
            print(f"FAIL: 回不到 idle（{link.state.state}）")
            rc = 1

        out = ROOT / "out" / "e2e_bench.csv"
        rows, meta = write_capture(profile, link, out, args.backend)
        print(f"落盘 {rows} 行 -> {out}")
        print("sidecar:", meta["robot_id"], meta["profile"], meta["calibration_id"],
              "schema", meta["schema_version"])
        if not meta.get("profile_sha256"):
            print("FAIL: sidecar 缺 profile_sha256")
            rc = 1
    except Exception as e:                # noqa: BLE001
        print("FAIL:", e)
        rc = 1
    finally:
        if link is not None:
            link.close()
        for p in (rt, sim):
            if p is not None:
                p.terminate()
                try:
                    out, _ = p.communicate(timeout=5)
                except subprocess.TimeoutExpired:
                    p.kill()
                    out, _ = p.communicate()
                if rc != 0 and out:
                    print("--- 进程输出 ---")
                    print("\n".join(out.strip().splitlines()[-12:]))
    print("结果:", "OK" if rc == 0 else "FAIL")
    return rc


if __name__ == "__main__":
    sys.exit(main())
