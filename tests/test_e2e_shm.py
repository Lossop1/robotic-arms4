# -*- coding: utf-8 -*-
"""共享内存 + 1 kHz 端到端验收（POSIX only）。

    python3 tests/test_e2e_shm.py

在香橙派上：启动 sim_master + rt_cpp(--ipc=shm)，
用 ShmRobotLink 跑 enable/hold/jog/disable；Windows 自动跳过。
"""
from __future__ import annotations

import os
import socket
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
TOOLS = ROOT / "tools" if (ROOT / "tools").exists() else ROOT
CONTRACTS = ROOT / "contracts"
sys.path.insert(0, str(TOOLS))
sys.path.insert(0, str(CONTRACTS / "ipc" / "v1"))


def free_tcp_ports(n):
    socks = [socket.socket(socket.AF_INET, socket.SOCK_STREAM) for _ in range(n)]
    for s in socks:
        s.bind(("127.0.0.1", 0))
    ports = [s.getsockname()[1] for s in socks]
    for s in socks:
        s.close()
    return ports


def main():
    if not Path("/dev/shm").is_dir():
        print("跳过：无 /dev/shm（仅 Linux/POSIX）")
        return 0
    rt_exe = os.environ.get("RT_CPP_BIN") or str(TOOLS / "rt" / "build" / "rt_cpp")
    if not Path(rt_exe).exists():
        print(f"跳过：实时层未构建：{rt_exe}")
        return 0

    import bench_capture as BC  # noqa: E402
    import shm_link as SL  # noqa: E402
    from robot_profile import RobotProfile  # noqa: E402

    profile = RobotProfile.load(TOOLS / "profiles" / "r4.json").with_overrides(axes=3)
    sim_cmd, sim_sp = free_tcp_ports(2)
    sim = subprocess.Popen(
        [sys.executable, str(TOOLS / "sim_master.py"),
         "--plant", "lag", "--transport", "tcp", "--axes", "3",
         "--cmd-port", str(sim_cmd), "--sp-port", str(sim_sp), "--seconds", "30"],
        stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
        text=True, encoding="utf-8", errors="replace")
    time.sleep(1.5)

    rt_log = ROOT / "out" / "rt_e2e_shm.log"
    rt_log.parent.mkdir(parents=True, exist_ok=True)
    rt = subprocess.Popen(
        [rt_exe, "--ipc=shm", "--shm-name=e2e",
         "--bus=tcp", f"--sim-cmd-port={sim_cmd}", f"--sim-sp-port={sim_sp}",
         "--axes=3", f"--counts-per-deg={profile.counts_per_deg}",
         "--q-min=" + ",".join(str(j.q_min_deg) for j in profile.joints),
         "--q-max=" + ",".join(str(j.q_max_deg) for j in profile.joints),
         "--sign=" + ",".join(str(j.sign) for j in profile.joints),
         "--offset=" + ",".join(str(j.offset_deg) for j in profile.joints),
         "--margin=3", "--homed=0", "--hz=1000", "--telemetry-hz=1000",
         "--status-hz=50", "--timeout-ms=50", "--duration=30"],
        stdout=open(rt_log, "w", encoding="utf-8"), stderr=subprocess.STDOUT,
        text=True)
    time.sleep(1.5)

    link = None
    rc = 0
    try:
        link = SL.ShmRobotLink(profile, name="e2e")
        link.connect()
        print("连接：state=%s pos=%s" % (link.state.state, link.state.pos_counts))
        link.enable()
        link.hold(0.3)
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

        out = ROOT / "out" / "e2e_shm.csv"
        out.parent.mkdir(parents=True, exist_ok=True)
        samples = link.samples
        rows = []
        t0 = samples[0][0] if samples else time.monotonic()
        for t, s in samples:
            if len(s.pos_counts) != profile.n:
                continue
            rows.append([round(t - t0, 4), "e2e_shm"]
                        + list(s.target_counts) + list(s.pos_counts)
                        + list(s.target_counts))
        BC.write_csv(str(out), rows, profile.n)
        meta = dict(
            schema_version=profile.schema_version,
            date=time.strftime("%Y-%m-%d %H:%M:%S"),
            host="hil-shm",
            robot_id=profile.robot_id,
            profile=profile.source_label,
            profile_sha256=profile.profile_sha256,
            calibration_id=profile.calibration_id,
            deployment="shm",
            topology="shm-sim",
            axes=profile.n,
            kind="e2e_shm",
            speed_deg_s=2.0,
            counts_per_deg=profile.counts_per_deg,
            deadline_miss=link.state.deadline_miss,
            csv=out.name,
            rows=len(rows),
            software=BC.software_info())
        BC.write_json(str(out) + ".meta.json", meta)
        print(f"落盘 {len(rows)} 行 -> {out}；"
              f"deadline_miss={link.state.deadline_miss}")
    except Exception as e:                # noqa: BLE001
        print("FAIL:", e)
        rc = 1
    finally:
        if link is not None:
            try:
                link.disable()
            except Exception:
                pass
            link.close()
        rt.terminate()
        sim.terminate()
        for p in (rt, sim):
            try:
                p.wait(timeout=5)
            except subprocess.TimeoutExpired:
                p.kill()
        try:
            os.unlink("/dev/shm/robotctl-e2e")
        except FileNotFoundError:
            pass
        if rc != 0 and rt_log.exists():
            print("--- rt 日志 ---")
            print("\n".join(rt_log.read_text(encoding="utf-8", errors="replace")
                            .splitlines()[-12:]))
    print("结果:", "OK" if rc == 0 else "FAIL")
    return rc


if __name__ == "__main__":
    sys.exit(main())
