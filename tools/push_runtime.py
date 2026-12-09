# -*- coding: utf-8 -*-
"""把真机运行时需要的文件整体推到香橙派 ~/arm-tools/。

    python tools/push_runtime.py

以前 pushrun.py 一次只推一个脚本；加了 profile / 标定 / 总线抽象后，
运行时是一组文件，整体推才不会漏：
  arm_control.py  drive_bus.py  ik_backends.py  robot_profile.py  tcp_ik.py
  bench_capture.py  bench_traj.py
  profiles/r4.json  calibrations/r4-bench-unhomed.json
"""
from __future__ import annotations

import sys
from pathlib import Path

from opssh import connect
from runtime_manifest import RUNTIME_DIRS, RUNTIME_FILES

ROOT = Path(__file__).resolve().parents[1]
REMOTE = "/home/orangepi/arm-tools"


def _ensure_dir(sftp, path):
    try:
        sftp.stat(path)
    except IOError:
        sftp.mkdir(path)


def main():
    c = connect()
    try:
        sftp = c.open_sftp()
        _ensure_dir(sftp, REMOTE)
        for sub in RUNTIME_DIRS:
            _ensure_dir(sftp, f"{REMOTE}/{sub}")
        for rel, remote_rel in RUNTIME_FILES:
            src = ROOT / rel
            if not src.exists():
                print(f"跳过（不存在）：{src}")
                continue
            dst = f"{REMOTE}/{remote_rel}"
            sftp.put(str(src), dst)
            print(f"put {rel} -> {dst}")
        sftp.close()
    finally:
        c.close()
    print("注意：推到设备的是 r4 档案；换机器时把新 profile/标定也加进 FILES。")
    return 0


if __name__ == "__main__":
    sys.exit(main())
