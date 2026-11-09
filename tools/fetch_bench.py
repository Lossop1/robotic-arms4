# -*- coding: utf-8 -*-
"""把香橙派上的测试 CSV 拉回仓库 data/bench/。

    python tools/fetch_bench.py /tmp/quad45.csv data/bench/quad45_20261109.csv
"""
from __future__ import annotations

import os
import sys
from pathlib import Path

import paramiko

HOST, USER, PWD = "192.168.124.81", "orangepi", "orangepi"


def main():
    if len(sys.argv) < 3:
        print(__doc__)
        return 2
    remote, local = sys.argv[1], Path(sys.argv[2])
    local.parent.mkdir(parents=True, exist_ok=True)
    c = paramiko.SSHClient()
    c.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    c.connect(HOST, username=USER, password=PWD, timeout=10,
              look_for_keys=False, allow_agent=False)
    try:
        sftp = c.open_sftp()
        sftp.get(remote, str(local))
        size = local.stat().st_size
        print(f"{remote} -> {local}  ({size} bytes)")
        sftp.close()
    finally:
        c.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
