# -*- coding: utf-8 -*-
"""把香橙派上的测试 CSV（连同同名 sidecar）拉回仓库 data/bench/。

    python tools/fetch_bench.py /tmp/quad45.csv data/bench/quad45_20261109.csv

sidecar（<remote>.meta.json）存在就一起拉，并把里面的 csv 字段改写成入库文件名。
"""
from __future__ import annotations

import json
import os
import sys
from pathlib import Path

import paramiko

HOST, USER, PWD = "192.168.124.81", "orangepi", "orangepi"


def fetch_sidecar(sftp, remote, local):
    meta_local = Path(str(local) + ".meta.json")
    tmp = str(meta_local) + ".tmp"
    try:
        sftp.get(remote + ".meta.json", tmp)
    except IOError:
        if os.path.exists(tmp):
            os.remove(tmp)
        print(f"警告：远端没有 {remote}.meta.json，本次只拉回 CSV")
        return
    meta = json.loads(Path(tmp).read_text(encoding="utf-8"))
    meta["csv"] = local.name
    with open(tmp, "w", encoding="utf-8") as f:
        json.dump(meta, f, ensure_ascii=False, indent=2)
    os.replace(tmp, meta_local)
    print(f"{remote}.meta.json -> {meta_local}")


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
        fetch_sidecar(sftp, remote, local)
        sftp.close()
    finally:
        c.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
