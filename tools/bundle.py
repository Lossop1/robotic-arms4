# -*- coding: utf-8 -*-
"""打包真机运行时：可复现的 tar.gz + manifest（版本/commit/schema/哈希）。

    python tools/bundle.py

输出：
  build/robotctl-runtime-<VERSION>.tar.gz
  build/robotctl-runtime-<VERSION>.manifest.json
"""
from __future__ import annotations

import gzip
import hashlib
import io
import json
import subprocess
import sys
import tarfile
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
sys.path.insert(0, str(ROOT / "contracts" / "ipc" / "v1"))

import ipc_v1  # noqa: E402
from runtime_manifest import RUNTIME_FILES  # noqa: E402


def git_rev() -> str:
    try:
        return subprocess.check_output(
            ["git", "-C", str(ROOT), "rev-parse", "--short", "HEAD"],
            stderr=subprocess.DEVNULL, timeout=2).decode().strip()
    except (OSError, subprocess.SubprocessError):
        return "unknown"


def sha256(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


def main() -> int:
    version = (ROOT / "VERSION").read_text(encoding="utf-8").strip()
    entries = []
    missing = []
    for repo_rel, arc in RUNTIME_FILES:
        src = ROOT / repo_rel
        if not src.exists():
            missing.append(repo_rel)
            continue
        data = src.read_bytes()
        entries.append((arc, data, sha256(data)))
    if missing:
        raise SystemExit("缺文件：\n  " + "\n  ".join(missing))

    manifest = dict(
        name="robotctl-runtime",
        version=version,
        git_commit=git_rev(),
        schema_hash="0x%08x" % ipc_v1.schema_hash(),
        created_at=time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
        files=[dict(path=arc, sha256=h, size=len(data))
               for arc, data, h in entries],
    )
    manifest_bytes = (json.dumps(manifest, ensure_ascii=False, indent=2) + "\n").encode()

    outdir = ROOT / "build"
    outdir.mkdir(exist_ok=True)
    tar_path = outdir / f"robotctl-runtime-{version}.tar.gz"
    manifest_path = outdir / f"robotctl-runtime-{version}.manifest.json"

    raw = io.BytesIO()
    with tarfile.open(fileobj=raw, mode="w") as tar:
        payload = [("manifest.json", manifest_bytes)] + \
                  [(arc, data) for arc, data, _ in entries]
        payload.sort(key=lambda x: x[0])
        for arc, data in payload:
            ti = tarfile.TarInfo(arc)
            ti.size = len(data)
            ti.mtime = 0
            ti.uid = ti.gid = 0
            ti.uname = ti.gname = ""
            ti.mode = 0o644
            tar.addfile(ti, io.BytesIO(data))
    with open(tar_path, "wb") as f:
        with gzip.GzipFile(fileobj=f, mode="wb", mtime=0) as gz:
            gz.write(raw.getvalue())
    manifest_path.write_text(
        json.dumps(manifest, ensure_ascii=False, indent=2) + "\n",
        encoding="utf-8")

    # 回读校验
    with tarfile.open(tar_path, "r:gz") as tar:
        got = json.loads(tar.extractfile("manifest.json").read())
        if got["version"] != version or got["schema_hash"] != manifest["schema_hash"]:
            raise SystemExit("manifest 回读不一致")
        for f in got["files"]:
            data = tar.extractfile(f["path"]).read()
            if sha256(data) != f["sha256"]:
                raise SystemExit(f"哈希不一致：{f['path']}")

    print(f"BUNDLE OK {tar_path}  ({len(entries)} files, version {version})")
    print(f"manifest {manifest_path}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
