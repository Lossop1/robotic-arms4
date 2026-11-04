# -*- coding: utf-8 -*-
"""在本机用 MuJoCo 假主站驱动 bench_tcp：物理仿真里验证底座系交互。"""
import os
import subprocess
import sys
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PY = sys.executable
ENV = dict(os.environ, PYTHONIOENCODING="utf-8")
MJCF = os.path.join(ROOT, "data", "models", "r4_urdf", "urdf", "r4_mjcf.xml")

master = subprocess.Popen(
    [PY, os.path.join(ROOT, "tools", "sim_master.py"),
     "--plant", "mujoco", "--transport", "tcp", "--mjcf", MJCF,
     "--axes", "3", "--seconds", "30"],
    stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
    text=True, encoding="utf-8", errors="replace", env=ENV)

time.sleep(3.0)

client = subprocess.Popen(
    [PY, os.path.join(ROOT, "tools", "bench_tcp.py"),
     "--transport", "tcp", "--axes", "3", "--follow-err-mm", "80"],
    stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
    text=True, encoding="utf-8", errors="replace", env=ENV)

for line in ["+x 20\n", "+z -30\n", "p\n", "quit\n"]:
    time.sleep(1.8)
    try:
        client.stdin.write(line)
        client.stdin.flush()
    except (BrokenPipeError, OSError):
        break

try:
    out, _ = client.communicate(timeout=30)
except subprocess.TimeoutExpired:
    client.kill()
    out, _ = client.communicate()

print("=== bench_tcp（背后是 MuJoCo 物理）===")
print((out or "").strip())
client_rc = client.returncode

master.terminate()
try:
    mout, _ = master.communicate(timeout=10)
except subprocess.TimeoutExpired:
    master.kill()
    mout, _ = master.communicate()
print("=== 假主站 ===")
print((mout or "").strip()[-1200:])
print(f"\nclient rc={client_rc}")
