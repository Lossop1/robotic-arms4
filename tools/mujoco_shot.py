# -*- coding: utf-8 -*-
"""离屏渲染几个位形，用来直观看 MuJoCo 里的模型长什么样、动起来是什么样。"""
from __future__ import annotations

import math
import sys
from pathlib import Path

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
MJCF = ROOT / "data" / "models" / "r4_urdf" / "urdf" / "r4_mjcf.xml"
OUT = ROOT / "out"
OUT.mkdir(exist_ok=True)
RAD = 1.0 / (16384 * 28 / 360.0)   # counts -> rad

POSES = [
    ("zero", [0.0, 0.0, 0.0, 0.0]),
    ("j2_40", [0.0, 40.0, 0.0, 0.0]),
    ("all8", [8.0, 8.0, 8.0, 0.0]),
    ("reach", [0.0, 55.0, -35.0, 0.0]),
]


def settle(model, data, q_deg, seconds=1.2):
    data.qpos[:] = [math.radians(v) for v in q_deg]
    data.qvel[:] = 0.0
    for i in range(model.nu):
        model.actuator_gainprm[i, 0] = 30000.0
        model.actuator_biasprm[i, 1] = -30000.0
        model.actuator_biasprm[i, 2] = -300.0
    data.ctrl[:] = [math.radians(v) for v in q_deg]
    mujoco.mj_forward(model, data)
    for _ in range(int(seconds / model.opt.timestep)):
        mujoco.mj_step(model, data)


def main():
    model = mujoco.MjModel.from_xml_path(str(MJCF))
    data = mujoco.MjData(model)
    renderer = mujoco.Renderer(model, height=520, width=720)
    cam = mujoco.MjvCamera()
    cam.lookat[:] = [0.15, 0.0, 0.30]
    cam.distance = 1.05
    cam.azimuth = 145.0
    cam.elevation = -18.0

    for name, q in POSES:
        settle(model, data, q)
        renderer.update_scene(data, camera=cam)
        img = renderer.render()
        p = OUT / f"mujoco_{name}.png"
        from PIL import Image
        Image.fromarray(img).save(p)
        tip = [float(v) for v in data.site_xpos[0]] if model.nsite else []
        print(f"{name:8s} q={q}  -> {p.name}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
