#!/usr/bin/env python3
"""Show a log in the MuJoCo viewer, or render it to a video.

    python -m sim.replay log.csv [--slow 4]
    python -m sim.replay log.csv --video hop.mp4 --from 10 --to 14

Without a display, rendering needs MUJOCO_GL=egl or osmesa.
"""

from __future__ import annotations

import argparse
import time
from pathlib import Path

import mujoco
import numpy as np

from tools import logs, params

MODEL = Path(__file__).resolve().parent / "model" / "hopper.xml"


class Replay:
    def __init__(self, log: logs.Log, p: dict):
        self.log, self.leg, self.boom = log, p["leg"], p["boom"]
        self.model = mujoco.MjModel.from_xml_path(str(MODEL))
        self.data = mujoco.MjData(self.model)

    def pose(self, k: int) -> None:
        """Joint positions from the measured leg and the boom."""
        log, a, b = self.log, self.leg["l_thigh"], self.leg["l_shank"]
        r = float(np.clip(log["r"][k], abs(a - b) + 1e-6, a + b - 1e-6))
        knee = np.arccos((r * r - a * a - b * b) / (2 * a * b))
        hip = log["leg_angle"][k] - np.arctan2(b * np.sin(knee), a + b * np.cos(knee))
        q = {
            "boom_yaw": log["boom_yaw"][k],
            "boom_elev": log["boom_elev"][k],
            "pitch": log["pitch_true"][k],
            "hip": hip,
            "knee": knee,
            "wheel": log["q2"][k],
        }
        for name, value in q.items():
            self.data.joint(name).qpos[0] = value
        mujoco.mj_forward(self.model, self.data)

    def follow(self, camera: mujoco.MjvCamera) -> None:
        torso = self.data.body("torso").xpos
        camera.lookat[:] = [torso[0], torso[1], 0.18]
        camera.distance, camera.elevation = 0.9, -6
        camera.azimuth = np.degrees(self.data.joint("boom_yaw").qpos[0]) + 90


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("log", type=Path)
    ap.add_argument("--params", type=Path, default=params.NOMINAL)
    ap.add_argument("--from", dest="t0", type=float, default=0.0)
    ap.add_argument("--to", dest="t1", type=float, default=1e9)
    ap.add_argument("--slow", type=float, default=1.0, help="slow motion factor")
    ap.add_argument("--video", type=Path)
    args = ap.parse_args()
    log = logs.load(args.log)
    replay = Replay(log, params.load(args.params))
    t = log["t"]
    t0, t1 = max(args.t0, t[0]), min(args.t1, t[-1])
    if args.video:
        import cv2

        fps, size = 60, (960, 540)
        writer = cv2.VideoWriter(str(args.video), cv2.VideoWriter_fourcc(*"mp4v"), fps, size)
        camera = mujoco.MjvCamera()
        with mujoco.Renderer(replay.model, size[1], size[0]) as renderer:
            for ti in np.arange(t0, t1, 1 / (fps * args.slow)):
                replay.pose(int(np.searchsorted(t, ti)))
                replay.follow(camera)
                renderer.update_scene(replay.data, camera)
                writer.write(cv2.cvtColor(renderer.render(), cv2.COLOR_RGB2BGR))
        writer.release()
        print(args.video)
        return
    from mujoco import viewer as mj_viewer

    with mj_viewer.launch_passive(replay.model, replay.data) as viewer:
        begin = time.monotonic()
        while viewer.is_running() and (now := t0 + (time.monotonic() - begin) / args.slow) < t1:
            replay.pose(int(np.searchsorted(t, now)))
            replay.follow(viewer.cam)
            viewer.sync()
            time.sleep(0.01)


if __name__ == "__main__":
    main()
