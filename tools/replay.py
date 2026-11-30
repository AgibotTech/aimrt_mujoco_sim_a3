"""Replay an offline control recording up to an exact physics tick."""

import argparse
from pathlib import Path

import mujoco
import numpy as np

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("recording", type=Path)
parser.add_argument("--steps", type=int)
args = parser.parse_args()
with np.load(args.recording, allow_pickle=False) as log:
    robot, scene = str(log["robot"]), str(log["scene"])
    if robot not in {"a3", "a3_ultra"} or scene not in {"flat", "thin_obstacle"}:
        parser.error("unknown model or scene")
    directory = Path(__file__).resolve().parents[1] / "src/models/bin/cfg/model" / robot
    m = mujoco.MjModel.from_xml_path(str(directory / (scene + ".xml")))
    d = mujoco.MjData(m)
    if log["initial"].size != mujoco.mj_stateSize(
        m, mujoco.mjtState.mjSTATE_INTEGRATION
    ):
        parser.error(
            "recording uses a different model topology; replay with the model revision that produced it"
        )
    mujoco.mj_setState(m, d, log["initial"], mujoco.mjtState.mjSTATE_INTEGRATION)
    controls = log["controls"]
    steps = len(controls) if args.steps is None else args.steps
    if not 0 <= steps <= len(controls):
        parser.error("steps must fall within the recording")
    for control in controls[:steps]:
        d.ctrl[:] = control
        mujoco.mj_step(m, d)
    if steps == len(controls):
        np.testing.assert_allclose(d.qpos, log["final"], atol=1e-10, rtol=0)
    print(f"step={steps} time={d.time:.3f} pelvis_xyz={d.qpos[:3]}")
