"""Compare MuJoCo 4 speculative contact on an identical flat stand and fast swing."""

import json
from pathlib import Path
import time

import mujoco as mj
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
MODELS = ROOT / "src/models/bin/cfg/model"


def benchmark(robot, speculative):
    model = mj.MjModel.from_xml_path(str(MODELS / robot / "thin_obstacle.xml"))
    model.opt.enableflags &= ~mj.mjtEnableBit.mjENBL_SPECULATIVE.value
    if speculative:
        model.opt.enableflags |= mj.mjtEnableBit.mjENBL_SPECULATIVE
    data = mj.MjData(model)
    mj.mj_resetDataKeyframe(model, data, 0)
    # Body motors accept effort. The Ultra hand servos hold their keyframe positions.
    motors = np.flatnonzero(model.actuator_biastype == mj.mjtBias.mjBIAS_NONE)
    ids = model.actuator_trnid[motors, 0]
    qa, va = model.jnt_qposadr[ids], model.jnt_dofadr[ids]
    target = data.qpos[qa].copy()
    kp = np.where(model.actuator_ctrlrange[motors, 1] > 100, 800.0, 65.0)
    kd = np.where(kp == 800, 12.0, 1.5)
    heights = []
    start = time.perf_counter()
    for tick in range(1000):
        data.ctrl[motors] = kp * (target - data.qpos[qa]) - kd * data.qvel[va]
        mj.mj_step(model, data)
        if tick >= 500:
            heights.append(data.qpos[2])
    elapsed = time.perf_counter() - start
    assert min(heights) > 1.0
    # Put the thin obstacle in the path of the forward-swinging left foot.
    mj.mj_resetDataKeyframe(model, data, 0)
    data.qpos[2] += 0.05
    mj.mj_forward(model, data)
    sole = data.site("left_sole").xpos
    spec = mj.MjSpec.from_file(str(MODELS / robot / "thin_obstacle.xml"))
    spec.geom("obstacle").pos = sole + [0.22, 0, 0.03]
    model = spec.compile()
    model.opt.enableflags &= ~mj.mjtEnableBit.mjENBL_SPECULATIVE.value
    if speculative:
        model.opt.enableflags |= mj.mjtEnableBit.mjENBL_SPECULATIVE
    data = mj.MjData(model)
    mj.mj_resetDataKeyframe(model, data, 0)
    data.qpos[2] += 0.05
    data.joint("left_hip_pitch_joint").qvel[:] = -14.0
    obstacle = model.geom("obstacle").id
    foot = model.body("left_ankle_roll_Link").id
    foot_geoms = np.flatnonzero((model.geom_bodyid == foot) & (model.geom_group == 3))
    depth = 0.0
    hits = 0
    peak_speed = 0.0
    for _ in range(60):
        mj.mj_step(model, data)
        peak_speed = max(peak_speed, float(np.linalg.norm(data.qvel[:3])))
        for c in data.contact:
            if obstacle in c.geom:
                hits += 1
        mj.mj_kinematics(model, data)
        for geom in foot_geoms:
            distance = mj.mj_geomDistance(model, data, int(geom), obstacle, 0.1, None)
            depth = max(depth, -distance)
    assert hits > 0
    return {
        "robot": robot,
        "speculative": speculative,
        "stand_z_std_mm": np.std(heights) * 1000,
        "stand_us_per_step": elapsed * 1000,
        "swing_contact_samples": hits,
        "peak_root_speed_m_s": peak_speed,
        "worst_obstacle_overlap_mm": depth * 1000,
    }


if __name__ == "__main__":
    for robot in ("a3", "a3_ultra"):
        discrete, speculative = (benchmark(robot, flag) for flag in (False, True))
        print(json.dumps(discrete))
        print(json.dumps(speculative))
        assert speculative["worst_obstacle_overlap_mm"] < 1
        assert (
            speculative["worst_obstacle_overlap_mm"]
            < discrete["worst_obstacle_overlap_mm"]
        )
