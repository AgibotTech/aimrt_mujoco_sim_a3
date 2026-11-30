"""Run a deterministic T3.0 flat-ground joint-control example without a display."""

import argparse
import json
from pathlib import Path

import mujoco
import numpy as np
import yaml

HERE = Path(__file__).resolve().parent
CFG = HERE.parents[1] / "src/models/bin/cfg"


class RodTransmission:
    """Map serial PD torques to motor torques by virtual work for the offline demo."""

    def __init__(self, model, names):
        loop_names = [
            "left_ankle_long_loop",
            "left_ankle_short_loop",
            "right_ankle_long_loop",
            "right_ankle_short_loop",
            "left_waist_loop",
            "right_waist_loop",
        ]
        loops = [model.equality(name).id for name in loop_names]
        self.rod = model.eq_obj1id[loops]
        self.output = model.eq_obj2id[loops]
        self.tip = model.eq_data[loops, 3:6]
        self.motor = model.body_jntadr[model.body_parentid[self.rod]]
        self.slots = []
        self.axes = []
        self.waist = []
        for loop in loops:
            name = model.equality(loop).name
            group = "waist" if "waist" in name else name.split("_ankle")[0] + "_ankle"
            serial = [group + suffix for suffix in ("_pitch_joint", "_roll_joint")]
            self.axes.append([model.joint(j).id for j in serial])
            self.slots.append([names.index(j) for j in serial])
            self.waist.append(group == "waist")
        self.act = [model.actuator(model.joint(i).name).id for i in self.motor]
        self.waist = np.asarray(self.waist)
        self.slots = np.asarray(self.slots)
        self.axes = np.asarray(self.axes)

    def apply(self, data, torque):
        base = data.xpos[self.rod]
        tip = data.xpos[self.output] + np.einsum(
            "nij,nj->ni", data.xmat[self.output].reshape(-1, 3, 3), self.tip
        )
        rod = tip - base
        crank_velocity = np.cross(
            data.xaxis[self.motor], base - data.xanchor[self.motor]
        )
        lever = np.sum(rod * crank_velocity, axis=1)
        # At the ankles the distal serial body carries the tip; at the waist it carries the crank.
        point = np.where(self.waist[:, None], base, tip)
        serial_velocity = np.cross(
            data.xaxis[self.axes], point[:, None, :] - data.xanchor[self.axes]
        )
        jac = np.einsum("ni,nji->nj", rod, serial_velocity) / lever[:, None]
        jac[self.waist] *= -1
        # Each consecutive pair of rows belongs to one two-motor mechanism.
        serial_tau = torque[self.slots[::2]]
        data.ctrl[self.act] = np.linalg.solve(
            jac.reshape(-1, 2, 2).transpose(0, 2, 1), serial_tau[..., None]
        ).ravel()


def run(robot, mode, seconds, scene="flat", speculative=False, record=None):
    m = mujoco.MjModel.from_xml_path(str(CFG / "model" / robot / (scene + ".xml")))
    if speculative:
        m.opt.enableflags |= mujoco.mjtEnableBit.mjENBL_SPECULATIVE
    d = mujoco.MjData(m)
    mujoco.mj_resetDataKeyframe(m, d, 0)
    groups = yaml.safe_load((CFG / (robot + "_t3d0.yaml")).read_text())[
        "MujocoSimModule"
    ]["joint_groups"]
    bindings = [j for g in ("leg", "waist", "arm", "neck") for j in groups[g]]
    names = [j["name"] for j in bindings]
    actuators = [m.actuator(j["bind_joint"]).id for j in bindings]
    joints = [m.joint(name).id for name in names]
    transmission = RodTransmission(m, names)
    qa, va = m.jnt_qposadr[joints], m.jnt_dofadr[joints]
    target = d.qpos[qa].copy()
    # Standalone serial-space PD gains for this model-only example.
    kp = np.full(len(names), 40.0)
    for i, name in enumerate(names):
        if "hip" in name or "knee" in name:
            kp[i] = 1200.0
        elif "ankle" in name or "waist" in name:
            kp[i] = 600.0
    kd = 0.02 * kp
    # The assembled stand keyframe initializes serial joints, motor angles and rods together.
    mujoco.mj_forward(m, d)
    min_height = d.qpos[2]
    if seconds <= 0 or not np.isfinite(seconds):
        raise ValueError("seconds must be finite and positive")
    steps = round(seconds / m.opt.timestep)
    if record:
        initial = np.empty(mujoco.mj_stateSize(m, mujoco.mjtState.mjSTATE_INTEGRATION))
        mujoco.mj_getState(m, d, initial, mujoco.mjtState.mjSTATE_INTEGRATION)
        controls = np.empty((steps, m.nu))
    for tick in range(steps):
        q, dq = d.qpos[qa], d.qvel[va]
        torque = kp * (target - q) - kd * dq
        # Isolate one arm joint for the position, velocity and effort examples.
        if mode == "position":
            torque[18] = (
                kp[18] * (target[18] + 0.1 * np.sin(d.time * 4) - q[18])
                - kd[18] * dq[18]
            )
        elif mode == "velocity":
            torque[18] = kd[18] * (0.15 * np.cos(4 * d.time) - dq[18])
        elif mode == "effort":
            torque[18] = 0.3 * np.sin(4 * d.time)
        d.ctrl[actuators] = torque
        transmission.apply(d, torque)
        if record:
            controls[tick] = d.ctrl
        mujoco.mj_step(m, d)
        min_height = min(min_height, d.qpos[2])
        if min_height < 0.65 or not np.isfinite(d.qpos).all():
            raise RuntimeError(
                f"{robot} fell at {d.time:.3f}s (height {min_height:.3f} m)"
            )
    if record:
        np.savez_compressed(
            record,
            robot=robot,
            scene=scene,
            initial=initial,
            controls=controls,
            final=d.qpos,
        )
    return dict(
        robot=robot,
        mode=mode,
        seconds=round(d.time, 3),
        x=float(d.qpos[0]),
        y=float(d.qpos[1]),
        min_pelvis_height=float(min_height),
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("robot", choices=["a3", "a3_ultra"])
    parser.add_argument("mode", choices=["pd", "position", "velocity", "effort"])
    parser.add_argument("--seconds", type=float, default=6.0)
    parser.add_argument("--scene", choices=["flat", "thin_obstacle"], default="flat")
    parser.add_argument("--record", type=Path)
    args = parser.parse_args()
    print(
        json.dumps(
            run(
                args.robot,
                args.mode,
                args.seconds,
                scene=args.scene,
                record=args.record,
            )
        )
    )
