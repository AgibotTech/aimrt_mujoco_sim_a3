"""Transfer the six T2 crank/rod branches into the T3 aggregate rigid bodies."""

import copy

import mujoco as mj
import numpy as np


def values(element, key):
    return np.fromstring(element.get(key, "0 0 0"), sep=" ")


def numbers(xs):
    return " ".join(format(x, ".15g") for x in xs)


def parallel_axis(p):
    return np.eye(3) * np.dot(p, p) - np.outer(p, p)


def split_inertia(parent, branches):
    """Subtract all imported parts about one origin in the assembled zero pose."""
    base = parent.find("inertial")
    mass = float(base.get("mass"))
    center = values(base, "pos")
    first = mass * center
    xx, yy, zz, xy, xz, yz = values(base, "fullinertia")
    inertia = np.array([[xx, xy, xz], [xy, yy, yz], [xz, yz, zz]])
    inertia += mass * parallel_axis(center)

    def subtract(body, origin):
        nonlocal mass, first, inertia
        assert set(body.attrib) <= {"name", "pos"}  # aligned link frames at zero
        origin = origin + values(body, "pos")
        part = body.find("inertial")
        weight = float(part.get("mass"))
        p = origin + values(part, "pos")
        rotation = np.empty(9)
        quat = values(part, "quat")
        mj.mju_quat2Mat(rotation, quat / np.linalg.norm(quat))
        R = rotation.reshape(3, 3)
        mass -= weight
        first -= weight * p
        tensor = R @ np.diag(values(part, "diaginertia")) @ R.T
        inertia -= tensor + weight * parallel_axis(p)
        for child in body.findall("body"):
            subtract(child, origin)

    for branch in branches:
        subtract(branch, np.zeros(3))
    center = first / mass
    inertia -= mass * parallel_axis(center)
    principal = np.linalg.eigvalsh(inertia)
    assert mass > 0 and principal[0] > 0 and principal[2] < sum(principal[:2])
    base.attrib.update(
        mass=str(mass),
        pos=numbers(center),
        fullinertia=numbers(inertia[[0, 1, 2, 0, 0, 1], [0, 1, 2, 1, 2, 2]]),
    )


def add_transmissions(model, source):
    for parent_name in ("left_knee_Link", "right_knee_Link", "torso_Link"):
        path = f".//body[@name='{parent_name}']"
        parent = model.find(path)
        branches = []
        for b in source.find(path).findall("body"):
            if "_motor_" not in b.get("name"):
                continue
            branch = copy.deepcopy(b)
            branches.append(branch)
            parent.append(branch)
            for part in branch.iter("body"):
                for geom in part.findall("geom"):
                    part.remove(geom)  # T3 exterior meshes already cover the mechanism.
            for ball in branch.iterfind(".//joint[@type='ball']"):
                ball.set("damping", "0")
            motor = branch.find("joint")
            name = motor.get("name")
            side = name.split("_")[0]
            if parent_name == "torso_Link":
                slot = "waist_roll_joint" if side == "left" else "waist_pitch_joint"
            else:
                slot = side + (
                    "_ankle_pitch_joint" if "_up_" in name else "_ankle_roll_joint"
                )
            act = model.find(f"actuator/motor[@name='{slot}']")
            # PFP-78 output-shaft peak torque, independent of the MIT wire range.
            limit = "-60 60"
            act.attrib.update(name=name, joint=name, ctrlrange=limit)
            motor.set("actuatorfrcrange", limit)
            # The T3 waist solver bounds both crank angles at 1.6 radians.
            if parent_name == "torso_Link":
                motor.set("range", "-1.6 1.6")
            for sensor in model.find("sensor"):
                if sensor.get("joint") == slot:
                    sensor.attrib.update(name=f"{sensor.tag}_{name}", joint=name)
        assert len(branches) == 2
        split_inertia(parent, branches)
    for eq in source.findall("equality/connect"):
        eq.set("solref", "0.005 1")
        model.find("equality").append(eq)


def close_keyframe(model, positions):
    d = mj.MjData(model)
    d.qpos[2] = 1.07
    for name, angle in positions.items():
        d.joint(name).qpos[0] = angle
    for e in range(model.neq):
        if model.eq_type[e] != mj.mjtEq.mjEQ_CONNECT:
            continue
        rod, output = model.eq_obj1id[e], model.eq_obj2id[e]
        crank = model.body_parentid[rod]
        hinge = model.jnt_qposadr[model.body_jntadr[crank]]
        anchor, tip = model.eq_data[e, :3], model.eq_data[e, 3:6]

        def gap():
            mj.mj_kinematics(model, d)
            return d.xpos[output] + d.xmat[output].reshape(3, 3) @ tip - d.xpos[rod]

        for _ in range(12):
            error = np.linalg.norm(gap()) - np.linalg.norm(anchor)
            if abs(error) < 1e-13:
                break
            d.qpos[hinge] += 1e-6
            shifted = np.linalg.norm(gap()) - np.linalg.norm(anchor)
            d.qpos[hinge] -= 1e-6 + error * 1e-6 / (shifted - error)
        target = d.xmat[crank].reshape(3, 3).T @ gap()
        assert abs(np.linalg.norm(target) - np.linalg.norm(anchor)) < 1e-10
        quat = np.r_[
            np.linalg.norm(anchor) * np.linalg.norm(target) + anchor @ target,
            np.cross(anchor, target),
        ]
        adr = model.jnt_qposadr[model.body_jntadr[rod]]
        d.qpos[adr : adr + 4] = quat / np.linalg.norm(quat)
    return numbers(d.qpos)
