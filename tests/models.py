"""Validate the distributed MJCFs against independently compiled corrected URDFs."""

import hashlib
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import mujoco as mj
from mujoco.batch import Batch
import numpy as np

MODELS = Path(__file__).resolve().parents[1] / "src/models/bin/cfg/model"


def reference(directory):
    urdf = ET.parse(directory / "urdf/model.urdf").getroot()
    settings = ET.SubElement(urdf, "mujoco")
    ET.SubElement(settings, "compiler", fusestatic="false", inertiafromgeom="false")
    for link in urdf.findall("link"):
        for geom in link.findall("collision") + link.findall("visual"):
            link.remove(geom)
    ET.SubElement(urdf, "link", name="world")
    joint = ET.SubElement(urdf, "joint", name="root", type="floating")
    ET.SubElement(joint, "parent", link="world")
    ET.SubElement(joint, "child", link="pelvis_link")
    return mj.MjModel.from_xml_string(ET.tostring(urdf, encoding="unicode"))


def verify_fingers(path):
    model = mj.MjModel.from_xml_path(str(path / "flat.xml"))
    data = mj.MjData(model)
    # Isolate actuator motion from gravitational loads and ground impacts.
    model.opt.gravity[:] = 0
    model.opt.disableflags |= mj.mjtDisableBit.mjDSBL_CONTACT
    joints = model.actuator_trnid[31:, 0]
    position = model.jnt_qposadr[joints]
    urdf = ET.parse(path / "urdf/model.urdf")
    for i, joint in enumerate(joints):
        name = model.joint(joint).name
        assert model.actuator(31 + i).name == name
        followers = urdf.findall(f".//joint/mimic[@joint='{name}']/..")
        low, high = model.jnt_range[joint]
        for target in (low, (low + high) / 2, high):
            mj.mj_resetDataKeyframe(model, data, 0)
            data.ctrl[31 + i] = target
            mj.mj_step(model, data, nstep=1000)
            np.testing.assert_allclose(data.qpos[position[i]], target, atol=0.006)
            np.testing.assert_allclose(np.delete(data.qpos[position], i), 0, atol=0.002)
            for follower in followers:
                multiplier = float(follower.find("mimic").get("multiplier"))
                np.testing.assert_allclose(
                    data.joint(follower.get("name")).qpos[0],
                    multiplier * data.qpos[position[i]],
                    atol=0.003,
                )


def verify(robot):
    path = MODELS / robot
    with (path / "meshes/left_ankle_roll_Link.STL").open("rb") as ankle_mesh:
        assert ankle_mesh.read(80) == bytes(80)
    model = mj.MjModel.from_xml_path(str(path / "robot.xml"))
    ball_dofs = model.jnt_dofadr[model.jnt_type == mj.mjtJoint.mjJNT_BALL]
    assert len(ball_dofs) == 6
    assert (model.dof_damping[ball_dofs[:, None] + np.arange(3)] == 0).all()
    expected = {
        (0.00065, 0.0046, 0.067): ("wrist_pitch", "wrist_yaw"),
        (0.0043, 0.032, 0.36): ("shoulder_yaw", "elbow", "wrist_roll"),
        (0.0085, 0.031, 0.48): (
            "shoulder_pitch",
            "shoulder_roll",
            "ankle_motor_up",
            "ankle_motor_down",
            "waist_motor",
        ),
        (0.060, 0.035, 1.3): ("hip_pitch", "hip_roll", "hip_yaw", "waist_yaw"),
        (0.11, 0.077, 1.4): ("knee",),
        (0, 0, 0): ("ankle_pitch", "ankle_roll", "waist_pitch", "waist_roll"),
    }
    for values, axes in expected.items():
        for name in axes:
            sides = (
                ("",)
                if name.startswith("waist_") and name != "waist_motor"
                else ("left_", "right_")
            )
            for side in sides:
                dof = model.joint(f"{side}{name}_joint").dofadr[0]
                np.testing.assert_allclose(
                    (
                        model.dof_armature[dof],
                        model.dof_damping[dof],
                        model.dof_frictionloss[dof],
                    ),
                    values,
                    rtol=1e-12,
                )
    for side in ("left", "right"):
        for axis in ("waist_motor", "ankle_motor_up", "ankle_motor_down"):
            name = f"{side}_{axis}_joint"
            np.testing.assert_array_equal(model.actuator(name).ctrlrange, [-60, 60])
            np.testing.assert_array_equal(
                model.jnt_actfrcrange[model.joint(name).id], [-60, 60]
            )
        for axis in ("shoulder_yaw", "elbow", "wrist_roll"):
            name = f"{side}_{axis}_joint"
            np.testing.assert_array_equal(model.actuator(name).ctrlrange, [-36, 36])
    head = "head_pitch_joint" if robot == "a3" else "ultra_head_pitch_joint"
    for name in ("head_yaw_joint", head):
        dof = model.joint(name).dofadr[0]
        np.testing.assert_allclose(
            (
                model.dof_armature[dof],
                model.dof_damping[dof],
                model.dof_frictionloss[dof],
            ),
            (0.00065, 0.0046, 0.067),
            rtol=1e-12,
        )
    excluded = set(model.exclude_signature)

    def excluded_pair(body1, body2):
        low, high = sorted((model.body(body1).id, model.body(body2).id))
        return ((low << 16) | high) in excluded

    for side in ("left", "right"):
        for axis in ("roll", "yaw"):
            assert excluded_pair("torso_Link", f"{side}_hip_{axis}_Link")
    assert not excluded_pair("left_hip_yaw_Link", "right_hip_yaw_Link")

    spring_data = mj.MjData(model)
    for degrees in (-25, -10, 0, 10, 15):
        joint = spring_data.joint(head)
        joint.qpos[0] = np.deg2rad(degrees)
        mj.mj_forward(model, spring_data)
        np.testing.assert_allclose(
            spring_data.qfrc_spring[model.joint(head).dofadr[0]],
            -0.068 * degrees,
            atol=1e-12,
        )
    ref = reference(path)
    if robot == "a3_ultra":
        verify_fingers(path)
        for side in ("left", "right"):
            camera = f"{side}_hand_camera_Link"
            for compiled in (model, ref):
                assert mj.mj_name2id(compiled, mj.mjtObj.mjOBJ_BODY, camera) == -1
    assert model.nu == (51 if robot == "a3_ultra" else 31)
    assert model.nq == ref.nq + 6 * 5  # six hinges and six ball quaternions
    assert (model.geom_group == 3).sum() == 65
    np.testing.assert_allclose(model.body_mass.sum(), ref.body_mass.sum(), atol=1e-9)
    for side in ("left", "right"):
        assert model.body(side + "_ankle_pitch_Link").pos[1] == 0
    a, b = mj.MjData(model), mj.MjData(ref)
    b.qpos[:7] = a.qpos[:7]
    mj.mj_forward(model, a)
    mj.mj_forward(ref, b)
    # At assembly zero each split parent's spatial inertia (common world
    # axes and subtree-COM origin) must add back to its URDF aggregate.
    np.testing.assert_allclose(a.subtree_com[0], b.subtree_com[0], atol=2e-9)
    for i in range(1, ref.nbody):
        body = model.body(ref.body(i).name)
        cluster = [body.id]
        for j in range(body.id + 1, model.nbody):
            if (
                model.body_parentid[j] in cluster
                and mj.mj_name2id(ref, mj.mjtObj.mjOBJ_BODY, model.body(j).name) < 0
            ):
                cluster.append(j)
        np.testing.assert_allclose(
            a.cinert[cluster].sum(axis=0), b.cinert[i], atol=3e-8
        )
    rng = np.random.default_rng(42)
    for _ in range(6):
        for j in range(1, ref.njnt):
            other = ref.joint(j)
            joint = model.joint(other.name)
            np.testing.assert_allclose(joint.axis, other.axis, atol=1e-9)
            np.testing.assert_allclose(joint.range, other.range, atol=1e-9)
            a.qpos[joint.qposadr] = b.qpos[other.qposadr] = rng.uniform(*joint.range)
        mj.mj_kinematics(model, a)
        mj.mj_kinematics(ref, b)
        for j in range(1, ref.nbody):
            i = model.body(ref.body(j).name).id
            np.testing.assert_allclose(a.xpos[i], b.xpos[j], atol=2e-8)
            np.testing.assert_allclose(a.xmat[i], b.xmat[j], atol=2e-8)
    # Validate both motor order and linkage geometry against actual HAL IK output.
    vectors = np.loadtxt(Path(__file__).with_name("hal_solver_vectors.txt")).reshape(
        3, 9, -1
    )
    for group, samples in zip(("left_ankle", "right_ankle", "waist"), vectors):
        loops = [
            e
            for e in range(model.neq)
            if group in model.equality(e).name
            and model.eq_type[e] == mj.mjtEq.mjEQ_CONNECT
        ]
        assert len(loops) == 2
        for row, (pitch, roll) in zip(
            samples, ((p, r) for p in (-0.24, 0, 0.19) for r in (-0.11, 0, 0.13))
        ):
            mj.mj_resetData(model, a)
            a.joint(group + "_pitch_joint").qpos[0] = pitch
            a.joint(group + "_roll_joint").qpos[0] = roll
            motor_jacobian = []
            for e, angle in zip(loops, row[:2]):
                rod = model.eq_obj1id[e]
                motor = model.body_jntadr[model.body_parentid[rod]]
                assert motor in model.actuator_trnid[:, 0]
                a.qpos[model.jnt_qposadr[motor]] = angle
                mj.mj_kinematics(model, a)
                out = model.eq_obj2id[e]
                tip = a.xpos[out] + a.xmat[out].reshape(3, 3) @ model.eq_data[e, 3:6]
                assert (
                    abs(
                        np.linalg.norm(tip - a.xpos[rod])
                        - np.linalg.norm(model.eq_data[e, :3])
                    )
                    < 3e-7
                )
                # Differentiate squared rod length at both attachment points.
                # This independently checks motor directions and the torque dual.
                mj.mj_comPos(model, a)
                jac_tip = np.empty((3, model.nv))
                jac_base = np.empty_like(jac_tip)
                mj.mj_jac(model, a, jac_tip, None, tip, out)
                mj.mj_jac(model, a, jac_base, None, a.xpos[rod], rod)
                gradient = (tip - a.xpos[rod]) @ (jac_tip - jac_base)
                serial = [
                    int(model.joint(group + axis).dofadr[0])
                    for axis in ("_pitch_joint", "_roll_joint")
                ]
                motor_jacobian.append(
                    -gradient[serial] / gradient[model.jnt_dofadr[motor]]
                )
            jacobian = np.asarray(motor_jacobian)
            np.testing.assert_allclose(jacobian @ [0.2, -0.4], row[4:6], atol=1e-4)
            np.testing.assert_allclose(jacobian.T @ [-4, 9], row[10:12], atol=2e-3)
    # Drop from 35 mm above the keyframe. Only the two soles should land.
    flat = mj.MjModel.from_xml_path(str(path / "flat.xml"))
    data = mj.MjData(flat)
    mj.mj_resetDataKeyframe(flat, data, 0)
    mj.mj_forward(flat, data)
    assert (
        max(abs(data.efc_pos[data.efc_type == mj.mjtConstraint.mjCNSTR_EQUALITY]))
        < 1e-10
    )
    joints = flat.actuator_trnid[:31, 0]
    qa, va = flat.jnt_qposadr[joints], flat.jnt_dofadr[joints]
    target = data.qpos[qa].copy()
    data.qpos[2] += 0.035
    contacts = set()
    for _ in range(400):
        data.ctrl[:31] = 500 * (target - data.qpos[qa]) - 15 * data.qvel[va]
        mj.mj_step(flat, data)
        contacts.update(
            tuple(sorted(flat.body(flat.geom_bodyid[g]).name for g in c.geom))
            for c in data.contact
        )
    assert contacts == {(s + "_ankle_roll_Link", "world") for s in ("left", "right")}, (
        contacts
    )
    for side in ("left", "right"):
        assert data.sensor(side + "_sole_load").data[0] > 0
    targets = json.loads((MODELS.parents[4] / "tools/pd_stand_angles.json").read_text())
    assert len(targets) == 29
    obstacle = mj.MjModel.from_xml_path(str(path / "thin_obstacle.xml"))
    for scene, scene_model in (("flat", flat), ("thin_obstacle", obstacle)):
        # Classic viewer "Load key" restores the selected key by numeric index.
        assert scene_model.key(0).name == "stand"
        loaded = mj.MjData(scene_model)
        loaded.qpos[:] = 0.12
        mj.mj_resetDataKeyframe(scene_model, loaded, 0)
        mj.mj_forward(scene_model, loaded)
        for side in ("left", "right"):
            forearm = (
                loaded.body(side + "_wrist_pitch_Link").xpos
                - loaded.body(side + "_elbow_Link").xpos
            )
            elevation = np.degrees(np.arctan2(forearm[2], np.linalg.norm(forearm[:2])))
            assert -66 < elevation < -64, (robot, scene, side, elevation)
        for name, target in {**targets, head: 0.0, "head_yaw_joint": 0.0}.items():
            assert loaded.joint(name).qpos[0] == target
        batch = Batch(scene_model, 4, nthread=2)
        batch.reset(keyframe=0)
        batch.qpos[:, 2] += np.arange(4) * 0.005
        batch.step(nstep=120, stage=mj.mjtStage.mjSTAGE_ACC)
        assert np.all(np.isfinite(batch.qpos))
        assert np.all(batch.qpos[:, 2] > 0.9)
    print(robot, "passed", model.njnt - 1, "joints,", model.body_mass.sum(), "kg")


if __name__ == "__main__":
    assert mj.__version__ == "4.0.1"
    meshes = list((MODELS / "collision_meshes").glob("*.STL"))
    assert len(meshes) == 20
    for mesh in meshes:
        assert hashlib.sha256(mesh.read_bytes()).hexdigest() == mesh.stem
    for name in ("a3", "a3_ultra"):
        verify(name)
