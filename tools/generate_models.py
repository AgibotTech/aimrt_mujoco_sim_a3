"""Regenerate the two distributable T3.0 models from local URDF, linkage and collision assets."""

import argparse
import math
import mujoco as mj
from closed_chain import add_transmissions, close_keyframe
from pathlib import Path
import hashlib
import json
import xml.etree.ElementTree as ET

BIN = Path(__file__).resolve().parents[1] / "src/models/bin"
add = ET.SubElement


def write_xml(root, path):
    ET.indent(root)
    path.write_bytes(ET.tostring(root, encoding="utf-8") + b"\n")


def read_mesh(path):
    data = path.read_bytes()
    if path.name == "left_ankle_roll_Link.STL":
        # Strip CAD metadata while preserving the facet count and every facet record.
        facets = int.from_bytes(data[80:84], "little")
        if len(data) != 84 + 50 * facets:
            raise ValueError(f"Invalid binary STL: {path.name}")
        return bytes(80) + data[80:]
    return data


def pose(origin):
    if origin is None:
        return {}
    return {"pos": origin.get("xyz", "0 0 0"), "euler": origin.get("rpy", "0 0 0")}


PFP59_AXES = ("shoulder_yaw", "elbow", "wrist_roll")


# Reducer output-shaft bench fits: armature, damping, frictionloss (SI).
MOTOR_FITS = (
    ((0.00065, 0.0046, 0.067), ("wrist_pitch", "wrist_yaw")),
    ((0.0043, 0.032, 0.36), PFP59_AXES),
    (
        (0.0085, 0.031, 0.48),
        (
            "shoulder_pitch",
            "shoulder_roll",
            "ankle_motor_up",
            "ankle_motor_down",
            "waist_motor",
        ),
    ),
    ((0.060, 0.035, 1.3), ("hip_pitch", "hip_roll", "hip_yaw")),
    ((0.11, 0.077, 1.4), ("knee",)),
)


def apply_motor_fits(model):
    joints = {joint.get("name"): joint for joint in model.findall(".//body/joint")}
    for values, axes in MOTOR_FITS:
        names = [f"{side}_{axis}_joint" for side in ("left", "right") for axis in axes]
        if "wrist_pitch" in axes:
            pitch = (
                "ultra_head_pitch_joint"
                if model.get("model") == "a3_ultra"
                else "head_pitch_joint"
            )
            names.extend(("head_yaw_joint", pitch))
        if "hip_yaw" in axes:
            names.append("waist_yaw_joint")
        for name in names:
            joints[name].attrib.update(
                zip(("armature", "damping", "frictionloss"), map(str, values))
            )


def generate(robot, models, collision_assets, linkage):
    out = BIN / "cfg/model" / robot
    out.mkdir(exist_ok=True, parents=True)
    source_dir = models / f"{robot}_t3d0"
    urdf = ET.parse(source_dir / "urdf/model.urdf").getroot()
    for side in ("left", "right"):
        if robot == "a3_ultra":
            # The default T3.0 URDF packages each wrist camera and mount together.
            urdf.remove(urdf.find(f"joint[@name='{side}_hand_camera_joint']"))
            urdf.remove(urdf.find(f"link[@name='{side}_hand_camera_Link']"))
        origin = urdf.find(f"joint[@name='{side}_ankle_pitch_joint']/origin")
        x, _, z = origin.get("xyz").split()
        origin.set("xyz", f"{x} 0 {z}")
    (out / "urdf").mkdir(exist_ok=True)
    write_xml(urdf, out / "urdf/model.urdf")
    for file in {
        Path(x.get("filename")).name for x in urdf.findall(".//collision/geometry/mesh")
    }:
        dest = out / "meshes" / file
        dest.parent.mkdir(exist_ok=True)
        dest.write_bytes(read_mesh(source_dir / "meshes" / file))
    model = ET.Element("mujoco", model=robot)
    add(model, "compiler", angle="radian", eulerseq="XYZ", inertiafromgeom="false")
    add(model, "option", timestep="0.001", integrator="implicitfast")
    assets = add(model, "asset")
    world = add(model, "worldbody")
    motors = add(model, "actuator")
    sensors = add(model, "sensor")
    equality = add(model, "equality")
    bodies = {}
    registered = set()

    def geom(body, item, visual):
        shape = item.find("geometry")[0]
        attrs = pose(item.find("origin"))
        attrs["type"] = shape.tag
        if shape.tag == "mesh":
            file = Path(shape.get("filename")).name
            directory = "meshes" if visual else "../collision_meshes"
            name = ("visual_" if visual else "collision_") + Path(file).stem
            attrs["mesh"] = name
            if name not in registered:
                mesh_root = source_dir if visual else collision_assets
                data = read_mesh(mesh_root / "meshes" / file)
                if not visual and hashlib.sha256(data).hexdigest() != Path(file).stem:
                    raise ValueError(file)
                dest = out / directory / file
                dest.parent.mkdir(exist_ok=True)
                dest.write_bytes(data)
                add(
                    assets,
                    "mesh",
                    name=name,
                    file=f"{directory}/{file}",
                    scale=shape.get("scale", "1 1 1"),
                )
                registered.add(name)
        elif shape.tag == "sphere":
            attrs["size"] = shape.get("radius")
        elif shape.tag == "box":
            attrs["size"] = " ".join(
                str(float(x) / 2) for x in shape.get("size").split()
            )
        elif shape.tag in ("capsule", "cylinder"):
            attrs["size"] = f"{shape.get('radius')} {float(shape.get('length')) / 2}"
        else:
            raise ValueError(shape.tag)
        if visual:
            color = item.find("material/color")
            attrs.update(
                contype="0",
                conaffinity="0",
                group="2",
                rgba=color.get("rgba") if color is not None else "0.5 0.5 0.5 1",
            )
        else:
            attrs.update(
                group="3",
                name=f"contact_{body.get('name')}_{len(body.findall('geom'))}",
            )
        add(body, "geom", **attrs)

    finger_servos = []

    def link(name, parent, joint=None):
        data = urdf.find(f"link[@name='{name}']")
        body = add(
            parent,
            "body",
            name=name,
            **(
                pose(joint.find("origin")) if joint is not None else {"pos": "0 0 1.08"}
            ),
        )
        bodies[name] = body
        if joint is None:
            add(body, "freejoint", name="root")
        elif joint.get("type") != "fixed":
            j = joint.get("name")
            limit = joint.find("limit")
            hinge = add(
                body,
                "joint",
                name=j,
                axis=joint.find("axis").get("xyz"),
                range=f"{limit.get('lower')} {limit.get('upper')}",
            )
            if j in ("head_pitch_joint", "ultra_head_pitch_joint"):
                # Head return spring: 0.068 Nm per degree, zero preload at neutral.
                hinge.set("stiffness", str(0.068 / math.radians(1)))
                hinge.set("springref", "0")
            finger = j.startswith(("L_", "R_"))
            if finger:
                effort = float(limit.get("effort"))
                hinge.set("damping", "0.01")
                hinge.set("actuatorfrcrange", f"{-effort} {effort}")
            follower = joint.find("mimic")
            if follower is not None:
                add(
                    equality,
                    "joint",
                    joint1=j,
                    joint2=follower.get("joint"),
                    # The source hand uses a 5 ms time constant for finger coupling.
                    solref="0.005 1",
                    polycoef=f"{follower.get('offset', '0')} {follower.get('multiplier', '1')} 0 0 0",
                )
            elif finger:
                finger_servos.append((j, hinge.get("range")))
            else:
                # Use the PFP-59 peak output torque for its six arm actuators.
                axis = j.partition("_")[2].removesuffix("_joint")
                effort = 36.0 if axis in PFP59_AXES else float(limit.get("effort"))
                add(motors, "motor", name=j, joint=j, ctrlrange=f"{-effort} {effort}")
                for tag in ("jointpos", "jointvel", "jointactuatorfrc"):
                    add(sensors, tag, name=f"{tag}_{j}", joint=j)
        inertia = data.find("inertial")
        if inertia is not None and float(inertia.find("mass").get("value")) > 0:
            assert inertia.find("origin").get("rpy") == "0 0 0"
            tensor = inertia.find("inertia")
            add(
                body,
                "inertial",
                pos=inertia.find("origin").get("xyz"),
                mass=inertia.find("mass").get("value"),
                fullinertia=" ".join(
                    tensor.get(k) for k in ("ixx", "iyy", "izz", "ixy", "ixz", "iyz")
                ),
            )
        for visual in data.findall("visual"):
            geom(body, visual, True)
        for child in urdf.findall(f"joint/parent[@link='{name}']/.."):
            link(child.find("child").get("link"), body, child)

    link("pelvis_link", world)
    overlay = ET.parse(collision_assets / "collisions.urdf").getroot()
    for part in overlay.findall("link"):
        name = part.get("name")
        if name not in bodies:
            name = {
                "head_pitch_Link": "ultra_head_pitch_Link",
                "left_hand_Link": "left_wrist_yaw_Link",
                "right_hand_Link": "right_wrist_yaw_Link",
            }[name]
        for collision in part.findall("collision"):
            geom(bodies[name], collision, False)
    contact = add(model, "contact")
    review = json.loads((collision_assets / "collision_review.json").read_text())
    pairs = [(pair["body1"], pair["body2"]) for pair in review["pairs"]]
    # The torso hull overlaps the adjacent hip housings during deep flexion.
    for side in ("left", "right"):
        for axis in ("roll", "yaw"):
            pairs.append(("torso_Link", f"{side}_hip_{axis}_Link"))
    seen = set()
    for first, second in pairs:
        key = frozenset((first, second))
        if key not in seen:
            add(contact, "exclude", body1=first, body2=second)
            seen.add(key)
    for region in ("pelvis", "torso"):
        site = "imu_in_" + region
        add(bodies[site + "_Link"], "site", name=site, size=".005", group="4")
        add(
            sensors,
            "framequat",
            name=region + "_imu_quat",
            objtype="site",
            objname=site,
        )
        add(sensors, "gyro", name=region + "_imu_gyro", site=site)
        add(sensors, "accelerometer", name=region + "_imu_accel", site=site)
    for tag in ("framepos", "framequat", "framelinvel", "frameangvel"):
        add(sensors, tag, name="pelvis_" + tag, objtype="xbody", objname="pelvis_link")
    for side in ("left", "right"):
        site = side + "_sole"
        add(
            bodies[side + "_ankle_roll_Link"],
            "site",
            name=site,
            type="box",
            size=".16 .08 .05",
            pos="0 0 -.045",
            group="4",
        )
        add(sensors, "touch", name=site + "_load", site=site)
    add_transmissions(model, ET.parse(linkage).getroot())
    # Append the hand actuators after every body motor to preserve the SDK indices.
    for name, limits in finger_servos:
        add(motors, "position", name=name, joint=name, ctrlrange=limits)
    apply_motor_fits(model)
    write_xml(model, out / "robot.xml")
    stand_angles = json.loads(
        Path(__file__).with_name("pd_stand_angles.json").read_text()
    )
    stand = close_keyframe(
        mj.MjModel.from_xml_path(str(out / "robot.xml")), stand_angles
    )
    for scene in ("flat", "thin_obstacle"):
        root = ET.Element("mujoco", model=f"{robot}_{scene}")
        add(root, "include", file="robot.xml")
        add(root, "include", file="../studio/environment.xml")
        add(
            add(root, "asset"),
            "texture",
            name="track_surface",
            type="2d",
            file="../studio/track.png",
        )
        if scene == "thin_obstacle":
            add(add(root, "option"), "flag", speculative="enable")
        world = add(root, "worldbody")
        add(
            world,
            "geom",
            name="floor",
            type="plane",
            size="0 0 .1",
            material="track",
            castshadow="false",  # The plane receives shadows; casting its own causes shadow acne.
        )
        if scene == "thin_obstacle":
            add(
                world,
                "geom",
                name="obstacle",
                type="box",
                pos=".35 0 .025",
                size=".005 .25 .025",
                rgba=".90 .43 .10 1",
            )
        add(
            add(root, "keyframe"),
            "key",
            name="stand",
            qpos=stand,
        )
        write_xml(root, out / (scene + ".xml"))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "models", type=Path, help="directory containing a3_t3d0/ and a3_ultra_t3d0/"
    )
    parser.add_argument(
        "collision_assets",
        type=Path,
        help="directory containing collisions.urdf, collision_review.json and meshes/",
    )
    parser.add_argument("linkage", type=Path, help="reference closed-chain MJCF file")
    args = parser.parse_args()
    for robot in ("a3", "a3_ultra"):
        generate(robot, args.models, args.collision_assets, args.linkage)
