"""Refresh body-drive joint order and motor bounds from the two T3.0 HAL profiles."""

import argparse
from pathlib import Path

import yaml

CFG = Path(__file__).resolve().parents[1] / "src/models/bin/cfg"


class ProfileDumper(yaml.SafeDumper):
    def represent_sequence(self, tag, sequence, flow_style=None):
        if sequence and all(isinstance(x, (int, float, str)) for x in sequence):
            flow_style = True
        return super().represent_sequence(tag, sequence, flow_style)

    def represent_mapping(self, tag, mapping, flow_style=None):
        if "bind_joint" in mapping:
            flow_style = True
        return super().represent_mapping(tag, mapping, flow_style)


def update(profiles, robot):
    profile = profiles / f"hal_ethercat_{robot}_t3d0_cfg.yaml"
    hal = yaml.safe_load(profile.read_text())["EthercatModule"]
    assert hal["ethercat"]["cycle_time"] == 1_000_000
    assert hal["topic"]["publish_interval_ns"] == 2_000_000
    path = CFG / (robot + "_t3d0.yaml")
    cfg = yaml.safe_load(path.read_text())
    sim = cfg["MujocoSimModule"]
    order = {
        "leg": [*range(6), *range(8, 14)],
        "waist": [14, 6, 7],
        "arm": range(14),
        "neck": [14, 15],
    }
    motors = {
        "waist_roll_joint": "left_waist_motor_joint",
        "waist_pitch_joint": "right_waist_motor_joint",
    }
    for side in ("left", "right"):
        motors[f"{side}_ankle_pitch_joint"] = f"{side}_ankle_motor_up_joint"
        motors[f"{side}_ankle_roll_joint"] = f"{side}_ankle_motor_down_joint"
    for group, indices in order.items():
        node = "raise_a3_t2d5_" + ("leg" if group in ("waist", "leg") else "arm")
        hw = hal["controller"][node]
        topic = hal["topic"][node][group + "_joint"]
        bindings = sim["joint_groups"][group]
        assert len(indices) == len(bindings)
        for binding, i in zip(bindings, indices):
            j = hw["joint_name"][0][i]
            assert all(
                hw[k][0][i] == 1 for k in ("gear_ratio", "unit_scale_factor", "kt")
            )
            binding.update(
                name=j,
                bind_joint=motors.get(j, j),
                direction=hw["direction"][0][i],
                offset=hw["joint_offset"][0][i],
                mit=hw["mit"][i],
            )
        command = next(
            x for x in sim["subscriber_options"] if x["topic"] == topic["command_topic"]
        )
        command["options"]["hal_order"] = True
        for publisher in sim["publisher_options"]:
            if publisher["topic"].endswith(topic["state_topic"]):
                if "parallel_pairs" in command["options"]:
                    publisher["options"]["parallel_pairs"] = command["options"][
                        "parallel_pairs"
                    ]
                publisher["frequency"] = 500 // topic["publish_interval"]
                publisher["options"]["publish_sequence"] = group in ("leg", "arm")
    publishers = sim["publisher_options"]
    publishers[:] = [p for p in publishers if not p["topic"].startswith("/hal_debug/")]
    leg_topics = hal["topic"]["raise_a3_t2d5_leg"]
    for group, frame in (
        ("leg", "raise_a3_t1_leg_joint"),
        ("waist", "t2d5_debug_waist_joint"),
    ):
        debug = leg_topics["debug_" + group + "_joint"]
        if not debug["enable"]:
            continue
        common = {"executor": "work_thread_pool", "frequency": 500}
        publishers.append(
            {
                **common,
                "topic": debug["state_topic"],
                "type": "body_drive_joint_sensor",
                "frequency": 500 // debug["publish_interval"],
                "options": {
                    "joints": sim["joint_groups"][group],
                    "frame_id": frame,
                    "publish_sequence": group == "leg",
                },
            }
        )
        publishers.append(
            {
                **common,
                "topic": debug["command_topic"],
                "type": "motor_command_debug",
                "options": {
                    "command_source": leg_topics[group + "_joint"]["command_topic"],
                    "frame_id": f"a3_t2d5_debug_{group}_joint_cmd",
                },
            }
        )
    path.write_text(yaml.dump(cfg, Dumper=ProfileDumper, sort_keys=False, width=220))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "profiles", type=Path, help="directory containing both T3.0 HAL YAML profiles"
    )
    args = parser.parse_args()
    for robot in ("a3", "a3_ultra"):
        update(args.profiles, robot)
