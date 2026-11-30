"""Exercise the public SONIC deployment through its native state and command interfaces."""

import argparse
import hashlib
import json
import os
from pathlib import Path
import pty
import subprocess
import tempfile
import time
import urllib.request

import rclpy
import yaml
from geometry_msgs.msg import PoseStamped
from mujoco_sim_msgs.msg import SimReset
from sensor_msgs.msg import Imu


def hand_rpc(method, request):
    port = int(os.environ.get("A3_HAND_HTTP_PORT") or 56422)
    url = f"http://127.0.0.1:{port}/rpc/aimdk.protocol.HalHandService/{method}"
    req = urllib.request.Request(
        url, json.dumps(request).encode(), {"Content-Type": "application/json"}
    )
    with urllib.request.urlopen(req, timeout=2) as response:
        return json.load(response)


def move_hands(left, right):
    def hand(value):
        fields = (
            "thumb_roration_pos_0",
            "thumb_wiggles_pos_1",
            "thumb_bent_pos_2",
            "index_wiggles_pos_0",
            "index_bent_pos_1",
            "middle_bent_pos",
            "ring_wiggles_pos_0",
            "ring_bent_pos_1",
            "pinky_wiggles_pos_0",
            "pinky_bent_pos_1",
        )
        return {"agi_o10_hand": {"finger": {"pos": dict.fromkeys(fields, value)}}}

    result = hand_rpc(
        "SetHandCommand", {"data": {"left": hand(left), "right": hand(right)}}
    )
    assert int(result["header"]["code"]) == 0, result


def index_encoders():
    state = hand_rpc("GetHandState", {})["data"]
    return [
        state[side]["agi_o10_hand"]["finger"]["pos"]["index_bent_pos_1"]
        for side in ("left", "right")
    ]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("package", type=Path)
    parser.add_argument("mode", choices=["pd", "walk"])
    parser.add_argument("--o10", action="store_true")
    args = parser.parse_args()
    pkg = args.package.resolve()
    cfg = yaml.safe_load((pkg / "config/a3_runtime_config.yaml").read_text())
    actor = pkg / cfg["onnx"]["model_path"]
    # Published in sonic_for_a3/a3_hf_manifest_089.json (089 / 136k G1 input).
    expected = "9006131bab66eb63f4d3502ad38ddae32e794b5b76d743061a2fea5cfe62530a"
    if hashlib.sha256(actor.read_bytes()).hexdigest() != expected:
        raise ValueError(f"Expected the public 089 / 136k ONNX export at {actor}")

    rclpy.init()
    node = rclpy.create_node("sonic_sim_observer")
    pose, imu = [], []
    node.create_subscription(
        PoseStamped,
        "/sim/a3/pelvis_pose",
        lambda m: pose.append((m.pose.position.x, m.pose.position.z)),
        20,
    )
    node.create_subscription(
        Imu,
        "/ros2/body_drive/pelvis_imu/data",
        lambda m: imu.append(m.header.stamp.sec * 10**9 + m.header.stamp.nanosec),
        20,
    )
    reset = node.create_publisher(SimReset, "/sim/a3/reset", 5)

    def wait_for(condition, timeout):
        end = time.monotonic() + timeout
        while not condition():
            if time.monotonic() > end:
                raise TimeoutError("Timed out waiting for simulator or SONIC")
            rclpy.spin_once(node, timeout_sec=0.02)

    wait_for(lambda: pose and imu and reset.get_subscription_count(), 10)
    master, slave = pty.openpty()
    with tempfile.TemporaryDirectory() as tmp:
        log = Path(tmp) / "sonic.log"
        with log.open("wb") as output:
            proc = subprocess.Popen(
                ["./run_a3.sh", "--frame-log-interval", "25"],
                cwd=pkg,
                stdin=slave,
                stdout=output,
                stderr=subprocess.STDOUT,
                env=dict(os.environ, A3_TRANSPORT="iceoryx", A3_SOURCE_ROBOT_ENV="0"),
            )
        os.close(slave)

        def logged(marker):
            if proc.poll() is not None:
                raise RuntimeError(f"SONIC exited with {proc.returncode}")
            return marker in log.read_text(errors="replace")

        try:
            wait_for(lambda: logged("[mode] guards"), 25)
            os.write(master, b"s")
            wait_for(lambda: logged("mode=pd_stand"), 8)
            start = len(pose)
            wait_for(lambda: len(pose) >= start + 400, 8)
            if args.mode == "walk":
                os.write(master, b"m")
                wait_for(lambda: logged("pd_stand -> motion"), 5)
                os.write(master, b"r")
                if args.o10:
                    move_hands(800, 3300)
                origin = pose[-1][0]
                wait_for(lambda: pose[-1][0] > origin + 0.4, 12)
                if args.o10:
                    left, right = index_encoders()
                    assert right - left > 1000, (left, right)
                    move_hands(3300, 800)
                os.write(master, b"x")
                # Give the policy time to settle on the standing reference.
                stop = len(pose)
                wait_for(lambda: len(pose) >= stop + 150, 4)
                assert abs(pose[-1][0] - pose[-31][0]) < 0.05, pose[-1]
            if args.o10:
                if args.mode == "walk":
                    left, right = index_encoders()
                    assert left - right > 1000, (left, right)
                root = Path(__file__).resolve().parents[1]
                client = root / "build/o10_interface_check"
                if client.exists():
                    with subprocess.Popen(
                        [client, root / "tests/o10_client.yaml"],
                        cwd=root / "build/install/bin",
                    ) as check:
                        try:
                            wait_for(lambda: check.poll() is not None, 15)
                            assert check.returncode == 0, check.returncode
                        finally:
                            if check.poll() is None:
                                check.kill()
            x, z = pose[-1]
            assert min(h for _, h in pose[start:]) > 0.8, (x, z)
            if args.mode == "pd":
                assert abs(x) < 0.25, x
            hz = (len(imu) - 1) * 1e9 / (imu[-1] - imu[0])
            assert 450 < hz < 550, hz
            os.write(master, b"q")
            assert proc.wait(timeout=10) == 0
            assert "safe_halts=0" in log.read_text(errors="replace")
        except Exception:
            print(log.read_text(errors="replace")[-6000:], flush=True)
            raise
        finally:
            os.close(master)
            if proc.poll() is None:
                proc.kill()
                proc.wait()
    msg = SimReset()
    msg.mode = SimReset.MODE_KEYFRAME
    msg.clear_ctrl = msg.zero_all_velocities = True
    reset.publish(msg)
    pose.clear()
    wait_for(
        lambda: len(pose) > 20
        and abs(pose[-1][0]) < 0.001
        and abs(pose[-1][1] - 1.07) < 0.001,
        4,
    )
    if args.o10:
        left, right = index_encoders()
        assert min(left, right) > 4000, (left, right)
    print(
        f"SONIC 089 {args.mode}: x={x:.3f} m, pelvis={z:.3f} m, IMU={hz:.1f} Hz, reset OK"
    )
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
