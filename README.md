# A3 / A3 Ultra Motion Control Simulation

This MuJoCo 4.0 simulation framework is designed for the A3 and A3 Ultra humanoid robots. Its primary use is validating motion control policies before running them on hardware. It combines MuJoCo 4.0.1 with AimRT so a controller can send commands and receive feedback through the same interfaces it uses on the robot.

## Features

- **Bench-calibrated actuators.** Output-shaft inertia, viscous damping and friction loss for the five motor families are fitted to bench measurements. Six motors drive the closed-chain ankle and waist mechanisms, so policies encounter the coupled motion and loads of those assemblies. [Motor parameters and transmissions](docs/ASSETS.md)
- **Hardware-compatible control loop.** The simulator follows the T3.0 `hal_ethercat` interface for topics, message types, joint names, array order and the iceoryx backend. It reproduces the 1 ms internal update cycle, 2 ms joint and IMU feedback period, and the HAL's conversion between parallel motor axes and serial joint coordinates. Controllers can use the same 31-axis command and state interfaces for simulation and hardware trials. [Topics and joint order](docs/TOPICS.md)
- **Collision geometry shared with training.** Each model uses 65 collision shapes drawn from primitives and 20 distinct meshes. Targeted exclusions suppress spurious contacts between adjacent housings while preserving contacts such as those between the legs. Reusing these shapes in policy training keeps contact geometry consistent across training and validation while limiting collision-detection cost.

| Model | Total mass | Body control axes |
|---|---:|---:|
| A3 | 56.800 kg | 31 |
| A3 Ultra | 59.670 kg | 31 |

A3 Ultra adds 20 O10 finger actuators to the 31 body axes. Each hand accepts ten position targets through the ELink-compatible hand topics and RPC service. Coupled finger joints follow their URDF mimic constraints. [O10 hand interface](docs/TOPICS.md#o10-hands-on-a3-ultra)

T3.0 and P1.0 designate hardware revisions. For each robot model, both revisions have identical standard URDF kinematics and dynamics. The upstream A3 URDFs differ only in the root element's name attribute. Both simulation models use the T3.0 HAL configuration and zero lateral offset at each ankle pitch joint origin.

## Quick Start

### Build and open the viewer

The native build uses Ubuntu 22.04, ROS 2 Humble, CMake 3.28, Rust and a C++20 compiler. Run the following from the repository root in Bash.

```bash
source /opt/ros/humble/setup.bash
sudo apt install build-essential libacl1-dev libssl-dev libgl1-mesa-dev libx11-dev libxinerama-dev libxcursor-dev libxrandr-dev
./build.sh
./build/install/bin/start_t3d0.sh
```

For A3 Ultra, run `./build/install/bin/start_t3d0_ultra.sh`. Both launchers open the classic viewer and start physics on flat ground from the standing keyframe. The keyframe sets the initial pose. Without a controller, the robot falls under gravity.

**Inspect the standing pose.** Press Space to pause, then select **Simulation → Load key**. Both forearms slope down about 65° from horizontal. Press Space again to resume.

**Move the camera.** Right-drag in the 3D view to pan, or hold Shift and right-drag to pan along the ground. Left-drag to rotate and scroll to zoom. In the classic viewer, double-click the robot with the right mouse button to recenter on that point.

### Stand and walk with a controller

Stop the free-running instance with Ctrl+C. In the first terminal, start the simulator in wait mode. Physics begins when the leg, waist, arm and neck groups have all received commands.

```bash
./build/install/bin/start_t3d0.sh flat viewer --wait-for-commands
```

In a second terminal, open the **SONIC 089 / 136k** x86 deployment package and run the commands below. The controller and simulator must share an IPC environment. To run both robot models concurrently, give each simulator–controller pair its own IPC domain because the topic names are identical. [Prepare the SONIC deployment package](https://github.com/AgibotTech/sonic_for_a3/blob/main/docs/a3_training2sim2deploy.md)

```bash
source /opt/ros/humble/setup.bash
A3_TRANSPORT=iceoryx ./run_a3.sh
```

When all six feedback streams are ready, press `s` for PD stand. Once the robot is stable, press `m` for motion mode and `r` to play the forward motion. Press `x` to stop playback and `q` to quit the controller.

### Scenes and display modes

Both launchers accept a scene, a display mode and the optional flag `--wait-for-commands`, in that order. The `thin_obstacle` scene adds one thin obstacle to `flat`.

```bash
./build/install/bin/start_t3d0.sh thin_obstacle viewer
./build/install/bin/start_t3d0_ultra.sh flat headless
./tools/install_sim.sh --studio
./build/install/bin/start_t3d0.sh flat studio
```

MuJoCo Studio requires Python 3.12 and opens at 1920 × 1080. Tab and Shift+Tab toggle the side panels. Use the same camera gestures as in the classic viewer. In Studio, press Home to return to the robot. If a text field has focus, click the 3D view first.

### Headless simulation and replay

Use Python 3.11 or uv to install the offline examples. The controller modes are `pd`, `position`, `velocity` and `effort`.

```bash
./tools/install_sim.sh --headless
.venv/bin/python examples/locomotion/run.py a3_ultra pd --record /tmp/a3u.npz
.venv/bin/python tools/replay.py /tmp/a3u.npz --steps 500
```

## Interfaces and extensions

The [topic and joint reference](docs/TOPICS.md) lists inputs, outputs, units, ordering, motor diagnostics and reset behavior. An asterisk marks simulation extensions. For model maintenance and licenses, see [model parameters and assets](docs/ASSETS.md). For repository layout, formatting and pull requests, see the [contributor guide](AGENTS.md).

To add a scene, include the model's `robot.xml` and define the environment and initial pose in the scene MJCF. To add a sensor, follow the `left_sole` site, its touch sensor and the publisher binding in the model's YAML configuration.

## Automated tests

| Check | Local command | Coverage |
|---|---|---|
| C++ unit tests | `./test.sh -DAIMRT_MUJOCO_SIM_BUILD_WITH_ROS2=ON` in a ROS 2 Humble shell | Publish rates, MIT command encoding and saturation, Studio state transport and control |
| Model regression | `.venv/bin/python tests/models.py` | URDF dynamics and kinematics, closed chains, collisions, keyframes and batch stepping for both models |
| HAL solver regression | `.venv/bin/python tests/solver_regression.py` | Compares 432 host-compiled solver outputs with HAL reference values |
| Contact benchmark | `.venv/bin/python tests/contact_benchmark.py` | Swing-foot penetration with speculative contacts on and off, standing jitter and step time |
| Deterministic replay | Follow [headless simulation and replay](#headless-simulation-and-replay) and omit `--steps` | Compares the final floating-base and joint position vector `qpos` |
| SONIC closed loop | `tests/sdk_loop.sh a3 walk` | Checks iceoryx exchange, pelvis and IMU feedback, reset, forward motion and stopping. Use `a3_ultra` for Ultra or `pd` for standing |

GitHub Actions builds and runs the C++ tests on x86_64 and ARM64. The x86_64 jobs also run PD and walking tests for both models. A separate headless workflow covers model regression, solvers, contact and replay. Static checks include cppcheck and formatting.

The SONIC closed-loop tests require iproute2, unprivileged Linux namespaces and a built deployment package. Set `SONIC_A3_PACKAGE` to its directory.

## Upstream projects and license

- [AimRT MuJoCo Simulator](https://github.com/AimRT/aimrt_mujoco_sim) provides the foundation for the AimRT simulation module. This repository's code uses the same license as the upstream project. [Mulan Permissive Software License, Version 2](LICENSE)
- [Google DeepMind MuJoCo](https://github.com/google-deepmind/mujoco) provides the physics engine for the A3 and A3 Ultra models. This project uses the [MuJoCo 4.0.1 release](https://github.com/google-deepmind/mujoco/releases/tag/4.0.1).
