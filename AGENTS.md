# Repository Guidelines

## Project Structure

The A3 / A3 Ultra simulation connects MuJoCo to a controller over iceoryx. ROS 2 provides observation and reset interfaces.

- `src/module/mujoco_sim_module/` contains the simulation loop, sensor publishers, and command subscribers. `src/pkg/mujoco_sim_pkg/` registers the module with AimRT.
- `src/protocols/` defines the joint and simulation reset messages. `examples/locomotion/` contains the offline joint-control example.
- `src/models/bin/` holds the A3 launcher and runtime configuration. The checked-in models are ready to load. To regenerate them from local assets, see `tools/generate_models.py --help`. The build stages copies for local runs.

## Build and Run

From the repository root, use a Bash shell with the dependencies listed in `README.md` installed.

```bash
source /opt/ros/humble/setup.bash
./tools/install_sim.sh
./build.sh
./build/install/bin/start_t3d0.sh
```

The build script installs a Release build with ROS 2 support into `build/install/`. Use `start_t3d0_ultra.sh` for A3 Ultra. Both launchers open the classic MuJoCo viewer by default. Pass `flat studio` for MuJoCo Studio. Pass `flat headless` to run the plant without graphics. After editing model assets, refresh the staged files with `cmake --build build --target aimrt_mujoco_sim_models_build_all`.

## Coding Style

Use C++20 and two-space indentation. Follow the module’s naming patterns, such as `ImuSensorPublisherBase` for classes, `PublishSensorData` for methods, and `publisher_` for member variables. Use snake_case for file names with `.cc` and `.h` extensions. Use four spaces for Python. Run `./format.sh` from the repository root before submitting changes. The formatter uses clang-format 15, cmake-format 0.6.13, and Ruff 0.12.10.

## Testing

Place Google Test cases beside the code they exercise, following `publisher/utils_test.cc`. CMake discovers files ending in `_test.cc`. Run `./test.sh` from the repository root to configure, build, and execute the tests. Run `.venv/bin/python tests/models.py` after changing assets and `tests/sdk_loop.sh a3_ultra walk` after changing control or transport. Use the public SONIC 089 deployment package for these checks.

## Commits and Pull Requests

Use a short imperative subject that names the affected component, as in `Bump AimRT to v1.6.0`. In a pull request, describe the behavior change, link any related issue, and list the checks you ran. For geometry changes, identify the affected link and explain how you checked its appearance or contact behavior.
