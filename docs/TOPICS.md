# A3 / A3 Ultra T3.0 Topics and Joint Reference

Read serial joint feedback from `/body_drive/*_joint_state` and send targets to the corresponding `*_joint_command` topic. For the motor side of the parallel ankle and waist mechanisms, subscribe to `/hal_debug/`. Both robots use the same topic paths, including the `/sim/a3/` prefix on Ultra.

Closed-loop tests use the AimRT backend in the open-source `sonic_for_a3` controller. It reads `robot_io::RobotState` and sends commands through `SendCommand(const RobotCommand&)`. The order documented below is the on-wire order within each group. SONIC assembles the 31-axis state and selects the 29 axes used by its policy. [SONIC state and command definitions](https://github.com/AgibotTech/sonic_for_a3/blob/0311d712e3d6febbafd58dcb8b09417e4b2a3bb1/gear_sonic_deploy/src/g1/g1_deploy_onnx_ref/include/robot_io/robot_io_backend.hpp)

## Hardware HAL compatibility

Joint commands, joint states and IMUs under `/body_drive/`, and leg and waist motor diagnostics under `/hal_debug/`, follow the corresponding T3.0 robot's `hal_ethercat` topic names, message types, joint names, array order, coordinate conventions and transport. The simulator samples MuJoCo actuators and sensors and publishes joint and IMU feedback every 2 ms. ROS 2 mirrors follow each model's HAL configuration.

An asterisk (\*) after a topic marks a simulation extension. Unmarked topics also exist on the corresponding hardware HAL. **Ultra only** identifies mirrors enabled by default on Ultra. Copy only the path inside the code span.

## Simulator outputs

Rates are configured in simulation time while physics advances. Each path below is a full topic name. Message types use ROS 2 naming, and each table identifies the transport.

### iceoryx on both models

| Topic | Message type | Hz | Payload |
|---|---|---:|---|
| `/body_drive/waist_joint_state` | `joint_msgs/msg/JointState` | 500 | Three waist axes in serial coordinates |
| `/body_drive/neck_joint_state` | `joint_msgs/msg/JointState` | 500 | Two head axes |
| `/body_drive/arm_joint_state` | `joint_msgs/msg/JointState` | 500 | Both arms, 14 axes |
| `/body_drive/leg_joint_state` | `joint_msgs/msg/JointState` | 500 | Both legs, 12 axes, with ankles in serial coordinates |
| `/body_drive/pelvis_imu/data` | `sensor_msgs/msg/Imu` | 500 | Pelvis IMU |
| `/body_drive/torso_imu/data` | `sensor_msgs/msg/Imu` | 500 | Torso IMU |
| `/hal_debug/leg_joint_state` | `joint_msgs/msg/JointState` | 500 | Leg motor shaft feedback |
| `/hal_debug/leg_joint_command` | `joint_msgs/msg/JointCommand` | 500 | MIT targets applied to the leg motors |
| `/hal_debug/waist_joint_state` | `joint_msgs/msg/JointState` | 500 | Waist motor shaft feedback |
| `/hal_debug/waist_joint_command` | `joint_msgs/msg/JointCommand` | 500 | MIT targets applied to the waist motors |

### O10 hands on A3 Ultra

Send both hands in one `aimdk.protocol.HandCommandChannel` on `/body_drive/hand_joint_command` over iceoryx. Each side uses `agi_o10_hand.finger.pos` with encoder counts from 0 to 4096. The ten channels cover thumb rotation, swing and bend, index swing and bend, middle bend, ring swing and bend, and pinky swing and bend. Position calibration is specific to each side. Missing scalar fields take their Protobuf default of zero. The decoder rejects the entire command if a hand is missing, uses a different hand type, or has a position or torque value outside the ELink signed 16-bit wire range. The servo enforces the mechanical travel limits.

Read `aimdk.protocol.HandStateChannel` on `/body_drive/hand_joint_state` at 100 Hz. Position feedback uses the measured joint angle. Torque feedback uses the simulated actuator force mapped to 0–255. The position servo accepts the command's `toq` fields for protocol compatibility and uses fixed URDF force limits. Tactile feedback contains zeros, with 16 samples for the thumb, 18 for each other finger, 78 for the palm and 102 for the back of each hand.

`aimdk.protocol.HalHandService` exposes `SetHandCommand` and `GetHandState` over AimRT ROS 2 RPC and HTTP. An accepted target takes effect at a physics step boundary. The state RPC returns the most recent bilateral sample. To inspect it locally:

```bash
curl -sS -H 'content-type: application/json' -d '{}' \
  http://127.0.0.1:56422/rpc/aimdk.protocol.HalHandService/GetHandState
```

To select a different HTTP port, launch with `A3_HAND_HTTP_PORT=18082 ./build/install/bin/start_t3d0_ultra.sh` and use that port in HTTP clients.

The simulator includes the O10 message and service definitions. [Hand messages](../src/protocols/aimdk/protocol/hal/hand/hand_channel.proto) · [Hand service](../src/protocols/aimdk/protocol/hal/hand/hal_hand_service.proto)

### ROS 2 hardware HAL mirrors

Both T3.0 models mirror the pelvis and torso IMUs by default. Ultra also mirrors waist and arm feedback. Both robots publish waist and arm feedback over iceoryx.

| Topic | Message type | Hz | Payload |
|---|---|---:|---|
| `/ros2/body_drive/pelvis_imu/data` | `sensor_msgs/msg/Imu` | 500 | Pelvis IMU mirror |
| `/ros2/body_drive/torso_imu/data` | `sensor_msgs/msg/Imu` | 500 | Torso IMU mirror |
| `/ros2/body_drive/waist_joint_state` | `joint_msgs/msg/JointState` | 500 | **Ultra only**, serial waist feedback |
| `/ros2/body_drive/arm_joint_state` | `joint_msgs/msg/JointState` | 500 | **Ultra only**, feedback from both arms |

### ROS 2 simulation observations

| Topic | Message type | Hz | Payload |
|---|---|---:|---|
| `/sim/a3/pelvis_pose` \* | `geometry_msgs/msg/PoseStamped` | 100 | Pelvis position (m) and orientation quaternion in `odom` |
| `/sim/a3/pelvis_twist` \* | `geometry_msgs/msg/TwistStamped` | 100 | Pelvis linear (m/s) and angular (rad/s) velocity in `odom` |
| `/tf` \* | `tf2_msgs/msg/TFMessage` | 100 | Simulator-generated `odom → pelvis_link` transform |
| `/sim/a3/sole_load` \* | `aimrt_msgs/msg/TouchSensorStateArray` | 100 | `names=[left,right]`. Each foot's `states[i].pressure[0]` contains the sole sensor's normal load (N), cast to int16 for publication |

IMU `orientation` is a quaternion. Units for `angular_velocity` and `linear_acceleration` are rad/s and m/s². To inspect one pelvis pose, run `ros2 topic echo /sim/a3/pelvis_pose --once`. Use AimRT or the SDK to subscribe to iceoryx topics.

## Simulator inputs

Both models accept the same five inputs. The controller publishes the first four and the simulator applies the most recent targets for each group on its 1 ms physics cycle.

| Topic | Transport | Message type | Payload |
|---|---|---|---|
| `/body_drive/waist_joint_command` | iceoryx | `joint_msgs/msg/JointCommand` | Three serial waist targets |
| `/body_drive/neck_joint_command` | iceoryx | `joint_msgs/msg/JointCommand` | Two head targets |
| `/body_drive/arm_joint_command` | iceoryx | `joint_msgs/msg/JointCommand` | Both arms, 14 targets |
| `/body_drive/leg_joint_command` | iceoryx | `joint_msgs/msg/JointCommand` | Both legs, 12 targets, with serial ankle targets |
| `/sim/a3/reset` \* | ROS 2 | `mujoco_sim_msgs/msg/SimReset` | On-demand reset |

**Joint commands.** In each `joints[i]`, set `position` (rad), `velocity` (rad/s), feedforward `effort` (N·m), `stiffness` (Kp in N·m/rad) and `damping` (Kd in N·m·s/rad). Send the complete group in the order below. The receiver discards a message with too few entries or a nonfinite value in these fields. Send targets to `/body_drive/` and subscribe to `/hal_debug/*_joint_command` to inspect the resulting motor targets.

For ankle and waist pitch/roll, send a position target with nonnegative Kp and Kd, zero target velocity and zero feedforward effort. Each simulation step uses the current motor feedback to recompute the Jacobian, convert the PD gains and compensate the residual torque after MIT command quantization. An incompatible finite target or failed kinematic solve puts the affected pair into damping mode (Kp 0, Kd 2).

**Reset.** Absolute mode (`mode=0`) starts from the current state. Keyframe mode (`mode=1`) first loads `keyframe_id`. Both modes then apply the enabled options in order.

1. `zero_all_velocities` clears all velocities.
2. `set_base` applies `pelvis_pose`. `set_base_twist` applies `pelvis_twist`.
3. `set_joints` applies the supplied `position` and `velocity` by `joint_state.name` and rebuilds the closed chains. A partial joint list is valid for reset.
4. `clear_ctrl` clears control inputs and cached targets. An active controller can send new commands.

To restore the standing keyframe with both forearms pointing naturally downward, source the repository's message package and run this in the simulator's ROS domain.

```bash
ros2 topic pub --once /sim/a3/reset mujoco_sim_msgs/msg/SimReset \
  '{mode: 1, keyframe_id: 0, zero_all_velocities: true, clear_ctrl: true}'
```

## Joint names, array indices and motion

Each group has a separate zero-based `joints[]` array. State and command messages use the same order. With the default `hal_order: true`, the receiver reads commands by array position. Reordering entries sends targets to the wrong axes even if the names are correct. Left and right refer to the robot's own sides. The local joint axis in each model defines the positive direction.

| Group | Index | Joint name | Motion |
|---|---:|---|---|
| waist | 0 | `waist_yaw_joint` | Turn the torso left or right |
| waist | 1 | `waist_roll_joint` | Lean the torso sideways |
| waist | 2 | `waist_pitch_joint` | Bend the torso forward or backward |
| neck | 0 | `head_yaw_joint` | Turn the head left or right |
| neck | 1 | A3 `head_pitch_joint`, Ultra `ultra_head_pitch_joint` | Look down or up |

Arms and legs each list the entire left side first, followed by the right side.

| Group | Index (left / right) | Left joint | Right joint | Motion |
|---|---|---|---|---|
| arm | 0 / 7 | `left_shoulder_pitch_joint` | `right_shoulder_pitch_joint` | Raise the arm forward or swing it back |
| arm | 1 / 8 | `left_shoulder_roll_joint` | `right_shoulder_roll_joint` | Shoulder abduction and adduction |
| arm | 2 / 9 | `left_shoulder_yaw_joint` | `right_shoulder_yaw_joint` | Rotate the upper arm inward or outward |
| arm | 3 / 10 | `left_elbow_joint` | `right_elbow_joint` | Flex or extend the elbow |
| arm | 4 / 11 | `left_wrist_roll_joint` | `right_wrist_roll_joint` | Rotate the forearm about its long axis |
| arm | 5 / 12 | `left_wrist_pitch_joint` | `right_wrist_pitch_joint` | Flex or extend the wrist |
| arm | 6 / 13 | `left_wrist_yaw_joint` | `right_wrist_yaw_joint` | Move the wrist from side to side |
| leg | 0 / 6 | `left_hip_pitch_joint` | `right_hip_pitch_joint` | Raise the thigh forward or swing it back |
| leg | 1 / 7 | `left_hip_roll_joint` | `right_hip_roll_joint` | Hip abduction and adduction |
| leg | 2 / 8 | `left_hip_yaw_joint` | `right_hip_yaw_joint` | Rotate the thigh inward or outward |
| leg | 3 / 9 | `left_knee_joint` | `right_knee_joint` | Flex or extend the knee |
| leg | 4 / 10 | `left_ankle_pitch_joint` | `right_ankle_pitch_joint` | Raise or lower the toes |
| leg | 5 / 11 | `left_ankle_roll_joint` | `right_ankle_roll_joint` | Turn the sole inward or outward |

## Reading feedback and motor diagnostics

**Joint feedback.** `joints[i].position` is the angle (rad), `velocity` the angular velocity (rad/s), and `effort` the actuator torque (N·m). For ankle and waist pitch and roll, `/body_drive/` reports serial joint values computed from both motors, including torque mapped into joint space. The simulator sets `header.stamp` from the system clock at sampling time. The arm and leg `joints[i].sequence` increments with each feedback frame. Neck and waist use zero.

**Motor diagnostics.** Messages under `/hal_debug/` retain the serial slot names and order. The six slots below report motor shaft feedback and the applied targets in drive coordinates. To compare commanded position with feedback, apply `direction × (position + offset)` using the slot's YAML configuration. For velocity and torque, multiply by `direction` alone. Other leg and waist slots correspond directly to the axis named in the message.

| Group / index | Name in the message | Motor shaft |
|---|---|---|
| leg / 4 | `left_ankle_pitch_joint` | Left upper ankle crank, `left_ankle_motor_up_joint` |
| leg / 5 | `left_ankle_roll_joint` | Left lower ankle crank, `left_ankle_motor_down_joint` |
| leg / 10 | `right_ankle_pitch_joint` | Right upper ankle crank, `right_ankle_motor_up_joint` |
| leg / 11 | `right_ankle_roll_joint` | Right lower ankle crank, `right_ankle_motor_down_joint` |
| waist / 1 | `waist_roll_joint` | Left waist crank, `left_waist_motor_joint` |
| waist / 2 | `waist_pitch_joint` | Right waist crank, `right_waist_motor_joint` |

For example, `joints[4].position` on `/body_drive/leg_joint_state` is the left ankle pitch angle relative to the shank. The same field on `/hal_debug/leg_joint_state` is the left upper crank angle. Bindings, directions and offsets are listed in the [A3 configuration](../src/models/bin/cfg/a3_t3d0.yaml) and [A3 Ultra configuration](../src/models/bin/cfg/a3_ultra_t3d0.yaml).
