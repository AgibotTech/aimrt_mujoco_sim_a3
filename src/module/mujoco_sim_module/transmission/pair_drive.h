#pragma once

#include <algorithm>
#include "parallel_pd/command.h"
#include "parallel_pd/kinematics.h"

namespace aimrt_mujoco_sim::mujoco_sim_module {

// T3.0 MIT commands carry 16-bit position and 12-bit velocity, torque and gains.
inline double MitCommandValue(double value, float low, float high, int bits) {
  const float levels = (1 << bits) - 1;
  const float bounded = std::clamp(static_cast<float>(value), low, high);
  const int raw = static_cast<int>((bounded - low) * levels / (high - low));
  return raw * (high - low) / levels + low;
}

template <class Profile>
void EncodeMotorCommand(const Profile& motor, double& pos, double& vel, double& tau, double& kp, double& kd) {
  const auto& b = motor.mit;
  const auto sign = motor.direction;
  pos = sign * (MitCommandValue(sign * pos - motor.offset, b[0], b[1], 16) + motor.offset);
  vel = sign * MitCommandValue(sign * vel, b[2], b[3], 12);
  tau = sign * MitCommandValue(sign * tau, b[4], b[5], 12);
  kp = MitCommandValue(kp, b[6], b[7], 12);
  kd = MitCommandValue(kd, b[8], b[9], 12);
}

template <class Profile>
parallel_pd::Calibration PairCalibration(const Profile& motor) {
  const auto& b = motor.mit;
  return {{b[0], b[1]}, {b[2], b[3]}, {b[4], b[5]}, {b[6], b[7]}, {b[8], b[9]}, motor.direction, motor.offset};
}

inline std::array<parallel_pd::MotorCommand, 2> PairDrive(
    parallel_pd::Kinematics& solver, const std::array<parallel_pd::MotorState, 2>& state,
    const std::array<parallel_pd::Calibration, 2>& calibration, const parallel_pd::PairTarget& target,
    bool valid_target) {
  const auto k = solver.Evaluate({state[0].position, state[1].position});
  parallel_pd::PairCommand command;
  if (k.valid && valid_target) command = parallel_pd::Convert(k.jacobian, k.q, state, target, true);
  for (size_t i = 0; i < 2; ++i) {
    auto& motor = command.motors[i];
    if (command.valid) {
      motor.position = std::clamp(motor.position, -solver.MotorLimit(), solver.MotorLimit());
      motor = parallel_pd::Compensate(motor, state[i], calibration[i], command.desired_torque[i]);
    } else {
      motor = {0, 0, 0, 2, 0};  // Damping-only fallback.
      parallel_pd::Quantize(motor, calibration[i]);
    }
  }
  return command.motors;
}
}  // namespace aimrt_mujoco_sim::mujoco_sim_module
