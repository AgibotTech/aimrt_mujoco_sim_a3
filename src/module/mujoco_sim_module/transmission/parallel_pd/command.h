#pragma once

#include "pair_math.h"

namespace aimrt_mujoco_sim::mujoco_sim_module::parallel_pd {
struct Range {
  double min = 0, max = 0;
  bool Valid() const { return std::isfinite(min) && std::isfinite(max) && max > min; }
  unsigned Encode(double x, unsigned bits) const {
    return static_cast<unsigned>(std::llround((std::clamp(x, min, max) - min) / (max - min) * ((1u << bits) - 1)));
  }
  double Decode(unsigned x, unsigned bits) const { return min + x * (max - min) / ((1u << bits) - 1); }
};
struct Calibration {
  Range position, velocity, torque, kp, kd;
  double direction = 1, offset = 0, gear = 1, unit = 1;
  bool Valid() const {
    return position.Valid() && velocity.Valid() && torque.Valid() && kp.Valid() && kd.Valid() &&
           torque.min < 0 && torque.max > 0 && velocity.min < 0 && velocity.max > 0 &&
           kp.min == 0 && kd.min == 0 && (direction == 1 || direction == -1) &&
           std::isfinite(offset) && std::isfinite(gear) && gear > 0 && std::isfinite(unit) && unit > 0;
  }
};
struct MotorState {
  double position = 0, velocity = 0;
};
struct MotorCommand {
  double position = 0, velocity = 0, kp = 0, kd = 0, torque = 0;
};
// Quantize the actual drive fields before computing the residual. Commands and
// states here are calibrated joint-side radians, rad/s and Nm.
inline void Quantize(MotorCommand& cmd, const Calibration& c) {
  const auto p = c.position.Encode(c.direction * cmd.position * c.gear / c.unit - c.offset, 16);
  const auto v = c.velocity.Encode(c.direction * cmd.velocity * c.gear / c.unit, 12);
  const auto kp = c.kp.Encode(cmd.kp * c.unit / (c.gear * c.gear), 12);
  const auto kd = c.kd.Encode(cmd.kd * c.unit / (c.gear * c.gear), 12);
  const auto t = c.torque.Encode(c.direction * cmd.torque / c.gear, 12);
  cmd = {c.direction * (c.position.Decode(p, 16) + c.offset) * c.unit / c.gear,
         c.direction * c.velocity.Decode(v, 12) * c.unit / c.gear,
         c.kp.Decode(kp, 12) * c.gear * c.gear / c.unit,
         c.kd.Decode(kd, 12) * c.gear * c.gear / c.unit,
         c.direction * c.torque.Decode(t, 12) * c.gear};
}
inline double PdTorque(const MotorCommand& c, const MotorState& s) {
  return c.kp * (c.position - s.position) + c.kd * (c.velocity - s.velocity);
}
struct PairTarget {
  Vec position{}, kp{}, kd{};
};
struct PairCommand {
  std::array<MotorCommand, 2> motors{};
  Vec desired_torque{};
  bool valid = false;
};
inline PairCommand Convert(const Mat& a, const Vec& q, const std::array<MotorState, 2>& state,
                           const PairTarget& target, bool enable_tau_add) {
  PairCommand out;
  const Vec error{target.position[0] - q[0], target.position[1] - q[1]};
  Vec delta;
  if (!Solve(a, error, delta)) return out;
  const auto kp = CongruenceDiagonal(a, target.kp);
  const auto kd = CongruenceDiagonal(a, target.kd);
  for (int i = 0; i < 2; ++i) out.motors[i] = {state[i].position + delta[i], 0, kp[i], kd[i], 0};
  if (enable_tau_add) {
    const auto velocity = Mul(a, {state[0].velocity, state[1].velocity});
    out.desired_torque = TransposeMul(a, {target.kp[0] * error[0] - target.kd[0] * velocity[0],
                                          target.kp[1] * error[1] - target.kd[1] * velocity[1]});
  }
  out.valid = Finite(kp) && Finite(kd) && Finite(out.desired_torque) &&
              std::isfinite(out.motors[0].position) && std::isfinite(out.motors[1].position);
  return out;
}
// Compute the residual from the decoded MIT fields that the drive will use.
inline MotorCommand Compensate(MotorCommand cmd, const MotorState& state, const Calibration& calibration,
                               double desired_torque) {
  Quantize(cmd, calibration);
  const double residual = desired_torque - PdTorque(cmd, state);
  const auto& range = calibration.torque;
  cmd.torque = calibration.direction * range.Decode(range.Encode(calibration.direction * residual / calibration.gear, 12), 12) * calibration.gear;
  return cmd;
}
}  // namespace aimrt_mujoco_sim::mujoco_sim_module::parallel_pd
