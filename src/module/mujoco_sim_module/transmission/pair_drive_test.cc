#include "mujoco_sim_module/transmission/pair_drive.h"
#include <gtest/gtest.h>

namespace aimrt_mujoco_sim::mujoco_sim_module {

TEST(MitCommandValueTest, UsesT3HardwareEncodingWithinRange) {
  // Decoded values from the T3.0 HAL MIT command encoder.
  EXPECT_FLOAT_EQ(MitCommandValue(0.25, -10, 10, 16), 0.24979019165f);
  EXPECT_FLOAT_EQ(MitCommandValue(7.5, -100, 100, 12), 7.49694824219f);
}

TEST(MitCommandValueTest, SaturatesAtConfiguredMotorBounds) {
  EXPECT_DOUBLE_EQ(MitCommandValue(-11, -10, 10, 16), -10);
  EXPECT_DOUBLE_EQ(MitCommandValue(11, -10, 10, 16), 10);
  EXPECT_DOUBLE_EQ(MitCommandValue(-1, 0, 30, 12), 0);
  EXPECT_DOUBLE_EQ(MitCommandValue(32, 0, 30, 12), 30);
}

TEST(PairDriveTest, TracksJointPdWithUnequalGainsAtEachFeedbackSample) {
  const parallel_pd::Calibration motor{{-10, 10}, {-30, 30}, {-100, 100}, {0, 1500}, {0, 30}};
  auto reversed = motor;
  reversed.direction = -1;
  reversed.offset = 0.15;
  const std::array calibration{motor, reversed};
  const parallel_pd::PairTarget target{{0.05, 0.0}, {127.505074, 39.5476112}, {8.0, 2.0}};
  for (const int kind : {0, 1, 2}) {
    parallel_pd::Kinematics solver(kind);
    for (const double offset : {0.0, 0.06}) {
      const std::array<parallel_pd::MotorState, 2> state{{{offset, -offset}, {-0.5 * offset, offset}}};
      const auto motors = PairDrive(solver, state, calibration, target, true);
      const parallel_pd::Vec m{state[0].position, state[1].position};
      const auto q = solver.Evaluate(m);
      ASSERT_TRUE(q.valid);
      // Differentiate FK independently in physical motor order.
      parallel_pd::Mat a{};
      constexpr double h = 1e-4;
      for (size_t j = 0; j < 2; ++j) {
        auto plus = m, minus = m;
        plus[j] += h;
        minus[j] -= h;
        auto qp = parallel_pd::Kinematics(kind).Evaluate(plus);
        auto qm = parallel_pd::Kinematics(kind).Evaluate(minus);
        ASSERT_TRUE(qp.valid && qm.valid);
        for (size_t i = 0; i < 2; ++i) a[i][j] = (qp.q[i] - qm.q[i]) / (2 * h);
      }
      const auto vel = parallel_pd::Mul(a, {state[0].velocity, state[1].velocity});
      parallel_pd::Vec joint_torque{};
      for (size_t i = 0; i < 2; ++i)
        joint_torque[i] = target.kp[i] * (target.position[i] - q.q[i]) - target.kd[i] * vel[i];
      const auto expected = parallel_pd::TransposeMul(a, joint_torque);
      for (size_t i = 0; i < 2; ++i) {
        EXPECT_NEAR(parallel_pd::PdTorque(motors[i], state[i]) + motors[i].torque, expected[i], 0.025);
      }
    }
  }
}
}  // namespace aimrt_mujoco_sim::mujoco_sim_module
