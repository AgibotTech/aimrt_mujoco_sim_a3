#include <cstdio>
#include "a3_ankle_waist_solver/ankle_solver.h"
#include "a3_ankle_waist_solver/waist_solver.h"

// Compile once against the pinned HAL archive to produce the reference fixture.
template <typename Solver>
void Samples(Solver& solver) {
  for (double pitch : {-0.24, 0.0, 0.19}) {
    for (double roll : {-0.11, 0.0, 0.13}) {
      auto motors = solver.IK({pitch, roll});
      auto joint = solver.FK(motors);
      for (auto pair : {motors, joint, solver.DIK({0.2, -0.4}), solver.DFK({0.3, 0.2}),
                        solver.IDyn({7, -4}), solver.FDyn({-4, 9}),
                        solver.RlConvertPos({70, 50}, {0.05, -0.03}), solver.RlConvertKd({3, 2})})
        std::printf("%.12g %.12g ", pair[0], pair[1]);
      std::puts("");
    }
  }
}

int main() {
  zy::AnkleAnalyticalSolver left(0), right(1);
  zy::WaistAnalyticalSolver waist;
  Samples(left);
  Samples(right);
  Samples(waist);
}
