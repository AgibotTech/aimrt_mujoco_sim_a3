#pragma once

#include <yaml-cpp/yaml.h>
#include <algorithm>
#include <memory>
#include "mujoco_sim_module/global.h"
#include "mujoco_sim_module/transmission/pair_drive.h"

namespace aimrt_mujoco_sim::mujoco_sim_module {
struct ParallelPair {
  size_t pitch, roll;
  parallel_pd::Kinematics solver;
  size_t motor1, motor2;
};

inline std::unique_ptr<ParallelPair> MakeParallelPair(const YAML::Node& pair, const std::vector<std::string>& names) {
  auto index = [&](const char* key) -> size_t {
    const auto name = pair[key].as<std::string>();
    const auto it = std::ranges::find(names, name);
    AIMRT_CHECK_ERROR_THROW(it != names.end(), "Unknown transmission joint {}", name);
    return it - names.begin();
  };
  const auto type = pair["type"].as<std::string>();
  AIMRT_CHECK_ERROR_THROW(type == "waist" || type == "left_ankle" || type == "right_ankle", "Unknown transmission {}", type);
  const bool waist = type == "waist";
  const int kind = waist ? 2 : static_cast<int>(type == "right_ankle");
  const auto pitch = index("pitch");
  const auto roll = index("roll");
  auto drive = std::make_unique<ParallelPair>(ParallelPair{
      pitch, roll, parallel_pd::Kinematics(kind), waist ? roll : pitch, waist ? pitch : roll});
  return drive;
}
}  // namespace aimrt_mujoco_sim::mujoco_sim_module
