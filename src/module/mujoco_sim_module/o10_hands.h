#pragma once

#include <array>
#include <mutex>
#include <optional>
#include <string_view>

#include "aimdk/protocol/hal/hand/hal_hand_service.aimrt_rpc.pb.h"
#include "aimdk/protocol/hal/hand/hand_channel.pb.h"
#include "aimrt_module_cpp_interface/core.h"
#include "mujoco/mujoco.h"

namespace aimrt_mujoco_sim::mujoco_sim_module {

// Only the simulation thread accesses mjData. Transport callbacks exchange entire
// bilateral targets and completed snapshots under the same lock.
class O10Hands final : public aimdk::protocol::HalHandServiceSyncService {
 public:
  void Initialize(aimrt::CoreRef core, const mjModel& model);
  void Reset(mjData& data);
  void Apply(mjData& data);
  void Sample(const mjData& data, uint64_t timestamp_ns);
  aimrt::rpc::Status GetHandState(aimrt::rpc::ContextRef, const aimdk::protocol::CommonRequest&, aimdk::protocol::HandStateResponse&) override;
  aimrt::rpc::Status SetHandCommand(aimrt::rpc::ContextRef, const aimdk::protocol::HandCommandRequest&, aimdk::protocol::CommonResponse&) override;

 private:
  std::string_view Accept(const aimdk::protocol::HandCommand& command);
  struct Axis {
    int actuator;
    int position;
    int dof;
  };
  std::array<Axis, 20> axes_{};
  aimrt::channel::PublisherRef publisher_;
  std::mutex mutex_;
  std::optional<std::array<double, 20>> pending_;
  std::optional<aimdk::protocol::HandState> state_;
};
}  // namespace aimrt_mujoco_sim::mujoco_sim_module
