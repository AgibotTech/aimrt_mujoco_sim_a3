#include "mujoco_sim_module/o10_hands.h"

#include <algorithm>
#include <chrono>
#include <limits>
#include <stdexcept>

#include "aimrt_module_protobuf_interface/channel/protobuf_channel.h"

namespace aimrt_mujoco_sim::mujoco_sim_module {
namespace {
namespace pb = aimdk::protocol;

// Rows follow the O10 position and torque field numbers 1..10 for each hand.
struct Calibration {
  const char* joint;
  double command_offset, command_ratio;
  double state_offset, state_ratio, torque_ratio;
};
constexpr Calibration kAxes[] = {
    {"L_thumb_roll_joint", -1.12137, 0.0002810158, 3990.416602, 3558.519135, 162.627551},
    {"L_thumb_abad_joint", 1.6419379, -0.0004120431, 3984.869292, -2426.930491, 216.836735},
    {"L_thumb_mcp_joint", -0.841598, 0.0002054683, 4096.0, 4866.931718, 72.278912},
    {"L_index_abad_joint", 0.1640211, -4.0054e-05, 4095.0, -24966.323502, 68.438003},
    {"L_index_pip_joint", 1.4831676, -0.0003621899, 4095.0, -2760.982252, 72.278912},
    {"L_middle_pip_joint", 1.4831676, -0.0003621899, 4095.0, -2760.982252, 72.278912},
    {"L_ring_abad_joint", -0.169297, 4.13323e-05, 4096.0, 24194.167646, 46.095445},
    {"L_ring_pip_joint", 1.4831676, -0.0003621899, 4095.0, -2760.982252, 72.278912},
    {"L_pinky_abad_joint", -4.5316e-05, -4.51672e-05, -1.0, -22139.942164, 37.577365},
    {"L_pinky_pip_joint", 1.4831676, -0.0003621899, 4095.0, -2760.982252, 72.278912},
    {"R_thumb_roll_joint", 1.1210891, -0.0002810158, 3989.416602, -3558.519135, 162.627551},
    {"R_thumb_abad_joint", 0.0449665, -0.0004120431, 109.130708, -2426.930491, 216.836735},
    {"R_thumb_mcp_joint", 0.8413927, -0.0002054683, 4095.0, -4866.931718, 72.278912},
    {"R_index_abad_joint", -3.987e-05, -4.0054e-05, -1.0, -24966.323502, 68.438003},
    {"R_index_pip_joint", 1.4831676, -0.0003621899, 4095.0, -2760.982252, 72.278912},
    {"R_middle_pip_joint", 1.4831676, -0.0003621899, 4095.0, -2760.982252, 72.278912},
    {"R_ring_abad_joint", 0.0, 4.13323e-05, 0.0, 24194.167646, 46.095445},
    {"R_ring_pip_joint", 1.4831676, -0.0003621899, 4095.0, -2760.982252, 72.278912},
    {"R_pinky_abad_joint", 0.1849597, -4.51672e-05, 4095.0, -22139.942164, 37.577365},
    {"R_pinky_pip_joint", 1.4831676, -0.0003621899, 4095.0, -2760.982252, 72.278912},
};

const auto* Field(const google::protobuf::Message& message, int axis) {
  return message.GetDescriptor()->FindFieldByNumber(axis + 1);
}
int ReadAxis(const google::protobuf::Message& message, int axis) {
  return message.GetReflection()->GetInt32(message, Field(message, axis));
}
void SetAxis(google::protobuf::Message* message, int axis, int value) {
  message->GetReflection()->SetInt32(message, Field(*message, axis), value);
}
bool FitsWireValue(int value) {
  return value >= std::numeric_limits<int16_t>::min() && value <= std::numeric_limits<int16_t>::max();
}
void SetTimestamp(pb::Timestamp* stamp, uint64_t ns) {
  stamp->set_seconds(ns / 1000000000);
  stamp->set_nanos(ns % 1000000000);
}
void SetHeader(const pb::RequestHeader& request, pb::ResponseHeader* response, std::string_view error) {
  response->set_code(error.empty() ? 0 : 1);
  response->set_msg(error.empty() ? "success" : std::string(error));
  response->set_trace_id(request.trace_id());
  response->set_domin(request.domin());
  SetTimestamp(response->mutable_timestamp(), std::chrono::duration_cast<std::chrono::nanoseconds>(
                                                  std::chrono::system_clock::now().time_since_epoch())
                                                  .count());
}
// Sizes match the O10 tactile buffers published by hal_elink.
void FillPressure(pb::FingerPressure* p) {
  p->mutable_thumb_pressures()->Resize(16, 0);
  p->mutable_index_pressures()->Resize(18, 0);
  p->mutable_middle_pressures()->Resize(18, 0);
  p->mutable_ring_pressures()->Resize(18, 0);
  p->mutable_pinky_pressures()->Resize(18, 0);
  p->mutable_palm_pressures()->Resize(78, 0);
  p->mutable_back_of_hand_pressures()->Resize(102, 0);
}
}  // namespace

void O10Hands::Initialize(aimrt::CoreRef core, const mjModel& model) {
  static_assert(std::size(kAxes) == 20);
  for (size_t i = 0; i < axes_.size(); ++i) {
    int actuator = mj_name2id(&model, mjOBJ_ACTUATOR, kAxes[i].joint);
    int joint = mj_name2id(&model, mjOBJ_JOINT, kAxes[i].joint);
    if (actuator < 0 || joint < 0 || model.actuator_trnid[2 * actuator] != joint)
      throw std::runtime_error(std::string("Missing O10 actuator for ") + kAxes[i].joint);
    axes_[i] = {actuator, model.jnt_qposadr[joint], model.jnt_dofadr[joint]};
  }
  auto channel = core.GetChannelHandle();
  publisher_ = channel.GetPublisher("/body_drive/hand_joint_state");
  auto subscriber = channel.GetSubscriber("/body_drive/hand_joint_command");
  if (!publisher_ || !subscriber ||
      !aimrt::channel::RegisterPublishType<pb::HandStateChannel>(publisher_) ||
      !aimrt::channel::Subscribe<pb::HandCommandChannel>(subscriber, [this](const std::shared_ptr<const pb::HandCommandChannel>& msg) {
        Accept(msg->data());
      }) ||
      !core.GetRpcHandle().RegisterService(this))
    throw std::runtime_error("Failed to register O10 hand interfaces");
}

std::string_view O10Hands::Accept(const pb::HandCommand& command) {
  std::array<double, 20> targets;
  for (int i = 0; i < 20; ++i) {
    const auto& hand = i < 10 ? command.left() : command.right();
    if (!hand.has_agi_o10_hand() || !hand.agi_o10_hand().has_finger()) return "invalid hand command";
    const auto& finger = hand.agi_o10_hand().finger();
    int position = ReadAxis(finger.pos(), i % 10);
    if (!FitsWireValue(position) || !FitsWireValue(ReadAxis(finger.toq(), i % 10))) return "invalid hand command";
    targets[i] = kAxes[i].command_offset + kAxes[i].command_ratio * position;
  }
  std::lock_guard lock(mutex_);
  if (!state_) return "hand is not ready";
  pending_ = targets;
  return {};
}

void O10Hands::Apply(mjData& data) {
  std::lock_guard lock(mutex_);
  if (!pending_) return;
  for (size_t i = 0; i < axes_.size(); ++i) data.ctrl[axes_[i].actuator] = (*pending_)[i];
  pending_.reset();
}

void O10Hands::Reset(mjData& data) {
  std::lock_guard lock(mutex_);
  pending_.reset();
  state_.reset();
  for (const auto& axis : axes_) data.ctrl[axis.actuator] = data.qpos[axis.position];
}

void O10Hands::Sample(const mjData& data, uint64_t ns) {
  pb::HandStateChannel msg;
  SetTimestamp(msg.mutable_header()->mutable_timestamp(), ns);
  for (int side = 0; side < 2; ++side) {
    auto* hand = side == 0 ? msg.mutable_data()->mutable_left() : msg.mutable_data()->mutable_right();
    auto* finger = hand->mutable_agi_o10_hand()->mutable_finger();
    FillPressure(finger->mutable_pressure());
    for (int j = 0; j < 10; ++j) {
      const int i = 10 * side + j;
      const auto& cal = kAxes[i];
      SetAxis(finger->mutable_pos(), j, std::clamp(cal.state_offset + cal.state_ratio * data.qpos[axes_[i].position], 0.0, 4096.0));
      SetAxis(finger->mutable_toq(), j, std::clamp(127.5 + cal.torque_ratio * data.qfrc_actuator[axes_[i].dof], 0.0, 255.0));
    }
  }
  {
    std::lock_guard lock(mutex_);
    state_ = msg.data();
  }
  aimrt::channel::Publish(publisher_, msg);
}

aimrt::rpc::Status O10Hands::SetHandCommand(aimrt::rpc::ContextRef, const pb::HandCommandRequest& req, pb::CommonResponse& rsp) {
  auto error = Accept(req.data());
  SetHeader(req.header(), rsp.mutable_header(), error);
  rsp.set_state(error.empty() ? pb::CommonState_SUCCESS : pb::CommonState_FAILURE);
  return {};
}
aimrt::rpc::Status O10Hands::GetHandState(aimrt::rpc::ContextRef, const pb::CommonRequest& req, pb::HandStateResponse& rsp) {
  std::lock_guard lock(mutex_);
  if (state_) *rsp.mutable_data() = *state_;
  SetHeader(req.header(), rsp.mutable_header(), state_ ? "" : "hand state is not available");
  return {};
}
}  // namespace aimrt_mujoco_sim::mujoco_sim_module
