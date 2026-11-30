// Copyright (c) 2023, AgiBot Inc.
// All rights reserved.

#include "mujoco_sim_module/subscriber/joint_actuator_subscriber.h"

#include <algorithm>
#include <cstddef>
#include "mujoco_sim_module/common/xmodel_reader.h"
#include "mujoco_sim_module/transmission/pair_drive.h"

namespace YAML {
template <>
struct convert<aimrt_mujoco_sim::mujoco_sim_module::subscriber::JointActuatorSubscriberBase::Options> {
  using Options = aimrt_mujoco_sim::mujoco_sim_module::subscriber::JointActuatorSubscriberBase::Options;
  static Node encode(const Options& rhs) {
    Node node;

    node["joints"] = YAML::Node();
    for (const auto& joint : rhs.joints) {
      Node joint_node;
      joint_node["name"] = joint.name;
      joint_node["bind_joint"] = joint.bind_joint;
      node["joints"].push_back(joint_node);
    }

    return node;
  }

  static bool decode(const Node& node, Options& rhs) {
    if (node["joints"] && node["joints"].IsSequence()) {
      for (const auto& joint_node : node["joints"]) {
        auto joint_node_options = Options::Joint{
            .name = joint_node["name"].as<std::string>(),
            .bind_joint = joint_node["bind_joint"].as<std::string>(),
            .direction = joint_node["direction"].as<double>(1),
            .offset = joint_node["offset"].as<double>(0),
            .mit = joint_node["mit"].as<std::vector<double>>(std::vector<double>{})};

        rhs.joints.emplace_back(std::move(joint_node_options));
      }
    }
    return true;
  }
};
}  // namespace YAML

namespace aimrt_mujoco_sim::mujoco_sim_module::subscriber {
void JointActuatorSubscriberBase::SetMj(mjModel* m, mjData* d) {
  m_ = m;
  d_ = d;
}

void JointActuatorSubscriberBase::ApplyCtrlData() {
  auto* current_command_array = command_array_.exchange(nullptr);
  if (current_command_array != nullptr) {
    ApplyCtrlValues(current_command_array, joint_num_);
    delete[] current_command_array;
  }
}

void JointActuatorSubscriberBase::ApplyCtrlValues(const double* ctrl_values, size_t ctrl_num) {
  if (joint_num_ == 0) return;

  if (ctrl_values == nullptr || ctrl_num != joint_num_) [[unlikely]] {
    AIMRT_WARN("Invalid ctrl data for topic '{}', expected {} joints, got {}.",
               subscriber_.GetTopic(), joint_num_, ctrl_num);
    return;
  }

  for (size_t i = 0; i < joint_num_; ++i) {
    d_->ctrl[actuator_addr_vec_[i]] = ctrl_values[i];
  }
}

void JointActuatorSubscriberBase::RegisterActuatorAddr() {
  for (auto const& joint : options_.joints) {
    int32_t actuator_id = common::GetJointActIdByJointName(m_, joint.bind_joint).value_or(-1);

    AIMRT_CHECK_ERROR_THROW(actuator_id >= 0, "Missing actuator for {}", joint.bind_joint);
    actuator_addr_vec_.emplace_back(actuator_id);
    joint_names_vec_.emplace_back(joint.name);
    joint_actuator_type_vec_.emplace_back(common::GetJointActTypeByJointName(m_, joint.bind_joint).value_or(""));

    auto joint_id = m_->actuator_trnid[static_cast<int32_t>(actuator_id * 2)];
    actuator_bind_joint_sensor_addr_vec_.emplace_back(ActuatorBindJointSensorAddr{
        .pos_addr = m_->jnt_qposadr[joint_id],
        .vel_addr = m_->jnt_dofadr[joint_id],
    });
  }

  joint_num_ = actuator_addr_vec_.size();
}

void JointActuatorSubscriberBase::InitializeBase(YAML::Node options_node) {
  if (options_node && !options_node.IsNull())
    options_ = options_node.as<Options>();

  for (const auto& joint : options_.joints) {
    AIMRT_CHECK_ERROR_THROW(joint.mit.empty() || joint.mit.size() == 10, "Invalid MIT bounds for {}", joint.name);
    for (size_t i = 0; i < joint.mit.size(); i += 2)
      AIMRT_CHECK_ERROR_THROW(std::isfinite(joint.mit[i]) && std::isfinite(joint.mit[i + 1]) && joint.mit[i] < joint.mit[i + 1],
                              "Invalid motor range for {}", joint.name);
  }
  RegisterActuatorAddr();
}

void JointActuatorSubscriber::Initialize(YAML::Node options_node) {
  InitializeBase(options_node);

  AIMRT_CHECK_ERROR_THROW(aimrt::channel::Subscribe<aimrt::protocols::sensor::JointCommandArray>(
                              subscriber_,
                              std::bind(&JointActuatorSubscriber::EventHandle, this, std::placeholders::_1)),
                          "Subscribe failed.");
}

void JointActuatorSubscriber::EventHandle(const std::shared_ptr<const aimrt::protocols::sensor::JointCommandArray>& commands) {
  if (stop_flag_) [[unlikely]]
    return;

  size_t joint_num_real = commands->joints_size();

  if (joint_num_ != joint_num_real) [[unlikely]] {
    AIMRT_WARN("The number of joints (topci: {}, expected: {}, actual: {}) in the options and the received message are different.",
               subscriber_.GetTopic(), joint_num_, joint_num_real);
    joint_num_real = std::min(joint_num_, joint_num_real);
  }

  auto* new_command_array = new double[joint_num_]();

  for (size_t ii = 0; ii < joint_num_real; ++ii) {
    const auto& joint_options = options_.joints[ii];
    const auto& command = commands->joints()[ii];

    auto itr = std::ranges::find(joint_names_vec_, command.name());
    if (itr == joint_names_vec_.end()) [[unlikely]] {
      AIMRT_WARN("Invalid msg for topic '{}', msg: {}, maybe the joint name : {} is not matched.",
                 subscriber_.GetTopic(), aimrt::Pb2CompactJson(*commands), command.name());

      delete[] new_command_array;
      return;
    }
    uint32_t joint_idx = std::distance(joint_names_vec_.begin(), itr);

    if (joint_actuator_type_vec_[joint_idx] == "position") {
      new_command_array[joint_idx] = command.position();
    } else if (joint_actuator_type_vec_[joint_idx] == "velocity") {
      new_command_array[joint_idx] = command.velocity();
    } else if (joint_actuator_type_vec_[joint_idx] == "motor") {
      // motor
      double state_posiotin = d_->qpos[actuator_bind_joint_sensor_addr_vec_[joint_idx].pos_addr];
      double state_velocity = d_->qvel[actuator_bind_joint_sensor_addr_vec_[joint_idx].vel_addr];

      new_command_array[joint_idx] = command.effort() +
                                     command.stiffness() * (command.position() - state_posiotin) +
                                     command.damping() * (command.velocity() - state_velocity);
    } else {
      AIMRT_WARN("Invalid joint actuator type '{}'.", joint_actuator_type_vec_[joint_idx]);
    }
  }

  auto* old_command_array = command_array_.exchange(new_command_array);
  delete[] old_command_array;
}

#ifdef AIMRT_MUJOCO_SIM_BUILD_WITH_ROS2
void JointActuatorRos2Subscriber::Initialize(YAML::Node options_node) {
  InitializeBase(options_node);

  AIMRT_CHECK_ERROR_THROW(aimrt::channel::Subscribe<aimrt_msgs::msg::JointCommandArray>(
                              subscriber_,
                              std::bind(&JointActuatorRos2Subscriber::EventHandle, this, std::placeholders::_1)),
                          "Subscribe failed.");
}
void JointActuatorRos2Subscriber::EventHandle(const std::shared_ptr<const aimrt_msgs::msg::JointCommandArray>& commands) {
  if (stop_flag_) [[unlikely]]
    return;

  size_t joint_num_real = commands->joints.size();

  if (joint_num_ != joint_num_real) [[unlikely]] {
    AIMRT_WARN("The number of joints (topci: {}, expected: {}, actual: {}) in the options and the received message are different.",
               subscriber_.GetTopic(), joint_num_, joint_num_real);
    joint_num_real = std::min(joint_num_, joint_num_real);
  }

  auto* new_command_array = new double[joint_num_]();

  for (size_t ii = 0; ii < joint_num_real; ++ii) {
    const auto& joint_options = options_.joints[ii];
    const auto command = commands->joints[ii];

    auto itr = std::ranges::find(joint_names_vec_, command.name);
    if (itr == joint_names_vec_.end()) [[unlikely]] {
      AIMRT_WARN("Invalid msg for topic '{}', msg: {}, Joint name '{}' is not matched.",
                 subscriber_.GetTopic(), aimrt_msgs::msg::to_yaml(*commands), command.name);

      delete[] new_command_array;
      return;
    }
    uint32_t joint_idx = std::distance(joint_names_vec_.begin(), itr);

    if (joint_actuator_type_vec_[joint_idx] == "position") {
      new_command_array[joint_idx] = command.position;
    } else if (joint_actuator_type_vec_[joint_idx] == "velocity") {
      new_command_array[joint_idx] = command.velocity;
    } else if (joint_actuator_type_vec_[joint_idx] == "motor") {
      // motor
      double state_posiotin = d_->qpos[actuator_bind_joint_sensor_addr_vec_[joint_idx].pos_addr];
      double state_velocity = d_->qvel[actuator_bind_joint_sensor_addr_vec_[joint_idx].vel_addr];

      new_command_array[joint_idx] = command.effort +
                                     command.stiffness * (command.position - state_posiotin) +
                                     command.damping * (command.velocity - state_velocity);
    } else {
      AIMRT_WARN("Invalid joint actuator type '{}'.", joint_actuator_type_vec_[joint_idx]);
    }
  }

  auto* old_command_array = command_array_.exchange(new_command_array);
  delete[] old_command_array;
}

void BodyDriveJointActuatorSubscriber::Initialize(YAML::Node options_node) {
  hal_order_ = options_node["hal_order"].as<bool>(false);
  auto pairs = options_node["parallel_pairs"];
  InitializeBase(options_node);
  for (const auto& pair : pairs) {
    auto drive = MakeParallelPair(pair, joint_names_vec_);
    for (auto motor : {drive->motor1, drive->motor2})
      AIMRT_CHECK_ERROR_THROW(!options_.joints[motor].mit.empty(), "Missing motor bounds for {}", joint_names_vec_[motor]);
    pairs_.push_back(std::move(drive));
  }
  latest_targets_.resize(joint_num_);
  applied_targets_.resize(joint_num_);
  ctrl_buffer_.resize(joint_num_, 0.0);

  AIMRT_CHECK_ERROR_THROW(aimrt::channel::Subscribe<joint_msgs::msg::JointCommand>(
                              subscriber_,
                              std::bind(&BodyDriveJointActuatorSubscriber::EventHandle, this, std::placeholders::_1)),
                          "Subscribe failed.");
}

void BodyDriveJointActuatorSubscriber::EventHandle(const std::shared_ptr<const joint_msgs::msg::JointCommand>& commands) {
  if (stop_flag_) [[unlikely]]
    return;

  if (!commands || commands->joints.size() < joint_num_) [[unlikely]] {
    AIMRT_WARN("Invalid msg for topic '{}', expected at least {} joints, got {}.",
               subscriber_.GetTopic(), joint_num_, commands ? commands->joints.size() : 0);
    return;
  }

  std::vector<JointCommandTarget> next_targets(joint_num_);
  for (size_t ii = 0; ii < joint_num_; ++ii) {
    const auto& command = commands->joints[ii];
    size_t joint_idx = ii;
    if (!hal_order_) {
      auto itr = std::ranges::find(joint_names_vec_, command.name);
      if (itr == joint_names_vec_.end()) return;
      joint_idx = std::distance(joint_names_vec_.begin(), itr);
    }
    if (!std::isfinite(command.position) || !std::isfinite(command.velocity) || !std::isfinite(command.effort) ||
        !std::isfinite(command.stiffness) || !std::isfinite(command.damping)) return;
    next_targets[joint_idx] = JointCommandTarget{
        .position = command.position,
        .velocity = command.velocity,
        .effort = command.effort,
        .stiffness = command.stiffness,
        .damping = command.damping,
    };
  }

  {
    std::lock_guard<std::mutex> lock(target_mutex_);
    latest_targets_ = std::move(next_targets);
    has_targets_ = true;
  }
}

void BodyDriveJointActuatorSubscriber::ApplyCtrlData() {
  std::lock_guard<std::mutex> lock(target_mutex_);
  if (!has_targets_ || latest_targets_.size() != joint_num_) return;

  if (ctrl_buffer_.size() != joint_num_) ctrl_buffer_.resize(joint_num_, 0.0);
  std::fill(ctrl_buffer_.begin(), ctrl_buffer_.end(), 0.0);

  for (size_t joint_idx = 0; joint_idx < joint_num_; ++joint_idx) {
    auto command = latest_targets_[joint_idx];
    const auto& joint = options_.joints[joint_idx];
    if (!joint.mit.empty()) {
      EncodeMotorCommand(joint, command.position, command.velocity, command.effort, command.stiffness, command.damping);
    }

    applied_targets_[joint_idx] = command;
    if (joint_actuator_type_vec_[joint_idx] == "position") {
      ctrl_buffer_[joint_idx] = command.position;
    } else if (joint_actuator_type_vec_[joint_idx] == "velocity") {
      ctrl_buffer_[joint_idx] = command.velocity;
    } else if (joint_actuator_type_vec_[joint_idx] == "motor") {
      const double state_position = d_->qpos[actuator_bind_joint_sensor_addr_vec_[joint_idx].pos_addr];
      const double state_velocity = d_->qvel[actuator_bind_joint_sensor_addr_vec_[joint_idx].vel_addr];

      ctrl_buffer_[joint_idx] = command.effort +
                                command.stiffness * (command.position - state_position) +
                                command.damping * (command.velocity - state_velocity);
    } else {
      AIMRT_WARN("Invalid joint actuator type '{}'.", joint_actuator_type_vec_[joint_idx]);
    }
  }

  for (const auto& pair : pairs_) {
    const auto& p = latest_targets_[pair->pitch];
    const auto& r = latest_targets_[pair->roll];
    const auto& pa = actuator_bind_joint_sensor_addr_vec_[pair->motor1];
    const auto& ra = actuator_bind_joint_sensor_addr_vec_[pair->motor2];
    const std::array<parallel_pd::MotorState, 2> state{{
        {d_->qpos[pa.pos_addr], d_->qvel[pa.vel_addr]}, {d_->qpos[ra.pos_addr], d_->qvel[ra.vel_addr]}}};
    const std::array calibration{PairCalibration(options_.joints[pair->motor1]), PairCalibration(options_.joints[pair->motor2])};
    const bool valid = p.velocity == 0 && r.velocity == 0 && p.effort == 0 && r.effort == 0 &&
                       p.stiffness >= 0 && r.stiffness >= 0 && p.damping >= 0 && r.damping >= 0;
    const auto motors = PairDrive(pair->solver, state, calibration,
                                  {{p.position, r.position}, {p.stiffness, r.stiffness}, {p.damping, r.damping}}, valid);
    for (size_t i = 0; i < 2; ++i) {
      const auto idx = i == 0 ? pair->motor1 : pair->motor2;
      const auto& motor = motors[i];
      applied_targets_[idx] = {motor.position, motor.velocity, motor.torque, motor.kp, motor.kd};
      ctrl_buffer_[idx] = std::clamp(parallel_pd::PdTorque(motor, state[i]) + motor.torque,
                                     calibration[i].torque.min, calibration[i].torque.max);
    }
  }
  applied_ = true;
  ApplyCtrlValues(ctrl_buffer_.data(), ctrl_buffer_.size());
}
joint_msgs::msg::JointCommand BodyDriveJointActuatorSubscriber::MotorCommandSnapshot() const {
  joint_msgs::msg::JointCommand msg;
  msg.joints.resize(joint_num_);
  for (size_t i = 0; i < joint_num_; ++i) {
    auto& out = msg.joints[i];
    const auto& joint = options_.joints[i];
    out.name = joint.name;
    if (!applied_) continue;
    const auto& target = applied_targets_[i];
    // HAL debug commands expose the decoded MIT wire coordinates.
    out.position = joint.direction * target.position - joint.offset;
    out.velocity = joint.direction * target.velocity;
    out.effort = joint.direction * target.effort;
    out.stiffness = target.stiffness;
    out.damping = target.damping;
  }
  return msg;
}
#endif
}  // namespace aimrt_mujoco_sim::mujoco_sim_module::subscriber
