// Run against the Ultra simulator in its isolated IPC/ROS test environment.
#include <chrono>
#include <condition_variable>
#include <iostream>
#include <stdexcept>
#include <thread>

#include "aimdk/protocol/hal/hand/hal_hand_service.aimrt_rpc.pb.h"
#include "aimdk/protocol/hal/hand/hand_channel.pb.h"
#include "aimrt_module_protobuf_interface/channel/protobuf_channel.h"
#include "core/aimrt_core.h"

using namespace std::chrono_literals;
namespace pb = aimdk::protocol;

void Check(bool result, const char* message) {
  if (!result) throw std::runtime_error(message);
}

auto Command(int left, int right) {
  pb::HandCommandChannel msg;
  for (auto* hand : {msg.mutable_data()->mutable_left(), msg.mutable_data()->mutable_right()}) {
    auto* pos = hand->mutable_agi_o10_hand()->mutable_finger()->mutable_pos();
    for (int i = 0; i < 10; ++i)
      pos->GetReflection()->SetInt32(pos, pos->GetDescriptor()->field(i), hand == &msg.data().left() ? left : right);
  }
  return msg;
}

int main(int argc, char** argv) {
  if (argc != 2) return 2;
  std::mutex mutex;
  std::condition_variable changed;
  pb::HandState latest;
  unsigned samples = 0;
  int64_t first_ns = 0, last_ns = 0;
  aimrt::runtime::core::AimRTCore core;
  std::future<void> run;
  try {
    core.Initialize({.cfg_file_path = argv[1]});
    aimrt::CoreRef module(core.GetModuleManager().CreateModule("O10InterfaceCheck"));
    auto channel = module.GetChannelHandle();
    auto pub = channel.GetPublisher("/body_drive/hand_joint_command");
    auto sub = channel.GetSubscriber("/body_drive/hand_joint_state");
    Check(aimrt::channel::RegisterPublishType<pb::HandCommandChannel>(pub), "command registration");
    Check(aimrt::channel::Subscribe<pb::HandStateChannel>(sub, [&](const std::shared_ptr<const pb::HandStateChannel>& msg) {
            std::lock_guard lock(mutex);
            latest = msg->data();
            const auto& stamp = msg->header().timestamp();
            last_ns = stamp.seconds() * 1000000000 + stamp.nanos();
            if (!samples++) first_ns = last_ns;
            changed.notify_one();
          }),
          "state registration");
    Check(pb::RegisterHalHandServiceClientFunc(module.GetRpcHandle()), "RPC registration");
    pb::HalHandServiceSyncProxy proxy(module.GetRpcHandle());
    auto ctx = [&] {
      auto context = proxy.NewContextSharedPtr();
      context->SetTimeout(2s);
      return context;
    };
    run = core.AsyncStart();
    {
      std::unique_lock lock(mutex);
      Check(changed.wait_for(lock, 10s, [&] { return samples >= 100; }), "missing iceoryx feedback");
      const double hz = (samples - 1) * 1e9 / (last_ns - first_ns);
      Check(hz > 85 && hz < 115, "feedback rate");
      const auto& finger = latest.left().agi_o10_hand().finger();
      Check(finger.has_toq() && finger.pressure().palm_pressures_size() == 78 &&
                finger.pressure().back_of_hand_pressures_size() == 102,
            "O10 feedback layout");
    }
    auto left_closed = Command(800, 3300);
    for (int i = 0; i < 10; ++i) {
      aimrt::channel::Publish(pub, left_closed);
      std::this_thread::sleep_for(50ms);
    }
    pb::HandStateResponse state;
    Check(proxy.GetHandState(ctx(), {}, state).OK() && state.has_data(), "GetHandState over ROS 2");
    auto bent = [](const pb::SingleHandState& s) { return s.agi_o10_hand().finger().pos().index_bent_pos_1(); };
    Check(bent(state.data().right()) - bent(state.data().left()) > 1000, "iceoryx command to RPC feedback");
    pb::HandCommandRequest req;
    pb::CommonResponse rsp;
    *req.mutable_data() = Command(3300, 800).data();
    Check(proxy.SetHandCommand(ctx(), req, rsp).OK() && rsp.state() == pb::CommonState_SUCCESS, "SetHandCommand over ROS 2");
    auto bad = left_closed;
    bad.mutable_data()->mutable_right()->mutable_agi_o10_hand()->mutable_finger()->mutable_toq()->set_index_bend_torque(32768);
    aimrt::channel::Publish(pub, bad);
    *req.mutable_data() = bad.data();
    Check(proxy.SetHandCommand(ctx(), req, rsp).OK() && rsp.state() == pb::CommonState_FAILURE, "out-of-range torque accepted");
    auto* right = req.mutable_data()->mutable_right();
    right->Clear();
    right->GetReflection()->MutableUnknownFields(right)->AddLengthDelimited(3, "");
    Check(proxy.SetHandCommand(ctx(), req, rsp).OK() && rsp.state() == pb::CommonState_FAILURE, "wrong hand type accepted");
    req.mutable_data()->clear_right();
    Check(proxy.SetHandCommand(ctx(), req, rsp).OK() && rsp.state() == pb::CommonState_FAILURE, "single hand accepted");
    {
      std::unique_lock lock(mutex);
      Check(changed.wait_for(lock, 3s, [&] { return bent(latest.left()) - bent(latest.right()) > 1000; }),
            "RPC command to iceoryx feedback");
    }
    core.Shutdown();
    run.wait();
    std::cout << "O10 bilateral iceoryx and ROS 2 RPC checks passed\n";
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    core.Shutdown();
    if (run.valid()) run.wait();
    return 1;
  }
}
