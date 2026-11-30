#include "mujoco_sim_module/studio_stream.h"

#include <sys/socket.h>
#include <unistd.h>
#include <cstring>
#include <stdexcept>
#include <system_error>

namespace aimrt_mujoco_sim::mujoco_sim_module {
namespace {
sockaddr_un Address(const std::string& path) {
  sockaddr_un address{};
  address.sun_family = AF_UNIX;
  if (path.size() >= sizeof(address.sun_path)) throw std::invalid_argument("Studio socket path too long");
  std::memcpy(address.sun_path, path.c_str(), path.size() + 1);
  return address;
}
}  // namespace

StudioStream::StudioStream(const std::string& directory, const mjModel* model)
    : viewer_(Address(directory + "/viewer")), path_(directory + "/plant"), state_(mj_stateSize(model, mjSTATE_INTEGRATION)) {
  const auto address = Address(path_);
  fd_ = socket(AF_UNIX, SOCK_DGRAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
  if (fd_ < 0) throw std::system_error(errno, std::generic_category(), "Studio socket");
  if (bind(fd_, reinterpret_cast<const sockaddr*>(&address), sizeof(address))) {
    const auto error = errno;
    close(fd_);
    throw std::system_error(error, std::generic_category(), "Studio bind");
  }
}

StudioStream::~StudioStream() {
  close(fd_);
  unlink(path_.c_str());
}

StudioStream::Controls StudioStream::PollControls() {
  bool single_step = false;
  bool reset = false;
  char command;
  while (recv(fd_, &command, 1, MSG_TRUNC) == 1) {
    if (command == 'P') paused_ = true;
    if (command == 'R') paused_ = false;
    if (command == 'S') single_step = true;
    if (command == 'K') reset = true;
  }
  return {.step = !paused_ || single_step, .reset = reset};
}

void StudioStream::Publish(const mjModel* model, const mjData* data, const std::vector<std::string_view>& missing) {
  std::string groups;
  for (auto topic : missing) {
    topic.remove_prefix(topic.find_last_of('/') + 1);
    if (topic.ends_with("_joint_command")) topic.remove_suffix(std::string_view("_joint_command").size());
    if (!groups.empty()) groups += ", ";
    groups += topic;
  }
  mj_getState(model, data, state_.data(), mjSTATE_INTEGRATION);
  iovec parts[] = {{groups.data(), groups.size() + 1}, {state_.data(), state_.size() * sizeof(mjtNum)}};
  msghdr packet{};
  packet.msg_name = &viewer_;
  packet.msg_namelen = sizeof(viewer_);
  packet.msg_iov = parts;
  packet.msg_iovlen = 2;
  // A slow or starting renderer may miss frames but can never stall EtherCAT cadence.
  sendmsg(fd_, &packet, MSG_DONTWAIT | MSG_NOSIGNAL);
}
}  // namespace aimrt_mujoco_sim::mujoco_sim_module
