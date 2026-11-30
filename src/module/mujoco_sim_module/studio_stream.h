// Local snapshot transport for the native Filament viewer.
#pragma once

#include <string>
#include <string_view>
#include <vector>

#include <mujoco/mujoco.h>
#include <sys/un.h>

namespace aimrt_mujoco_sim::mujoco_sim_module {

class StudioStream {
 public:
  StudioStream(const std::string& directory, const mjModel* model);
  ~StudioStream();
  StudioStream(const StudioStream&) = delete;
  StudioStream& operator=(const StudioStream&) = delete;

  struct Controls {
    bool step;
    bool reset;
  };
  Controls PollControls();
  void Publish(const mjModel* model, const mjData* data, const std::vector<std::string_view>& missing);

 private:
  int fd_;
  sockaddr_un viewer_;
  std::string path_;
  std::vector<mjtNum> state_;
  bool paused_ = false;
};
}  // namespace aimrt_mujoco_sim::mujoco_sim_module
