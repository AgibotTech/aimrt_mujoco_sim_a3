#include "mujoco_sim_module/studio_stream.h"

#include <gtest/gtest.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cstring>
#include <filesystem>
#include <memory>

namespace aimrt_mujoco_sim::mujoco_sim_module {
namespace {
class StudioStreamTest : public testing::Test {
 protected:
  void SetUp() override {
    char path[] = "/tmp/a3-studio-test-XXXXXX";
    ASSERT_NE(mkdtemp(path), nullptr);
    directory = path;
    viewer = socket(AF_UNIX, SOCK_DGRAM | SOCK_NONBLOCK, 0);
    ASSERT_GE(viewer, 0);
    auto address = Address("viewer");
    ASSERT_EQ(bind(viewer, reinterpret_cast<const sockaddr*>(&address), sizeof(address)), 0);
  }
  void TearDown() override {
    if (viewer >= 0) close(viewer);
    if (!directory.empty()) std::filesystem::remove_all(directory);
  }
  sockaddr_un Address(const char* name) const {
    sockaddr_un address{};
    address.sun_family = AF_UNIX;
    std::strcpy(address.sun_path, (directory + "/" + name).c_str());
    return address;
  }
  void Send(char command) {
    auto plant = Address("plant");
    ASSERT_EQ(sendto(viewer, &command, 1, 0, reinterpret_cast<const sockaddr*>(&plant), sizeof(plant)), 1);
  }
  std::string directory;
  int viewer = -1;
};

TEST_F(StudioStreamTest, TracksAuthoritativeTimeAndControls) {
  std::unique_ptr<mjSpec, decltype(&mj_deleteSpec)> spec(mj_makeSpec(), mj_deleteSpec);
  std::unique_ptr<mjModel, decltype(&mj_deleteModel)> m(mj_compile(spec.get(), nullptr), mj_deleteModel);
  ASSERT_NE(m, nullptr);
  std::unique_ptr<mjData, decltype(&mj_deleteData)> d(mj_makeData(m.get()), mj_deleteData);
  StudioStream stream(directory, m.get());
  d->time = 4.125;
  stream.Publish(m.get(), d.get(), {"/body_drive/leg_joint_command"});
  char packet[256];
  auto n = recv(viewer, packet, sizeof(packet), MSG_TRUNC);
  ASSERT_EQ(n, 4 + sizeof(mjtNum) * mj_stateSize(m.get(), mjSTATE_INTEGRATION));
  ASSERT_STREQ(packet, "leg");
  mjtNum time;
  std::memcpy(&time, packet + 4, sizeof(time));
  EXPECT_EQ(time, d->time);
  Send('P');
  EXPECT_FALSE(stream.PollControls().step);
  Send('S');
  EXPECT_TRUE(stream.PollControls().step);
  EXPECT_FALSE(stream.PollControls().step);
  Send('K');
  EXPECT_TRUE(stream.PollControls().reset);
  EXPECT_FALSE(stream.PollControls().reset);
  Send('R');
  EXPECT_TRUE(stream.PollControls().step);
}
}  // namespace
}  // namespace aimrt_mujoco_sim::mujoco_sim_module
