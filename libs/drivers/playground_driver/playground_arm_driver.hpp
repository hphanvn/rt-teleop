#pragma once

#include <netinet/in.h>

#include <cstddef>
#include <cstdint>
#include <string>

#include "hal/arm_interface.hpp"
#include "playground_sdk_protocol.hpp"
#include "transport/udp_socket.hpp"

namespace teleop::drivers
{

struct PlaygroundDriverConfig
{
  std::string robot_ip{"127.0.0.1"};
  uint16_t robot_cmd_port{playground_sdk::kDefaultCommandPort};
  std::string bind_ip{"0.0.0.0"};
  uint16_t state_port{playground_sdk::kDefaultStatePort};
  uint64_t state_timeout_ns{500'000'000ULL};
};

/// Build the hardware profile matching ros2-play-ground `six_dof_arm.urdf.xacro`
/// and `docs/ROBOT_INTERFACE.md`.
[[nodiscard]] hal::RobotProfile make_playground_six_dof_profile();

/// Optional HAL driver that bridges teleop-core to the ROS 2 Playground
/// external_sdk_bridge over UDP (112B RobotCommandPacket / 168B RobotStatePacket).
class PlaygroundArmDriver final : public hal::ArmInterface
{
public:
  explicit PlaygroundArmDriver(
    const PlaygroundDriverConfig & cfg = PlaygroundDriverConfig{},
    const hal::RobotProfile * profile_override = nullptr);
  ~PlaygroundArmDriver() override;

  bool connect() override;
  void disconnect() override;
  [[nodiscard]] bool is_connected() const noexcept override { return connected_; }

  [[nodiscard]] std::size_t dof() const noexcept override { return playground_sdk::kNumJoints; }
  [[nodiscard]] const hal::JointLimits & limits() const noexcept override
  {
    return profile_.limits;
  }
  [[nodiscard]] const hal::RobotProfile & profile() const noexcept override { return profile_; }

  bool read_state(hal::JointState & out_state, uint64_t now_ns) noexcept override;
  bool write_command(const hal::JointCommand & cmd, uint64_t now_ns) noexcept override;

private:
  PlaygroundDriverConfig cfg_{};
  hal::RobotProfile profile_{};
  transport::UdpSocket rx_sock_{};
  transport::UdpSocket tx_sock_{};
  sockaddr_in robot_cmd_addr_{};

  bool connected_{false};
  bool has_rx_state_{false};
  bool has_rx_seq_{false};
  uint32_t last_rx_seq_{0U};
  uint64_t last_rx_ns_{0U};
  uint32_t tx_seq_{1U};

  hal::JointState latest_state_{};
};

/// Register the "playground" driver into hal::DriverRegistry.
void register_playground_driver();

}  // namespace teleop::drivers
