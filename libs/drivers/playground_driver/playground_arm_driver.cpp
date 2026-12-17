#include "drivers/playground_driver/playground_arm_driver.hpp"

#include <algorithm>
#include <cmath>

namespace teleop::drivers
{

PlaygroundArmDriver::PlaygroundArmDriver(const PlaygroundDriverConfig & cfg)
: cfg_(cfg)
{
  limits_.dof = playground_sdk::kNumJoints;
  for (std::size_t i = 0U; i < playground_sdk::kNumJoints; ++i) {
    limits_.q_min[i] = playground_sdk::kJointLowerLimits[i];
    limits_.q_max[i] = playground_sdk::kJointUpperLimits[i];
    limits_.dq_max[i] = playground_sdk::kJointVelLimits[i];
    limits_.ddq_max[i] = 10.0;
    limits_.dddq_max[i] = 40.0;
    latest_state_.q[i] = playground_sdk::kInitialJointPositions[i];
  }
  latest_state_.dof = playground_sdk::kNumJoints;
  latest_state_.status = hal::RobotStatus::DISCONNECTED;
}

PlaygroundArmDriver::~PlaygroundArmDriver()
{
  disconnect();
}

bool PlaygroundArmDriver::connect()
{
  if (!transport::make_ipv4_endpoint(cfg_.robot_ip, cfg_.robot_cmd_port, robot_cmd_addr_)) {
    return false;
  }
  if (!rx_sock_.bind_ipv4(cfg_.bind_ip, cfg_.state_port)) {
    return false;
  }
  if (!tx_sock_.open_nonblocking()) {
    rx_sock_.close();
    return false;
  }
  connected_ = true;
  has_rx_state_ = false;
  has_rx_seq_ = false;
  tx_seq_ = 1U;
  latest_state_.status = hal::RobotStatus::IDLE;
  return true;
}

void PlaygroundArmDriver::disconnect()
{
  if (connected_) {
    hal::JointCommand hold{};
    hold.dof = playground_sdk::kNumJoints;
    hold.mode = hal::ControlMode::HOLD;
    (void)write_command(hold, 0U);
  }
  rx_sock_.close();
  tx_sock_.close();
  connected_ = false;
  latest_state_.status = hal::RobotStatus::DISCONNECTED;
}

bool PlaygroundArmDriver::read_state(hal::JointState & out_state, uint64_t now_ns) noexcept
{
  if (!connected_) {
    out_state = latest_state_;
    return false;
  }

  playground_sdk::RobotStatePacket latest_pkt{};
  bool got_packet = false;

  for (int i = 0; i < 64; ++i) {
    playground_sdk::RobotStatePacket pkt{};
    const ssize_t n = rx_sock_.recv_from(&pkt, sizeof(pkt));
    if (n <= 0) {
      break;
    }
    if (static_cast<std::size_t>(n) != sizeof(pkt)) {
      continue;
    }
    if (pkt.magic != playground_sdk::kProtocolMagic ||
      pkt.version != playground_sdk::kProtocolVersion)
    {
      continue;
    }
    if (has_rx_seq_ && static_cast<int32_t>(pkt.seq_num - last_rx_seq_) <= 0) {
      continue;
    }
    last_rx_seq_ = pkt.seq_num;
    has_rx_seq_ = true;
    latest_pkt = pkt;
    got_packet = true;
  }

  if (got_packet) {
    has_rx_state_ = true;
    last_rx_ns_ = now_ns;
    latest_state_.stamp_ns = latest_pkt.timestamp_ns;
    for (std::size_t i = 0U; i < playground_sdk::kNumJoints; ++i) {
      latest_state_.q[i] = latest_pkt.q[i];
      latest_state_.dq[i] = latest_pkt.dq[i];
      latest_state_.tau[i] = latest_pkt.tau[i];
    }

    switch (static_cast<playground_sdk::RobotMode>(latest_pkt.robot_mode)) {
      case playground_sdk::RobotMode::IDLE:
        latest_state_.status = hal::RobotStatus::IDLE;
        break;
      case playground_sdk::RobotMode::EXTERNAL_CONTROL_ACTIVE:
        latest_state_.status = hal::RobotStatus::ACTIVE;
        break;
      case playground_sdk::RobotMode::LIMIT_VIOLATION:
        latest_state_.status = hal::RobotStatus::LIMIT_VIOLATION;
        break;
      default:
        latest_state_.status = hal::RobotStatus::FAULT;
        break;
    }
  } else if (has_rx_state_ && now_ns >= last_rx_ns_ &&
    (now_ns - last_rx_ns_) > cfg_.state_timeout_ns)
  {
    latest_state_.status = hal::RobotStatus::DISCONNECTED;
    has_rx_seq_ = false;
  }

  out_state = latest_state_;
  return has_rx_state_ && latest_state_.status != hal::RobotStatus::DISCONNECTED;
}

bool PlaygroundArmDriver::write_command(const hal::JointCommand & cmd, uint64_t /*now_ns*/) noexcept
{
  if (!connected_) {
    return false;
  }

  playground_sdk::RobotCommandPacket pkt{};
  pkt.magic = playground_sdk::kProtocolMagic;
  pkt.version = playground_sdk::kProtocolVersion;
  pkt.seq_num = tx_seq_++;

  switch (cmd.mode) {
    case hal::ControlMode::HOLD:
      pkt.cmd_mode = static_cast<uint8_t>(playground_sdk::CommandMode::HOLD);
      break;
    case hal::ControlMode::JOINT_POSITION:
      pkt.cmd_mode = static_cast<uint8_t>(playground_sdk::CommandMode::POSITION);
      break;
    case hal::ControlMode::JOINT_VELOCITY:
      pkt.cmd_mode = static_cast<uint8_t>(playground_sdk::CommandMode::VELOCITY);
      break;
  }

  for (std::size_t i = 0U; i < playground_sdk::kNumJoints; ++i) {
    const double q = std::isfinite(cmd.q_target[i]) ? cmd.q_target[i] : latest_state_.q[i];
    const double dq = std::isfinite(cmd.dq_target[i]) ? cmd.dq_target[i] : 0.0;
    pkt.q_target[i] = std::clamp(q, limits_.q_min[i], limits_.q_max[i]);
    pkt.dq_target[i] = std::clamp(dq, -limits_.dq_max[i], limits_.dq_max[i]);
  }

  return tx_sock_.send_to(robot_cmd_addr_, &pkt, sizeof(pkt));
}

}  // namespace teleop::drivers
