#include "drivers/playground_driver/playground_arm_driver.hpp"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <memory>

#include "hal/driver_registry.hpp"

namespace teleop::drivers
{

hal::RobotProfile make_playground_six_dof_profile()
{
  hal::RobotProfile p{};
  p.name = "playground_6dof";
  p.dof = playground_sdk::kNumJoints;
  p.chain[0] = {{0.00, 0.00, 0.12}, {0.0, 0.0, 0.0}, {0.0, 0.0, 1.0}, false};
  p.chain[1] = {{0.00, 0.00, 0.10}, {0.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, false};
  p.chain[2] = {{0.00, 0.00, 0.35}, {0.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, false};
  p.chain[3] = {{0.20, 0.00, 0.00}, {0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, false};
  p.chain[4] = {{0.15, 0.00, 0.00}, {0.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, false};
  p.chain[5] = {{0.10, 0.00, 0.00}, {0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, false};
  p.ee_offset = {{0.08, 0.00, 0.00}, {0.0, 0.0, 0.0}};

  p.limits.dof = playground_sdk::kNumJoints;
  for (std::size_t i = 0U; i < playground_sdk::kNumJoints; ++i) {
    p.limits.q_min[i] = playground_sdk::kJointLowerLimits[i];
    p.limits.q_max[i] = playground_sdk::kJointUpperLimits[i];
    p.limits.dq_max[i] = playground_sdk::kJointVelLimits[i];
    p.limits.ddq_max[i] = 10.0;
    p.limits.dddq_max[i] = 40.0;
    p.ready_pose[i] = playground_sdk::kInitialJointPositions[i];
  }

  p.workspace.min_bound = {0.15, -0.45, 0.05};
  p.workspace.max_bound = {0.75, 0.45, 0.85};
  p.workspace.virtual_table_z = 0.05;
  p.workspace.max_reach_radius = 0.92;
  p.workspace.shoulder_origin = {0.0, 0.0, 0.22};
  p.workspace.max_linear_speed = 0.50;
  p.workspace.max_angular_speed = 1.50;

  p.capabilities.supports_joint_position = true;
  p.capabilities.supports_joint_velocity = true;
  p.capabilities.preferred_rate_hz = 500;
  return p;
}

PlaygroundArmDriver::PlaygroundArmDriver(
  const PlaygroundDriverConfig & cfg,
  const hal::RobotProfile * profile_override)
: cfg_(cfg),
  profile_(profile_override != nullptr ? *profile_override : make_playground_six_dof_profile())
{
  profile_.dof = playground_sdk::kNumJoints;
  profile_.limits.dof = playground_sdk::kNumJoints;
  for (std::size_t i = 0U; i < playground_sdk::kNumJoints; ++i) {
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
    bool finite_ok = true;
    for (std::size_t i = 0U; i < playground_sdk::kNumJoints; ++i) {
      if (!std::isfinite(latest_pkt.q[i]) || !std::isfinite(latest_pkt.dq[i]) ||
        !std::isfinite(latest_pkt.tau[i]))
      {
        finite_ok = false;
        break;
      }
    }
    has_rx_state_ = true;
    last_rx_ns_ = now_ns;
    latest_state_.stamp_ns = latest_pkt.timestamp_ns;
    if (!finite_ok) {
      latest_state_.status = hal::RobotStatus::FAULT;
    } else {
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
    case hal::ControlMode::JOINT_TORQUE:
    case hal::ControlMode::CARTESIAN_POSE:
    case hal::ControlMode::CARTESIAN_TWIST:
      return false;
  }

  for (std::size_t i = 0U; i < playground_sdk::kNumJoints; ++i) {
    const double q = std::isfinite(cmd.q_target[i]) ? cmd.q_target[i] : latest_state_.q[i];
    const double dq = std::isfinite(cmd.dq_target[i]) ? cmd.dq_target[i] : 0.0;
    pkt.q_target[i] = std::clamp(q, profile_.limits.q_min[i], profile_.limits.q_max[i]);
    pkt.dq_target[i] = std::clamp(dq, -profile_.limits.dq_max[i], profile_.limits.dq_max[i]);
  }

  return tx_sock_.send_to(robot_cmd_addr_, &pkt, sizeof(pkt));
}

namespace
{
bool parse_port_value(const std::string & s, uint16_t & out)
{
  if (s.empty() || s.front() == '-') {
    return false;
  }
  std::size_t pos = 0U;
  const unsigned long p = std::stoul(s, &pos);
  if (pos != s.size() || p == 0UL || p > 65535UL) {
    return false;
  }
  out = static_cast<uint16_t>(p);
  return true;
}

std::unique_ptr<hal::ArmInterface> create_playground_driver(
  const hal::DriverParams & params, const hal::RobotProfile * profile_override)
{
  PlaygroundDriverConfig cfg{};
  try {
    if (const auto it = params.find("robot_ip"); it != params.end()) {
      cfg.robot_ip = it->second;
    }
    if (const auto it = params.find("robot_cmd_port"); it != params.end()) {
      if (!parse_port_value(it->second, cfg.robot_cmd_port)) {
        std::cerr << "[playground_driver] Invalid robot_cmd_port: " << it->second << "\n";
        return nullptr;
      }
    }
    if (const auto it = params.find("bind_ip"); it != params.end()) {
      cfg.bind_ip = it->second;
    }
    if (const auto it = params.find("robot_state_port"); it != params.end()) {
      if (!parse_port_value(it->second, cfg.state_port)) {
        std::cerr << "[playground_driver] Invalid robot_state_port: " << it->second << "\n";
        return nullptr;
      }
    }
    if (const auto it = params.find("state_port"); it != params.end()) {
      if (!parse_port_value(it->second, cfg.state_port)) {
        std::cerr << "[playground_driver] Invalid state_port: " << it->second << "\n";
        return nullptr;
      }
    }
    if (const auto it = params.find("state_timeout_ms"); it != params.end()) {
      std::size_t pos = 0U;
      const double ms = std::stod(it->second, &pos);
      if (pos != it->second.size() || !std::isfinite(ms) || ms < 0.0) {
        std::cerr << "[playground_driver] Invalid state_timeout_ms: " << it->second << "\n";
        return nullptr;
      }
      cfg.state_timeout_ns = static_cast<uint64_t>(ms * 1e6);
    }
  } catch (const std::exception & e) {
    std::cerr << "[playground_driver] Parameter parse error: " << e.what() << "\n";
    return nullptr;
  }
  return std::make_unique<PlaygroundArmDriver>(cfg, profile_override);
}

const hal::DriverRegistrar g_playground_driver_registrar(
  "playground", create_playground_driver);
}  // namespace

void register_playground_driver()
{
  hal::DriverRegistry::instance().register_driver("playground", create_playground_driver);
}

}  // namespace teleop::drivers
