#pragma once

#include <cstdint>
#include <string>

namespace teleop::daemon
{

enum class DriverType : uint8_t
{
  PLAYGROUND = 0,
  MOCK = 1,
};

struct DaemonConfig
{
  DriverType driver{DriverType::PLAYGROUND};
  int rate_hz{500};
  std::string wan_bind_ip{"0.0.0.0"};
  uint16_t wan_cmd_port{9100U};
  std::string operator_ip{"127.0.0.1"};
  uint16_t wan_telemetry_port{9101U};

  std::string robot_ip{"127.0.0.1"};
  uint16_t robot_cmd_port{9000U};
  uint16_t robot_state_port{9001U};

  double watchdog_ms{250.0};
  int rt_priority{0};  // 0 = SCHED_OTHER, 1..90 = SCHED_FIFO
  std::string log_csv_path{};
  std::string log_bin_path{};
  double duration_sec{0.0};  // 0 = run until SIGINT/SIGTERM

  double chaos_delay_ms{0.0};
  double chaos_jitter_ms{0.0};
  double chaos_loss{0.0};
};

}  // namespace teleop::daemon
