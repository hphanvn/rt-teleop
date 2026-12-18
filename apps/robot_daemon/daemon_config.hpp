#pragma once

#include <cstdint>
#include <string>

#include "hal/driver_registry.hpp"

namespace teleop::daemon
{

struct DaemonConfig
{
  std::string driver_name{"mock"};
  bool driver_explicit{false};
  std::string robot_config_path{};
  hal::DriverParams driver_params{};

  int rate_hz{500};
  bool rate_explicit{false};

  std::string wan_bind_ip{"0.0.0.0"};
  uint16_t wan_cmd_port{9100U};
  std::string operator_ip{"127.0.0.1"};
  uint16_t wan_telemetry_port{9101U};
  uint16_t viz_port{0U};  // 0 = disabled; e.g. 9102 for local RViz bridge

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
