#pragma once

#include <string>

#include "hal/driver_registry.hpp"
#include "hal/robot_profile.hpp"

namespace teleop::hal
{

struct RobotConfigFile
{
  std::string driver_name{};
  DriverParams driver_params{};
  bool has_profile{false};
  RobotProfile profile{make_generic_six_dof_profile()};
};

/// Parse a lightweight key=value (or flat key: value) robot configuration file.
/// Supports `#` comments, quoted values, comma/space/bracket-separated numeric lists,
/// and `driver.<key> = <val>` vendor parameters without external parser dependencies.
[[nodiscard]] bool load_robot_config_file(
  const std::string & path,
  RobotConfigFile & out_cfg,
  std::string & out_error);

/// Parse from an in-memory string (useful for unit tests and embedded configs).
[[nodiscard]] bool parse_robot_config_string(
  const std::string & content,
  RobotConfigFile & out_cfg,
  std::string & out_error);

}  // namespace teleop::hal
