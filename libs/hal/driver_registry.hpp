#pragma once

#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>
#include <vector>

#include "hal/arm_interface.hpp"

namespace teleop::hal
{

using DriverParams = std::unordered_map<std::string, std::string>;
using DriverFactory = std::function<std::unique_ptr<ArmInterface>(
  const DriverParams & params, const RobotProfile * profile_override)>;

/// Thread-safe factory registry allowing vendor arm drivers to register themselves
/// without hardcoding vendor enums or headers into robot_daemon.
class DriverRegistry
{
public:
  static DriverRegistry & instance();

  void register_driver(const std::string & name, DriverFactory factory);
  [[nodiscard]] bool has_driver(const std::string & name) const;
  [[nodiscard]] std::unique_ptr<ArmInterface> create(
    const std::string & name,
    const DriverParams & params,
    const RobotProfile * profile_override = nullptr) const;
  [[nodiscard]] std::vector<std::string> list_drivers() const;

private:
  DriverRegistry() = default;
  mutable std::mutex mutex_{};
  std::unordered_map<std::string, DriverFactory> factories_{};
};

/// Helper for automatic or explicit driver registration.
struct DriverRegistrar
{
  DriverRegistrar(const std::string & name, DriverFactory factory)
  {
    DriverRegistry::instance().register_driver(name, std::move(factory));
  }
};

}  // namespace teleop::hal
