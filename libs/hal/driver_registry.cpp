#include "hal/driver_registry.hpp"

#include <algorithm>
#include <utility>

namespace teleop::hal
{

DriverRegistry & DriverRegistry::instance()
{
  static DriverRegistry registry;
  return registry;
}

void DriverRegistry::register_driver(const std::string & name, DriverFactory factory)
{
  std::lock_guard<std::mutex> lock(mutex_);
  factories_[name] = std::move(factory);
}

bool DriverRegistry::has_driver(const std::string & name) const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return factories_.find(name) != factories_.end();
}

std::unique_ptr<ArmInterface> DriverRegistry::create(
  const std::string & name,
  const DriverParams & params,
  const RobotProfile * profile_override) const
{
  DriverFactory factory;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto it = factories_.find(name);
    if (it == factories_.end()) {
      return nullptr;
    }
    factory = it->second;
  }
  return factory(params, profile_override);
}

std::vector<std::string> DriverRegistry::list_drivers() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  std::vector<std::string> names;
  names.reserve(factories_.size());
  for (const auto & kv : factories_) {
    names.push_back(kv.first);
  }
  std::sort(names.begin(), names.end());
  return names;
}

}  // namespace teleop::hal
