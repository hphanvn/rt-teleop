#include "drivers/mock_driver/mock_arm_driver.hpp"

#include <memory>
#include <string>

#include "hal/driver_registry.hpp"

namespace teleop::drivers
{

void register_mock_driver()
{
  hal::DriverRegistry::instance().register_driver(
    "mock",
    [](const hal::DriverParams & params, const hal::RobotProfile * profile_override)
    -> std::unique_ptr<hal::ArmInterface>
    {
      if (profile_override != nullptr) {
        return std::make_unique<MockArmDriver>(*profile_override);
      }
      const auto dof_it = params.find("dof");
      if (dof_it != params.end() && dof_it->second == "7") {
        return std::make_unique<MockArmDriver>(hal::make_generic_seven_dof_profile());
      }
      return std::make_unique<MockArmDriver>(hal::make_generic_six_dof_profile());
    });
}

namespace
{
const hal::DriverRegistrar g_mock_driver_registrar(
  "mock",
  [](const hal::DriverParams & params, const hal::RobotProfile * profile_override)
  -> std::unique_ptr<hal::ArmInterface>
  {
    if (profile_override != nullptr) {
      return std::make_unique<MockArmDriver>(*profile_override);
    }
    const auto dof_it = params.find("dof");
    if (dof_it != params.end() && dof_it->second == "7") {
      return std::make_unique<MockArmDriver>(hal::make_generic_seven_dof_profile());
    }
    return std::make_unique<MockArmDriver>(hal::make_generic_six_dof_profile());
  });
}  // namespace

}  // namespace teleop::drivers
