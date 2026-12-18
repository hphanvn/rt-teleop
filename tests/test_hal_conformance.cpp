#include <gtest/gtest.h>

#include <Eigen/Dense>
#include <atomic>
#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <thread>

#include "drivers/mock_driver/mock_arm_driver.hpp"
#include "hal/arm_interface.hpp"
#include "hal/callback_arm_bridge.hpp"
#include "hal/driver_registry.hpp"
#include "hal/robot_profile_loader.hpp"
#include "rt_control_loop.hpp"

namespace
{

/// Example callback-driven 7-DoF vendor SDK adapter (simulates libfranka / KUKA FRI model
/// where the vendor SDK owns a background RT callback thread and exchanges state/commands).
class SimulatedCallback7DofArm final : public teleop::hal::ArmInterface
{
public:
  SimulatedCallback7DofArm()
  : profile_(teleop::hal::make_generic_seven_dof_profile())
  {
    profile_.name = "callback_7dof_sim";
    profile_.capabilities.is_callback_driven = true;
    profile_.capabilities.has_fault_recovery = true;
  }

  ~SimulatedCallback7DofArm() override { disconnect(); }

  bool connect() override
  {
    if (connected_) {
      return true;
    }
    bridge_.reset();
    stop_.store(false, std::memory_order_release);
    connected_ = true;

    // Seed initial state synchronously before returning so RtControlLoop::prepare() has valid q.
    teleop::hal::JointState init{};
    init.dof = profile_.dof;
    init.status = teleop::hal::RobotStatus::IDLE;
    init.q = profile_.ready_pose;
    bridge_.publish_state_from_sdk(init);

    sdk_thread_ = std::thread([this]() {
      std::array<double, teleop::hal::kMaxJoints> q = profile_.ready_pose;
      std::array<double, teleop::hal::kMaxJoints> dq{};
      uint64_t t_ns = 1'000'000ULL;
      while (!stop_.load(std::memory_order_acquire)) {
        teleop::hal::JointCommand cmd{};
        const bool active_cmd = bridge_.read_command_from_sdk(cmd, t_ns, 500'000'000ULL);
        teleop::hal::JointState st{};
        st.dof = profile_.dof;
        st.stamp_ns = t_ns;
        if (fault_injected_.load(std::memory_order_acquire)) {
          st.status = teleop::hal::RobotStatus::FAULT;
        } else if (active_cmd && cmd.mode == teleop::hal::ControlMode::JOINT_POSITION) {
          st.status = teleop::hal::RobotStatus::ACTIVE;
          for (std::size_t i = 0U; i < profile_.dof; ++i) {
            dq[i] = (cmd.q_target[i] - q[i]) * 500.0;
            q[i] = cmd.q_target[i];
          }
        } else {
          st.status = teleop::hal::RobotStatus::IDLE;
          dq.fill(0.0);
        }
        st.q = q;
        st.dq = dq;
        bridge_.publish_state_from_sdk(st);
        t_ns += 1'000'000ULL;
        std::this_thread::sleep_for(std::chrono::microseconds(500));
      }
    });
    return true;
  }

  void disconnect() override
  {
    stop_.store(true, std::memory_order_release);
    if (sdk_thread_.joinable()) {
      sdk_thread_.join();
    }
    connected_ = false;
  }

  [[nodiscard]] bool is_connected() const noexcept override { return connected_; }
  [[nodiscard]] std::size_t dof() const noexcept override { return profile_.dof; }
  [[nodiscard]] const teleop::hal::JointLimits & limits() const noexcept override
  {
    return profile_.limits;
  }
  [[nodiscard]] const teleop::hal::RobotProfile & profile() const noexcept override
  {
    return profile_;
  }

  bool clear_fault() noexcept override
  {
    fault_injected_.store(false, std::memory_order_release);
    ++clear_fault_calls;
    return true;
  }

  void inject_fault() noexcept { fault_injected_.store(true, std::memory_order_release); }

  bool read_state(teleop::hal::JointState & out_state, uint64_t now_ns) noexcept override
  {
    if (!connected_) {
      out_state.status = teleop::hal::RobotStatus::DISCONNECTED;
      return false;
    }
    return bridge_.read_state(out_state, now_ns);
  }

  bool write_command(const teleop::hal::JointCommand & cmd, uint64_t now_ns) noexcept override
  {
    if (!connected_) {
      return false;
    }
    return bridge_.write_command(cmd, now_ns);
  }

  std::atomic<int> clear_fault_calls{0};

private:
  teleop::hal::RobotProfile profile_{};
  teleop::hal::CallbackArmBridge bridge_{500'000'000ULL};
  std::atomic<bool> stop_{false};
  std::atomic<bool> fault_injected_{false};
  std::thread sdk_thread_{};
  bool connected_{false};
};

/// Example Cartesian-only vendor arm (no joint-level command access; consumes CARTESIAN_POSE).
class SimulatedCartesianOnlyArm final : public teleop::hal::ArmInterface
{
public:
  SimulatedCartesianOnlyArm()
  {
    profile_ = teleop::hal::make_generic_six_dof_profile();
    profile_.name = "cartesian_only_vendor";
    profile_.capabilities.supports_joint_position = false;
    profile_.capabilities.supports_joint_velocity = false;
    profile_.capabilities.supports_cartesian_pose = true;
    profile_.capabilities.supports_cartesian_twist = false;
    ee_pos_ = {0.50, 0.0, 0.50};
    ee_quat_ = {1.0, 0.0, 0.0, 0.0};
  }

  bool connect() override { connected_ = true; return true; }
  void disconnect() override { connected_ = false; }
  [[nodiscard]] bool is_connected() const noexcept override { return connected_; }
  [[nodiscard]] std::size_t dof() const noexcept override { return profile_.dof; }
  [[nodiscard]] const teleop::hal::JointLimits & limits() const noexcept override
  {
    return profile_.limits;
  }
  [[nodiscard]] const teleop::hal::RobotProfile & profile() const noexcept override
  {
    return profile_;
  }

  bool read_state(teleop::hal::JointState & out_state, uint64_t now_ns) noexcept override
  {
    if (!connected_) {
      return false;
    }
    out_state.dof = profile_.dof;
    out_state.stamp_ns = now_ns;
    out_state.status = status_;
    out_state.has_ee_pose = true;
    out_state.ee_pos = ee_pos_;
    out_state.ee_quat = ee_quat_;
    return true;
  }

  bool write_command(const teleop::hal::JointCommand & cmd, uint64_t /*now_ns*/) noexcept override
  {
    if (!connected_) {
      return false;
    }
    last_mode_ = cmd.mode;
    if (cmd.mode == teleop::hal::ControlMode::HOLD) {
      status_ = teleop::hal::RobotStatus::IDLE;
      return true;
    }
    if (cmd.mode == teleop::hal::ControlMode::CARTESIAN_POSE) {
      status_ = teleop::hal::RobotStatus::ACTIVE;
      ee_pos_ = cmd.cartesian_pos;
      ee_quat_ = cmd.cartesian_quat;
      return true;
    }
    return false;
  }

  [[nodiscard]] teleop::hal::ControlMode last_mode() const noexcept { return last_mode_; }
  [[nodiscard]] const std::array<double, 3> & ee_pos() const noexcept { return ee_pos_; }

private:
  teleop::hal::RobotProfile profile_{};
  bool connected_{false};
  teleop::hal::RobotStatus status_{teleop::hal::RobotStatus::IDLE};
  teleop::hal::ControlMode last_mode_{teleop::hal::ControlMode::HOLD};
  std::array<double, 3> ee_pos_{};
  std::array<double, 4> ee_quat_{1.0, 0.0, 0.0, 0.0};
};

void run_arm_hal_conformance_checks(teleop::hal::ArmInterface & arm)
{
  // Disconnected contract.
  teleop::hal::JointState st{};
  teleop::hal::JointCommand cmd{};
  cmd.dof = arm.dof();
  cmd.mode = teleop::hal::ControlMode::HOLD;
  EXPECT_FALSE(arm.is_connected());
  EXPECT_FALSE(arm.read_state(st, 1'000'000ULL));
  EXPECT_FALSE(arm.write_command(cmd, 1'000'000ULL));

  ASSERT_TRUE(arm.connect());
  EXPECT_TRUE(arm.is_connected());
  EXPECT_GE(arm.dof(), 1U);
  EXPECT_LE(arm.dof(), teleop::hal::kMaxJoints);
  EXPECT_EQ(arm.limits().dof, arm.dof());

  // Zero-allocation RT contract for read_state() and write_command().
  Eigen::internal::set_is_malloc_allowed(false);

  EXPECT_TRUE(arm.read_state(st, 2'000'000ULL));
  EXPECT_EQ(st.dof, arm.dof());

  // NaN / extreme limit command must be sanitized and never crash or allocate.
  cmd.mode = teleop::hal::ControlMode::JOINT_POSITION;
  cmd.q_target.fill(std::numeric_limits<double>::quiet_NaN());
  cmd.q_target[0] = 999.0;
  EXPECT_TRUE(arm.write_command(cmd, 3'000'000ULL));

  EXPECT_TRUE(arm.read_state(st, 4'000'000ULL));
  for (std::size_t i = 0U; i < arm.dof(); ++i) {
    EXPECT_TRUE(std::isfinite(st.q[i]));
    EXPECT_GE(st.q[i], arm.limits().q_min[i] - 1e-9);
    EXPECT_LE(st.q[i], arm.limits().q_max[i] + 1e-9);
  }

  cmd.mode = teleop::hal::ControlMode::HOLD;
  EXPECT_TRUE(arm.write_command(cmd, 5'000'000ULL));

  Eigen::internal::set_is_malloc_allowed(true);

  arm.disconnect();
  EXPECT_FALSE(arm.is_connected());
}

}  // namespace

TEST(HalConformanceTest, MockDriver6And7DofConformance)
{
  teleop::drivers::MockArmDriver mock6(teleop::hal::make_generic_six_dof_profile());
  run_arm_hal_conformance_checks(mock6);

  teleop::drivers::MockArmDriver mock7(teleop::hal::make_generic_seven_dof_profile());
  run_arm_hal_conformance_checks(mock7);
}

TEST(HalConformanceTest, DriverRegistryAndRobotConfigLoader)
{
  teleop::drivers::register_mock_driver();
  ASSERT_TRUE(teleop::hal::DriverRegistry::instance().has_driver("mock"));
  EXPECT_EQ(teleop::hal::DriverRegistry::instance().create("nonexistent_vendor", {}), nullptr);

  const std::string cfg_text = R"(
    # Custom 7-DoF arm config
    driver = mock
    driver.dof = 7
    robot.preset = generic_7dof
    robot.name = custom_franka_like
    robot.rate_hz = 1000
    base_mount.xyz = [0.0, 0.0, 0.1]
    base_mount.rpy = [0.0, 0.0, 1.57079632679]
    chain.0.rpy = [0.0, 0.0, 0.0]
    ee_offset.xyz = [0.0, 0.0, 0.10]
    workspace.min = [-0.6, -0.6, 0.05]
    workspace.max = [0.6, 0.6, 0.9]
    capabilities.fault_recovery = true
  )";

  teleop::hal::RobotConfigFile parsed{};
  std::string err;
  ASSERT_TRUE(teleop::hal::parse_robot_config_string(cfg_text, parsed, err)) << err;
  EXPECT_EQ(parsed.driver_name, "mock");
  EXPECT_TRUE(parsed.has_profile);
  EXPECT_EQ(parsed.profile.name, "custom_franka_like");
  EXPECT_EQ(parsed.profile.dof, 7U);
  EXPECT_EQ(parsed.profile.capabilities.preferred_rate_hz, 1000);
  EXPECT_TRUE(parsed.profile.capabilities.has_fault_recovery);
  EXPECT_NEAR(parsed.profile.base_mount.xyz[2], 0.1, 1e-9);

  auto arm = teleop::hal::DriverRegistry::instance().create(
    parsed.driver_name, parsed.driver_params, &parsed.profile);
  ASSERT_NE(arm, nullptr);
  EXPECT_EQ(arm->dof(), 7U);
  EXPECT_EQ(arm->profile().name, "custom_franka_like");
}

TEST(HalConformanceTest, CallbackDriven7DofArmThroughRtControlLoop)
{
  SimulatedCallback7DofArm arm;
  ASSERT_TRUE(arm.connect());

  teleop::hal::SimulatedGripper gripper;
  teleop::daemon::RtControlLoop loop(arm, gripper, 500, 250'000'000ULL, 0);
  loop.prepare(1'000'000ULL);
  EXPECT_EQ(loop.dof(), 7U);

  // Push a clutched WAN command and step RT loop with Eigen malloc disabled.
  teleop::daemon::StampedWanCommand scmd{};
  scmd.pkt.seq_num = 1U;
  scmd.pkt.flags = teleop::proto::kFlagClutchEngaged;
  scmd.pkt.pos[0] = 0.02;
  scmd.pkt.quat[0] = 1.0;
  scmd.pkt.motion_scale = 1.0F;
  teleop::proto::finalize_packet(scmd.pkt);
  ASSERT_TRUE(loop.cmd_ring().try_push(scmd));

  Eigen::internal::set_is_malloc_allowed(false);
  uint64_t t_ns = 3'000'000ULL;
  for (int i = 0; i < 10; ++i) {
    if (i > 0) {
      scmd.pkt.seq_num = static_cast<uint32_t>(i + 1);
      scmd.pkt.pos[0] = 0.02 + 0.005 * static_cast<double>(i);
      teleop::proto::finalize_packet(scmd.pkt);
      (void)loop.cmd_ring().try_push(scmd);
    }
    loop.step_once(t_ns, 2000.0, 0.0);
    t_ns += 2'000'000ULL;
  }
  Eigen::internal::set_is_malloc_allowed(true);

  teleop::daemon::TelemetryRecord rec{};
  bool saw_active = false;
  while (loop.telemetry_ring().try_pop(rec)) {
    EXPECT_EQ(rec.dof, 7U);
    if (rec.watchdog_state == static_cast<uint8_t>(teleop::safety::WatchdogState::ACTIVE)) {
      saw_active = true;
    }
  }
  EXPECT_TRUE(saw_active);

  // Inject hardware fault -> verify reset_fault triggers arm.clear_fault().
  arm.inject_fault();
  std::this_thread::sleep_for(std::chrono::milliseconds(5));
  loop.step_once(t_ns, 2000.0, 0.0);
  t_ns += 2'000'000ULL;

  teleop::daemon::StampedWanCommand reset_cmd{};
  reset_cmd.pkt.seq_num = 99U;
  reset_cmd.pkt.flags = teleop::proto::kFlagResetFault;
  reset_cmd.pkt.quat[0] = 1.0;
  reset_cmd.pkt.motion_scale = 1.0F;
  teleop::proto::finalize_packet(reset_cmd.pkt);
  ASSERT_TRUE(loop.cmd_ring().try_push(reset_cmd));
  loop.step_once(t_ns, 2000.0, 0.0);
  EXPECT_GE(arm.clear_fault_calls.load(), 1);
}

TEST(HalConformanceTest, CartesianOnlyVendorDriverThroughRtControlLoop)
{
  SimulatedCartesianOnlyArm arm;
  ASSERT_TRUE(arm.connect());

  teleop::hal::SimulatedGripper gripper;
  teleop::daemon::RtControlLoop loop(arm, gripper, 500, 250'000'000ULL, 0);
  loop.prepare(1'000'000ULL);

  // First engage clutch at origin, then move +X by 0.05 m.
  teleop::daemon::StampedWanCommand c1{};
  c1.pkt.seq_num = 1U;
  c1.pkt.flags = teleop::proto::kFlagClutchEngaged;
  c1.pkt.pos[0] = 0.0;
  c1.pkt.quat[0] = 1.0;
  c1.pkt.motion_scale = 1.0F;
  teleop::proto::finalize_packet(c1.pkt);
  ASSERT_TRUE(loop.cmd_ring().try_push(c1));
  loop.step_once(3'000'000ULL, 2000.0, 0.0);

  teleop::daemon::StampedWanCommand c2 = c1;
  c2.pkt.seq_num = 2U;
  c2.pkt.pos[0] = 0.05;
  teleop::proto::finalize_packet(c2.pkt);
  ASSERT_TRUE(loop.cmd_ring().try_push(c2));
  loop.step_once(5'000'000ULL, 2000.0, 0.0);

  EXPECT_EQ(arm.last_mode(), teleop::hal::ControlMode::CARTESIAN_POSE);
  EXPECT_GT(arm.ee_pos()[0], 0.50);
}

TEST(HalConformanceTest, RejectsInvalidConfigAndHandlesCallbackInitializingState)
{
  // Config loader must reject NaN and inverted safety bounds.
  {
    teleop::hal::RobotConfigFile bad_cfg{};
    std::string err;
    EXPECT_FALSE(teleop::hal::parse_robot_config_string(
      "workspace.max_linear_speed = nan\nrobot.name = bad\n", bad_cfg, err));
    EXPECT_FALSE(teleop::hal::parse_robot_config_string(
      "limits.q_min = [1.0]\nlimits.q_max = [-1.0]\nrobot.dof = 1\n", bad_cfg, err));
    EXPECT_FALSE(teleop::hal::parse_robot_config_string(
      "robot.rate_hz = 0\n", bad_cfg, err));
    EXPECT_FALSE(teleop::hal::parse_robot_config_string(
      "chain.-1.xyz = [0,0,0]\n", bad_cfg, err));
  }

  // Unseeded CallbackArmBridge must start in INITIALIZING (not FAULT) until SDK publishes.
  teleop::hal::CallbackArmBridge bridge(500'000'000ULL);
  teleop::hal::JointState st{};
  EXPECT_FALSE(bridge.read_state(st, 1'000'000ULL));
  EXPECT_EQ(st.status, teleop::hal::RobotStatus::INITIALIZING);

  // Valid state moves out of INITIALIZING, and non-finite SDK state trips FAULT.
  teleop::hal::JointState ok_st{};
  ok_st.dof = 6U;
  ok_st.status = teleop::hal::RobotStatus::IDLE;
  bridge.publish_state_from_sdk(ok_st);
  EXPECT_TRUE(bridge.read_state(st, 1'500'000ULL));
  EXPECT_EQ(st.status, teleop::hal::RobotStatus::IDLE);

  teleop::hal::JointState nan_st{};
  nan_st.dof = 6U;
  nan_st.status = teleop::hal::RobotStatus::IDLE;
  nan_st.q[0] = std::numeric_limits<double>::quiet_NaN();
  bridge.publish_state_from_sdk(nan_st);
  EXPECT_TRUE(bridge.read_state(st, 2'000'000ULL));
  EXPECT_EQ(st.status, teleop::hal::RobotStatus::FAULT);
}
