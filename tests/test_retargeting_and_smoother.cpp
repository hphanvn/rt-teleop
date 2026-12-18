#include <gtest/gtest.h>

#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <array>
#include <cmath>
#include <cstring>

#include "control/kinematics.hpp"
#include "control/smoother.hpp"
#ifdef TELEOP_HAS_PLAYGROUND
#include "drivers/playground_driver/playground_arm_driver.hpp"
#include "playground_sdk_protocol.hpp"
#endif
#include "retargeting/one_euro_filter.hpp"
#include "retargeting/relative_clutch.hpp"
#include "transport/udp_socket.hpp"
#include "wan_teleop_packet.hpp"

TEST(RetargetingTest, OneEuroFilterAttenuatesTremor)
{
  teleop::retargeting::OneEuroFilter filter(teleop::retargeting::OneEuroConfig{1.0, 0.02, 1.0});
  double max_abs_filtered = 0.0;
  for (int i = 0; i < 200; ++i) {
    const double t = static_cast<double>(i) * 0.01;
    const double jitter = 0.05 * std::sin(2.0 * 3.14159265 * 20.0 * t);  // 20 Hz tremor
    const double y = filter.filter(jitter, 0.01);
    if (i > 20) {
      max_abs_filtered = std::max(max_abs_filtered, std::abs(y));
    }
  }
  EXPECT_LT(max_abs_filtered, 0.01);
}

TEST(RetargetingTest, RelativeClutchZeroJumpAndScaling)
{
  teleop::retargeting::RelativeClutch clutch;
  const teleop::retargeting::PoseSE3 op0{
    Eigen::Vector3d(1.0, -2.0, 0.5), Eigen::Quaterniond::Identity()};
  const teleop::retargeting::PoseSE3 rob0{
    Eigen::Vector3d(0.45, 0.0, 0.45), Eigen::Quaterniond::Identity()};

  const auto engaged0 = clutch.update(true, op0, rob0, 0.5);
  EXPECT_NEAR((engaged0.position - rob0.position).norm(), 0.0, 1e-9);

  const teleop::retargeting::PoseSE3 op1{
    Eigen::Vector3d(1.2, -2.0, 0.5), Eigen::Quaterniond::Identity()};
  const auto target = clutch.update(true, op1, rob0, 0.5);
  EXPECT_NEAR(target.position.x(), 0.55, 1e-9);
  EXPECT_NEAR(target.position.y(), 0.0, 1e-9);
}

TEST(SmootherTest, TrajectorySmootherRespectsLimitsAndStops6And7Dof)
{
  for (const auto & prof : {
      teleop::hal::make_generic_six_dof_profile(),
      teleop::hal::make_generic_seven_dof_profile()})
  {
    teleop::control::TrajectorySmoother smoother(0.002);
    smoother.set_limits(prof.limits);

    std::array<double, teleop::hal::kMaxJoints> q0 = prof.ready_pose;
    std::array<double, teleop::hal::kMaxJoints> q_tgt = prof.ready_pose;
    q_tgt[0] += 0.4;
    q_tgt[prof.dof - 1U] += 0.35;
    smoother.reset(q0);

    teleop::control::SmootherOutput out{};
    for (int i = 0; i < 600; ++i) {
      out = smoother.step_position(q_tgt);
      EXPECT_EQ(out.dof, prof.dof);
      for (std::size_t j = 0U; j < prof.dof; ++j) {
        EXPECT_LE(std::abs(out.dq[j]), prof.limits.dq_max[j] + 1e-6);
      }
      if (prof.dof < teleop::hal::kMaxJoints) {
        EXPECT_DOUBLE_EQ(out.q[6], 0.0);
        EXPECT_DOUBLE_EQ(out.dq[6], 0.0);
      }
    }
    EXPECT_NEAR(out.q[0], q_tgt[0], 0.02);
    EXPECT_NEAR(out.q[prof.dof - 1U], q_tgt[prof.dof - 1U], 0.02);

    for (int i = 0; i < 400; ++i) {
      out = smoother.step_stop();
    }
    for (std::size_t j = 0U; j < prof.dof; ++j) {
      EXPECT_NEAR(out.dq[j], 0.0, 1e-2);
    }
  }
}

TEST(ProtocolAndDriverTest, WanCrcValidation)
{
  teleop::proto::WanCommandPacket pkt{};
  pkt.seq_num = 42U;
  pkt.pos[0] = 0.25;
  teleop::proto::finalize_packet(pkt);
  EXPECT_TRUE(teleop::proto::validate_packet(pkt));
  pkt.pos[0] = 0.26;
  EXPECT_FALSE(teleop::proto::validate_packet(pkt));

  teleop::proto::WanTelemetryPacket tpkt{};
  tpkt.seq_num = 7U;
  tpkt.dof = 7U;
  tpkt.joint_pos[6] = 0.123;
  teleop::proto::finalize_packet(tpkt);
  EXPECT_TRUE(teleop::proto::validate_packet(tpkt));
  tpkt.joint_pos[6] = 0.124;
  EXPECT_FALSE(teleop::proto::validate_packet(tpkt));
}

#ifdef TELEOP_HAS_PLAYGROUND
TEST(ProtocolAndDriverTest, PlaygroundLoopback)
{
  teleop::drivers::PlaygroundDriverConfig cfg{};
  cfg.robot_ip = "127.0.0.1";
  cfg.robot_cmd_port = 19000U;
  cfg.bind_ip = "127.0.0.1";
  cfg.state_port = 19001U;

  teleop::transport::UdpSocket sim_rx;
  ASSERT_TRUE(sim_rx.bind_ipv4("127.0.0.1", 19000U));
  teleop::transport::UdpSocket sim_tx;
  ASSERT_TRUE(sim_tx.open_nonblocking());
  sockaddr_in driver_state_addr{};
  ASSERT_TRUE(teleop::transport::make_ipv4_endpoint("127.0.0.1", 19001U, driver_state_addr));

  teleop::drivers::PlaygroundArmDriver drv(cfg);
  ASSERT_TRUE(drv.connect());

  playground_sdk::RobotStatePacket spkt{};
  spkt.magic = playground_sdk::kProtocolMagic;
  spkt.version = playground_sdk::kProtocolVersion;
  spkt.robot_mode = static_cast<uint8_t>(playground_sdk::RobotMode::EXTERNAL_CONTROL_ACTIVE);
  spkt.seq_num = 1U;
  spkt.q[0] = 0.33;
  ASSERT_TRUE(sim_tx.send_to(driver_state_addr, &spkt, sizeof(spkt)));

  teleop::hal::JointState js{};
  ASSERT_TRUE(drv.read_state(js, 1'000'000ULL));
  EXPECT_NEAR(js.q[0], 0.33, 1e-9);

  teleop::hal::JointCommand jcmd{};
  jcmd.dof = 6U;
  jcmd.mode = teleop::hal::ControlMode::JOINT_POSITION;
  jcmd.q_target[0] = 0.44;
  ASSERT_TRUE(drv.write_command(jcmd, 1'000'000ULL));

  playground_sdk::RobotCommandPacket cpkt{};
  ASSERT_EQ(sim_rx.recv_from(&cpkt, sizeof(cpkt)), static_cast<ssize_t>(sizeof(cpkt)));
  EXPECT_EQ(cpkt.magic, playground_sdk::kProtocolMagic);
  EXPECT_NEAR(cpkt.q_target[0], 0.44, 1e-9);

  // Verify monotonic tx_seq_ across POSITION -> HOLD -> HOLD -> POSITION (never rewinds to 1).
  jcmd.mode = teleop::hal::ControlMode::HOLD;
  ASSERT_TRUE(drv.write_command(jcmd, 2'000'000ULL));
  playground_sdk::RobotCommandPacket hold1{};
  ASSERT_EQ(sim_rx.recv_from(&hold1, sizeof(hold1)), static_cast<ssize_t>(sizeof(hold1)));
  EXPECT_GT(hold1.seq_num, cpkt.seq_num);

  ASSERT_TRUE(drv.write_command(jcmd, 3'000'000ULL));
  playground_sdk::RobotCommandPacket hold2{};
  ASSERT_EQ(sim_rx.recv_from(&hold2, sizeof(hold2)), static_cast<ssize_t>(sizeof(hold2)));
  EXPECT_GT(hold2.seq_num, hold1.seq_num);

  // Verify bridge restart recovery: after state timeout, seq_num=1 is accepted again.
  EXPECT_FALSE(drv.read_state(js, 1'000'000'000ULL));
  EXPECT_EQ(js.status, teleop::hal::RobotStatus::DISCONNECTED);

  spkt.seq_num = 1U;
  spkt.q[0] = 0.55;
  ASSERT_TRUE(sim_tx.send_to(driver_state_addr, &spkt, sizeof(spkt)));
  ASSERT_TRUE(drv.read_state(js, 1'010'000'000ULL));
  EXPECT_EQ(js.status, teleop::hal::RobotStatus::ACTIVE);
  EXPECT_NEAR(js.q[0], 0.55, 1e-9);
}
#endif

TEST(SmootherTest, CriticallyDampedSmootherDirectAndSyncState)
{
  const auto prof = teleop::hal::make_generic_six_dof_profile();
  teleop::control::CriticallyDampedSmoother<teleop::hal::kMaxJoints> cd(0.002);
  cd.set_limits(prof.limits);

  std::array<double, teleop::hal::kMaxJoints> q0{0.0, 0.25, -0.35, 0.0, 0.55, 0.0, 0.0};
  std::array<double, teleop::hal::kMaxJoints> q_tgt{0.35, 0.40, -0.10, 0.15, 0.30, 0.40, 0.0};
  cd.reset(q0);

  teleop::control::SmootherOutput out{};
  for (int i = 0; i < 600; ++i) {
    out = cd.step_position(q_tgt);
    for (std::size_t j = 0U; j < 6U; ++j) {
      EXPECT_LE(std::abs(out.dq[j]), prof.limits.dq_max[j] + 1e-6);
    }
  }
  EXPECT_NEAR(out.q[0], q_tgt[0], 0.01);

  std::array<double, teleop::hal::kMaxJoints> q_sync{0.1, 0.1, 0.1, 0.1, 0.1, 0.1, 0.0};
  std::array<double, teleop::hal::kMaxJoints> dq_sync{};
  std::array<double, teleop::hal::kMaxJoints> ddq_sync{};
  cd.sync_state(q_sync, dq_sync, ddq_sync);
  const auto after_sync = cd.step_position(q_sync);
  EXPECT_NEAR(after_sync.q[0], 0.1, 1e-6);
}

TEST(TransportTest, WanChaosEmitterDelayBlackoutAndLoss)
{
  teleop::transport::UdpSocket rx;
  ASSERT_TRUE(rx.bind_ipv4("127.0.0.1", 19010U));
  teleop::transport::UdpSocket tx;
  ASSERT_TRUE(tx.open_nonblocking());
  sockaddr_in dest{};
  ASSERT_TRUE(teleop::transport::make_ipv4_endpoint("127.0.0.1", 19010U, dest));

  teleop::transport::WanChaosConfig cfg{};
  cfg.enabled = true;
  cfg.base_delay_ms = 20.0;
  cfg.jitter_ms = 0.0;
  cfg.packet_loss_prob = 0.0;
  teleop::transport::WanChaosEmitter emitter(cfg);

  uint32_t payload = 0xDEADBEEFU;
  ASSERT_TRUE(emitter.enqueue(tx, dest, &payload, sizeof(payload), 1'000'000'000ULL));
  EXPECT_EQ(emitter.flush(rx, 1'010'000'000ULL), 0U);
  EXPECT_EQ(emitter.flush(tx, 1'025'000'000ULL), 1U);

  uint32_t received = 0U;
  ASSERT_EQ(rx.recv_from(&received, sizeof(received)), static_cast<ssize_t>(sizeof(received)));
  EXPECT_EQ(received, payload);

  // Blackout drops packets while active.
  emitter.trigger_blackout(2'000'000'000ULL, 100'000'000ULL);
  EXPECT_TRUE(emitter.in_blackout(2'050'000'000ULL));
  ASSERT_TRUE(emitter.enqueue(tx, dest, &payload, sizeof(payload), 2'050'000'000ULL));
  EXPECT_EQ(emitter.dropped_count(), 1U);
}
