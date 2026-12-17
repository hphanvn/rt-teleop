#include <gtest/gtest.h>

#include <cstdint>

#include "safety/watchdog.hpp"

using teleop::safety::FaultReason;
using teleop::safety::Watchdog;
using teleop::safety::WatchdogConfig;
using teleop::safety::WatchdogState;

TEST(WatchdogTest, IdleActiveTimeoutFaultReclutchFlow)
{
  Watchdog wd(WatchdogConfig{250'000'000ULL});
  EXPECT_EQ(wd.state(), WatchdogState::IDLE);

  // Packet with clutch disengaged keeps state IDLE.
  EXPECT_TRUE(wd.on_packet(1U, false, false, 1'000'000'000ULL));
  EXPECT_EQ(wd.step(1'000'000'000ULL, true, true), WatchdogState::IDLE);

  // Engaging clutch transitions IDLE -> ACTIVE.
  EXPECT_TRUE(wd.on_packet(2U, true, false, 1'050'000'000ULL));
  EXPECT_EQ(wd.step(1'050'000'000ULL, true, true), WatchdogState::ACTIVE);

  // Stale/reordered sequence is rejected and does NOT refresh watchdog timer.
  EXPECT_FALSE(wd.on_packet(2U, true, false, 1'200'000'000ULL));
  EXPECT_FALSE(wd.on_packet(1U, true, false, 1'250'000'000ULL));
  EXPECT_EQ(wd.stale_packet_count(), 2U);

  // Exceeding 250 ms since seq=2 trips ACTIVE -> FAULT_STOP (LINK_TIMEOUT).
  EXPECT_EQ(wd.step(1'310'000'000ULL, false, true), WatchdogState::FAULT_STOP);
  EXPECT_EQ(wd.fault_reason(), FaultReason::LINK_TIMEOUT);

  // Stays in FAULT_STOP until robot has stopped.
  EXPECT_EQ(wd.step(1'320'000'000ULL, false, true), WatchdogState::FAULT_STOP);
  EXPECT_EQ(wd.step(1'330'000'000ULL, true, true), WatchdogState::REQUIRE_RECLUTCH);

  // Sending packets with clutch still engaged does NOT leave REQUIRE_RECLUTCH.
  EXPECT_TRUE(wd.on_packet(1U, true, false, 1'400'000'000ULL));
  EXPECT_EQ(wd.step(1'400'000'000ULL, true, true), WatchdogState::REQUIRE_RECLUTCH);

  // Releasing clutch clears REQUIRE_RECLUTCH -> IDLE, then re-engaging enters ACTIVE.
  EXPECT_TRUE(wd.on_packet(2U, false, false, 1'420'000'000ULL));
  EXPECT_EQ(wd.step(1'420'000'000ULL, true, true), WatchdogState::IDLE);
  EXPECT_TRUE(wd.on_packet(3U, true, false, 1'440'000'000ULL));
  EXPECT_EQ(wd.step(1'440'000'000ULL, true, true), WatchdogState::ACTIVE);
}

TEST(WatchdogTest, EstopAndHardwareFaultLatch)
{
  Watchdog wd;
  EXPECT_TRUE(wd.on_packet(1U, true, false, 100'000'000ULL));
  EXPECT_EQ(wd.step(100'000'000ULL, true, true), WatchdogState::ACTIVE);

  // Operator E-STOP immediately trips FAULT_STOP and stays latched while estop is active.
  EXPECT_TRUE(wd.on_packet(2U, true, true, 120'000'000ULL));
  EXPECT_EQ(wd.step(120'000'000ULL, true, true), WatchdogState::FAULT_STOP);
  EXPECT_EQ(wd.fault_reason(), FaultReason::OPERATOR_ESTOP);
  EXPECT_TRUE(wd.estop_latched());

  wd.clear_estop();
  EXPECT_EQ(wd.step(140'000'000ULL, true, true), WatchdogState::REQUIRE_RECLUTCH);
  wd.clear_reclutch();
  EXPECT_EQ(wd.state(), WatchdogState::IDLE);

  // Hardware fault also trips FAULT_STOP.
  EXPECT_EQ(wd.step(160'000'000ULL, true, false), WatchdogState::FAULT_STOP);
  EXPECT_EQ(wd.fault_reason(), FaultReason::HARDWARE_FAULT);
}
