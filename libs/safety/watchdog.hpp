#pragma once

#include <cstdint>

namespace teleop::safety
{

enum class WatchdogState : uint8_t
{
  IDLE = 0,
  ACTIVE = 1,
  FAULT_STOP = 2,
  REQUIRE_RECLUTCH = 3,
};

enum class FaultReason : uint8_t
{
  NONE = 0,
  LINK_TIMEOUT = 1,
  OPERATOR_ESTOP = 2,
  HARDWARE_FAULT = 3,
};

struct WatchdogConfig
{
  uint64_t timeout_ns{250'000'000ULL};  // 250 ms
};

/// Deterministic safety state machine for teleoperation over lossy WAN links:
/// IDLE -> ACTIVE -> FAULT_STOP -> REQUIRE_RECLUTCH -> IDLE -> ACTIVE.
/// Never auto-resumes ACTIVE after a fault until the robot has stopped and the
/// operator explicitly releases and re-engages the clutch.
class Watchdog
{
public:
  explicit Watchdog(const WatchdogConfig & cfg = WatchdogConfig{}) noexcept : cfg_(cfg) {}

  void set_config(const WatchdogConfig & cfg) noexcept { cfg_ = cfg; }
  void reset_sequence() noexcept { has_seq_ = false; }

  /// Ingest an operator command packet. Rejects stale/out-of-order sequence numbers.
  bool on_packet(uint32_t seq, bool clutch_engaged, bool estop, uint64_t now_ns) noexcept
  {
    if (has_seq_ && static_cast<int32_t>(seq - last_seq_) <= 0) {
      ++stale_packet_count_;
      return false;
    }

    has_seq_ = true;
    last_seq_ = seq;
    last_valid_packet_ns_ = now_ns;
    cmd_clutch_ = clutch_engaged;
    has_fresh_packet_ = true;

    if (estop) {
      trigger_estop();
    }
    return true;
  }

  /// Advance the watchdog state machine on each control tick.
  WatchdogState step(uint64_t now_ns, bool robot_stopped, bool hardware_ok) noexcept
  {
    if (!hardware_ok) {
      trip_fault(FaultReason::HARDWARE_FAULT);
    }
    if (estop_latched_) {
      trip_fault(FaultReason::OPERATOR_ESTOP);
    }

    switch (state_) {
      case WatchdogState::IDLE:
        if (has_fresh_packet_ && cmd_clutch_ && !estop_latched_ && hardware_ok) {
          state_ = WatchdogState::ACTIVE;
          fault_reason_ = FaultReason::NONE;
        }
        break;

      case WatchdogState::ACTIVE:
        if (now_ns >= last_valid_packet_ns_ &&
          (now_ns - last_valid_packet_ns_) > cfg_.timeout_ns)
        {
          trip_fault(FaultReason::LINK_TIMEOUT);
        } else if (!cmd_clutch_) {
          state_ = WatchdogState::IDLE;
        }
        break;

      case WatchdogState::FAULT_STOP:
        if (robot_stopped && !estop_latched_ && hardware_ok) {
          state_ = WatchdogState::REQUIRE_RECLUTCH;
        }
        break;

      case WatchdogState::REQUIRE_RECLUTCH:
        if (has_fresh_packet_ && !cmd_clutch_) {
          state_ = WatchdogState::IDLE;
          fault_reason_ = FaultReason::NONE;
        }
        break;
    }

    has_fresh_packet_ = false;
    return state_;
  }

  void trigger_estop() noexcept
  {
    estop_latched_ = true;
    trip_fault(FaultReason::OPERATOR_ESTOP);
  }

  void clear_estop() noexcept { estop_latched_ = false; }

  void report_hardware_fault() noexcept { trip_fault(FaultReason::HARDWARE_FAULT); }

  void clear_reclutch() noexcept
  {
    if (state_ == WatchdogState::REQUIRE_RECLUTCH && !estop_latched_) {
      state_ = WatchdogState::IDLE;
      fault_reason_ = FaultReason::NONE;
    }
  }

  [[nodiscard]] WatchdogState state() const noexcept { return state_; }
  [[nodiscard]] FaultReason fault_reason() const noexcept { return fault_reason_; }
  [[nodiscard]] uint32_t last_seq() const noexcept { return last_seq_; }
  [[nodiscard]] uint64_t stale_packet_count() const noexcept { return stale_packet_count_; }
  [[nodiscard]] bool estop_latched() const noexcept { return estop_latched_; }

private:
  void trip_fault(FaultReason reason) noexcept
  {
    if (state_ != WatchdogState::FAULT_STOP) {
      state_ = WatchdogState::FAULT_STOP;
    }
    fault_reason_ = reason;
    // Allow a reconnecting operator session to start from a fresh sequence if link timed out.
    if (reason == FaultReason::LINK_TIMEOUT) {
      has_seq_ = false;
    }
  }

  WatchdogConfig cfg_{};
  WatchdogState state_{WatchdogState::IDLE};
  FaultReason fault_reason_{FaultReason::NONE};

  bool has_seq_{false};
  bool has_fresh_packet_{false};
  bool cmd_clutch_{false};
  bool estop_latched_{false};
  uint32_t last_seq_{0U};
  uint64_t last_valid_packet_ns_{0U};
  uint64_t stale_packet_count_{0U};
};

}  // namespace teleop::safety
