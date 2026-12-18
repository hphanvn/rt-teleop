#pragma once

#include <atomic>
#include <cmath>
#include <cstdint>
#include <type_traits>

#include "hal/arm_interface.hpp"

namespace teleop::hal
{

/// Wait-free, zero-allocation, C++20 race-free triple buffer for latest-value
/// exchange between a callback-driven vendor SDK RT thread and RtControlLoop.
template<typename T>
class TripleBuffer
{
  static_assert(std::is_trivially_copyable_v<T>, "TripleBuffer requires trivially copyable T");

public:
  TripleBuffer() noexcept = default;

  TripleBuffer(const TripleBuffer &) = delete;
  TripleBuffer & operator=(const TripleBuffer &) = delete;

  /// Publish a new value from the single producer thread (wait-free).
  void publish(const T & value) noexcept
  {
    slots_[write_idx_] = value;
    const uint8_t prev = middle_.exchange(
      static_cast<uint8_t>(write_idx_ | kDirtyBit), std::memory_order_acq_rel);
    write_idx_ = static_cast<uint8_t>(prev & kIdxMask);
  }

  /// Consume the latest published value on the single consumer thread (wait-free).
  /// Returns true if a newer value was available since the previous consume().
  bool consume(T & out_value) noexcept
  {
    const uint8_t mid = middle_.load(std::memory_order_acquire);
    if ((mid & kDirtyBit) != 0U) {
      const uint8_t prev = middle_.exchange(read_idx_, std::memory_order_acq_rel);
      read_idx_ = static_cast<uint8_t>(prev & kIdxMask);
      has_value_ = true;
    }
    if (!has_value_) {
      return false;
    }
    out_value = slots_[read_idx_];
    return true;
  }

  void reset() noexcept
  {
    write_idx_ = 0U;
    read_idx_ = 2U;
    has_value_ = false;
    middle_.store(1U, std::memory_order_release);
  }

private:
  static constexpr uint8_t kDirtyBit = 0x80U;
  static constexpr uint8_t kIdxMask = 0x03U;

  alignas(64) T slots_[3]{};
  alignas(64) std::atomic<uint8_t> middle_{1U};
  alignas(64) uint8_t write_idx_{0U};
  alignas(64) uint8_t read_idx_{2U};
  bool has_value_{false};
};

/// Lock-free bridge connecting callback-owned vendor SDKs (e.g. libfranka robot.control(),
/// KUKA FRI callbacks, or vendor background IO threads) to hal::ArmInterface.
class CallbackArmBridge
{
public:
  explicit CallbackArmBridge(uint64_t state_timeout_ns = 500'000'000ULL) noexcept
  : state_timeout_ns_(state_timeout_ns)
  {
  }

  void set_state_timeout_ns(uint64_t timeout_ns) noexcept { state_timeout_ns_ = timeout_ns; }

  void reset() noexcept
  {
    state_buf_.reset();
    cmd_buf_.reset();
    has_state_ = false;
    last_state_rx_ns_ = 0U;
    last_cmd_tx_ns_.store(0U, std::memory_order_relaxed);
    cached_state_ = JointState{};
    cached_state_.status = RobotStatus::INITIALIZING;
    cached_cmd_ = JointCommand{};
  }

  /// Called by the vendor SDK thread on each servo tick to publish robot state.
  void publish_state_from_sdk(const JointState & state) noexcept
  {
    state_buf_.publish(state);
  }

  /// Called by the vendor SDK thread to read the latest teleop command.
  /// Returns false (and sets HOLD) if no command arrived within `cmd_timeout_ns`.
  bool read_command_from_sdk(
    JointCommand & out_cmd,
    uint64_t now_ns,
    uint64_t cmd_timeout_ns = 250'000'000ULL) noexcept
  {
    JointCommand latest{};
    if (cmd_buf_.consume(latest)) {
      cached_cmd_ = latest;
    }
    const uint64_t last_tx = last_cmd_tx_ns_.load(std::memory_order_acquire);
    if (last_tx == 0U || (now_ns > last_tx && (now_ns - last_tx) > cmd_timeout_ns)) {
      out_cmd = cached_cmd_;
      out_cmd.mode = ControlMode::HOLD;
      out_cmd.dq_target.fill(0.0);
      out_cmd.tau_target.fill(0.0);
      return false;
    }
    out_cmd = cached_cmd_;
    return true;
  }

  /// Called by ArmInterface::read_state() on the RtControlLoop thread.
  bool read_state(JointState & out_state, uint64_t now_ns) noexcept
  {
    JointState latest{};
    const bool updated = state_buf_.consume(latest);
    if (updated) {
      bool finite_ok = true;
      const std::size_t n = std::clamp<std::size_t>(latest.dof, 1U, kMaxJoints);
      for (std::size_t i = 0U; i < n; ++i) {
        if (!std::isfinite(latest.q[i]) || !std::isfinite(latest.dq[i]) ||
          !std::isfinite(latest.tau[i]))
        {
          finite_ok = false;
          break;
        }
      }
      if (finite_ok) {
        cached_state_ = latest;
        has_state_ = true;
        last_state_rx_ns_ = now_ns;
      } else {
        cached_state_.status = RobotStatus::FAULT;
      }
    } else if (has_state_ && now_ns >= last_state_rx_ns_ &&
      (now_ns - last_state_rx_ns_) > state_timeout_ns_)
    {
      cached_state_.status = RobotStatus::DISCONNECTED;
    }
    out_state = cached_state_;
    return has_state_ && cached_state_.status != RobotStatus::DISCONNECTED;
  }

  /// Called by ArmInterface::write_command() on the RtControlLoop thread.
  bool write_command(const JointCommand & cmd, uint64_t now_ns) noexcept
  {
    cmd_buf_.publish(cmd);
    last_cmd_tx_ns_.store(now_ns, std::memory_order_release);
    return true;
  }

private:
  uint64_t state_timeout_ns_{500'000'000ULL};
  TripleBuffer<JointState> state_buf_{};
  TripleBuffer<JointCommand> cmd_buf_{};

  bool has_state_{false};
  uint64_t last_state_rx_ns_{0U};
  JointState cached_state_{[]() {
    JointState init{};
    init.status = RobotStatus::INITIALIZING;
    return init;
  }()};

  std::atomic<uint64_t> last_cmd_tx_ns_{0U};
  JointCommand cached_cmd_{};
};

}  // namespace teleop::hal
