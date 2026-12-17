#pragma once

#include <array>
#include <atomic>
#include <cstddef>
#include <type_traits>

namespace teleop::transport
{

inline constexpr std::size_t kCacheLineSize = 64U;

/// Wait-free, lock-free Single-Producer Single-Consumer (SPSC) ring buffer.
/// Cache-line alignment prevents false sharing between producer and consumer cores.
template<typename T, std::size_t Capacity>
class SpscRingBuffer
{
  static_assert(Capacity >= 2U && (Capacity & (Capacity - 1U)) == 0U,
    "Capacity must be a power of 2 >= 2");
  static_assert(std::is_trivially_copyable_v<T> || std::is_nothrow_copy_assignable_v<T>,
    "SpscRingBuffer element type must be nothrow copy-assignable for RT safety");

public:
  SpscRingBuffer() = default;
  SpscRingBuffer(const SpscRingBuffer &) = delete;
  SpscRingBuffer & operator=(const SpscRingBuffer &) = delete;

  /// Producer-only: push an item without blocking or allocating. Returns false if full.
  bool try_push(const T & item) noexcept
  {
    const std::size_t head = head_.load(std::memory_order_relaxed);
    const std::size_t next = (head + 1U) & kMask;
    if (next == cached_tail_) {
      cached_tail_ = tail_.load(std::memory_order_acquire);
      if (next == cached_tail_) {
        return false;
      }
    }
    buffer_[head] = item;
    head_.store(next, std::memory_order_release);
    return true;
  }

  /// Consumer-only: pop the oldest item without blocking or allocating. Returns false if empty.
  bool try_pop(T & item) noexcept
  {
    const std::size_t tail = tail_.load(std::memory_order_relaxed);
    if (tail == cached_head_) {
      cached_head_ = head_.load(std::memory_order_acquire);
      if (tail == cached_head_) {
        return false;
      }
    }
    item = buffer_[tail];
    tail_.store((tail + 1U) & kMask, std::memory_order_release);
    return true;
  }

  /// Consumer-only: drain all queued items and keep only the newest one.
  /// Returns the number of items popped (0 if empty).
  std::size_t try_pop_latest(T & latest_item) noexcept
  {
    std::size_t count = 0U;
    while (try_pop(latest_item)) {
      ++count;
    }
    return count;
  }

  [[nodiscard]] bool empty() const noexcept
  {
    return head_.load(std::memory_order_acquire) == tail_.load(std::memory_order_acquire);
  }

  [[nodiscard]] std::size_t size_approx() const noexcept
  {
    const std::size_t h = head_.load(std::memory_order_acquire);
    const std::size_t t = tail_.load(std::memory_order_acquire);
    return (h - t) & kMask;
  }

  [[nodiscard]] static constexpr std::size_t capacity() noexcept
  {
    return Capacity - 1U;
  }

private:
  static constexpr std::size_t kMask = Capacity - 1U;

  alignas(kCacheLineSize) std::atomic<std::size_t> head_{0U};
  std::size_t cached_tail_{0U};

  alignas(kCacheLineSize) std::atomic<std::size_t> tail_{0U};
  std::size_t cached_head_{0U};

  alignas(kCacheLineSize) std::array<T, Capacity> buffer_{};
};

}  // namespace teleop::transport
