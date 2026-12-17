#include <gtest/gtest.h>

#include <atomic>
#include <cstdint>
#include <thread>

#include "transport/spsc_ring_buffer.hpp"

using teleop::transport::SpscRingBuffer;

TEST(SpscRingBufferTest, FifoWrapAroundAndFullEmpty)
{
  SpscRingBuffer<uint64_t, 8U> ring;
  EXPECT_TRUE(ring.empty());
  EXPECT_EQ(ring.capacity(), 7U);

  for (uint64_t i = 1U; i <= 7U; ++i) {
    EXPECT_TRUE(ring.try_push(i));
  }
  EXPECT_FALSE(ring.try_push(8U));  // Full

  uint64_t val = 0U;
  for (uint64_t i = 1U; i <= 4U; ++i) {
    EXPECT_TRUE(ring.try_pop(val));
    EXPECT_EQ(val, i);
  }

  for (uint64_t i = 10U; i <= 13U; ++i) {
    EXPECT_TRUE(ring.try_push(i));
  }
  EXPECT_FALSE(ring.try_push(14U));

  const uint64_t expected[] = {5U, 6U, 7U, 10U, 11U, 12U, 13U};
  for (uint64_t exp : expected) {
    EXPECT_TRUE(ring.try_pop(val));
    EXPECT_EQ(val, exp);
  }
  EXPECT_TRUE(ring.empty());
  EXPECT_FALSE(ring.try_pop(val));
}

TEST(SpscRingBufferTest, TryPopLatestDrainsToNewest)
{
  SpscRingBuffer<int, 16U> ring;
  for (int i = 1; i <= 10; ++i) {
    ASSERT_TRUE(ring.try_push(i));
  }
  int latest = -1;
  EXPECT_EQ(ring.try_pop_latest(latest), 10U);
  EXPECT_EQ(latest, 10);
  EXPECT_TRUE(ring.empty());
  EXPECT_EQ(ring.try_pop_latest(latest), 0U);
}

TEST(SpscRingBufferTest, ConcurrentSpscStress100k)
{
  SpscRingBuffer<uint64_t, 1024U> ring;
  constexpr uint64_t kCount = 100'000ULL;
  std::atomic<bool> producer_done{false};

  std::thread producer([&]() {
    for (uint64_t i = 1U; i <= kCount; ++i) {
      while (!ring.try_push(i)) {
        std::this_thread::yield();
      }
    }
    producer_done.store(true, std::memory_order_release);
  });

  uint64_t expected = 1U;
  uint64_t val = 0U;
  while (expected <= kCount) {
    if (ring.try_pop(val)) {
      ASSERT_EQ(val, expected);
      ++expected;
    } else if (producer_done.load(std::memory_order_acquire)) {
      ASSERT_TRUE(ring.try_pop(val));
      ASSERT_EQ(val, expected);
      ++expected;
    } else {
      std::this_thread::yield();
    }
  }

  producer.join();
  EXPECT_TRUE(ring.empty());
}
