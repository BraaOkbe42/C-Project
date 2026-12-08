#include <gtest/gtest.h>

#include <cstdint>
#include <memory>
#include <thread>

#include "ds/spsc_ring_buffer.hpp"

using ds::SpscRingBuffer;

TEST(SpscRingBuffer, FifoOrderAndFull) {
    SpscRingBuffer<int, 4> rb;
    EXPECT_TRUE(rb.empty());
    for (int i = 0; i < 4; ++i) {
        EXPECT_TRUE(rb.try_push(i));
    }
    EXPECT_FALSE(rb.try_push(99));  // full
    for (int i = 0; i < 4; ++i) {
        EXPECT_EQ(rb.try_pop(), i);
    }
    EXPECT_FALSE(rb.try_pop().has_value());
}

TEST(SpscRingBuffer, WrapsAround) {
    SpscRingBuffer<int, 4> rb;
    for (int i = 0; i < 1000; ++i) {
        ASSERT_TRUE(rb.try_push(i));
        ASSERT_EQ(rb.try_pop(), i);
    }
}

TEST(SpscRingBuffer, DestroysRemainingElements) {
    auto shared = std::make_shared<int>(1);
    {
        SpscRingBuffer<std::shared_ptr<int>, 8> rb;
        rb.try_push(shared);
        rb.try_push(shared);
        EXPECT_EQ(shared.use_count(), 3);
    }
    EXPECT_EQ(shared.use_count(), 1);
}

// One producer and one consumer exchange a million values; the consumer must
// see every value exactly once, in order. Run under ThreadSanitizer in CI.
TEST(SpscRingBuffer, ProducerConsumerStress) {
    constexpr std::uint64_t kCount = 1'000'000;
    SpscRingBuffer<std::uint64_t, 1024> rb;

    std::thread producer([&] {
        for (std::uint64_t i = 0; i < kCount; ++i) {
            while (!rb.try_push(i)) {
                std::this_thread::yield();
            }
        }
    });

    std::uint64_t expected = 0;
    std::uint64_t sum = 0;
    while (expected < kCount) {
        if (auto value = rb.try_pop()) {
            ASSERT_EQ(*value, expected);
            sum += *value;
            ++expected;
        } else {
            std::this_thread::yield();
        }
    }
    producer.join();
    EXPECT_EQ(sum, kCount * (kCount - 1) / 2);
}
