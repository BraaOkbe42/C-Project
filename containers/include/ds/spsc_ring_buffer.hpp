#pragma once

#include <array>
#include <atomic>
#include <cstddef>
#include <memory>
#include <new>
#include <optional>
#include <type_traits>
#include <utility>

namespace ds {

// Lock-free single-producer / single-consumer ring buffer.
//
// One thread calls try_push, one thread calls try_pop; no locks are taken.
// head_ is written only by the consumer and tail_ only by the producer, and
// each sits on its own cache line so the two threads do not false-share.
// Capacity must be a power of two so wrap-around is a mask, and indices grow
// without bound (unsigned overflow is well defined), so full and empty are
// told apart without wasting a slot.
template <typename T, std::size_t Capacity>
class SpscRingBuffer {
    static_assert(Capacity >= 2 && (Capacity & (Capacity - 1)) == 0,
                  "Capacity must be a power of two");

public:
    SpscRingBuffer() = default;
    SpscRingBuffer(const SpscRingBuffer&) = delete;
    SpscRingBuffer& operator=(const SpscRingBuffer&) = delete;

    ~SpscRingBuffer() {
        while (try_pop()) {
        }
    }

    // Producer thread only.
    template <typename... Args>
    bool try_emplace(Args&&... args) {
        const std::size_t tail = tail_.load(std::memory_order_relaxed);
        if (tail - cached_head_ == Capacity) {
            // Looks full: refresh our view of the consumer's position.
            cached_head_ = head_.load(std::memory_order_acquire);
            if (tail - cached_head_ == Capacity) {
                return false;
            }
        }
        std::construct_at(slot(tail), std::forward<Args>(args)...);
        // Release: the element is fully built before the consumer can see it.
        tail_.store(tail + 1, std::memory_order_release);
        return true;
    }

    bool try_push(const T& value) { return try_emplace(value); }
    bool try_push(T&& value) { return try_emplace(std::move(value)); }

    // Consumer thread only.
    std::optional<T> try_pop() {
        const std::size_t head = head_.load(std::memory_order_relaxed);
        if (head == cached_tail_) {
            cached_tail_ = tail_.load(std::memory_order_acquire);
            if (head == cached_tail_) {
                return std::nullopt;
            }
        }
        T* element = slot(head);
        std::optional<T> result(std::move(*element));
        std::destroy_at(element);
        // Release: the slot is free before the producer may reuse it.
        head_.store(head + 1, std::memory_order_release);
        return result;
    }

    // Approximate when other threads are active.
    std::size_t size() const noexcept {
        return tail_.load(std::memory_order_acquire) - head_.load(std::memory_order_acquire);
    }
    bool empty() const noexcept { return size() == 0; }
    static constexpr std::size_t capacity() noexcept { return Capacity; }

private:
    static constexpr std::size_t kCacheLine = 64;

    T* slot(std::size_t index) noexcept {
        return std::launder(reinterpret_cast<T*>(storage_[index & (Capacity - 1)].bytes));
    }

    struct alignas(T) Cell {
        unsigned char bytes[sizeof(T)];
    };

    alignas(kCacheLine) std::atomic<std::size_t> head_{0};  // consumer writes
    std::size_t cached_tail_ = 0;                           // consumer's copy of tail_
    alignas(kCacheLine) std::atomic<std::size_t> tail_{0};  // producer writes
    std::size_t cached_head_ = 0;                           // producer's copy of head_
    alignas(kCacheLine) std::array<Cell, Capacity> storage_{};
};

}  // namespace ds
