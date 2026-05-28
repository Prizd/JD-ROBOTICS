// Lightweight lock-free ring buffer (single-producer, single-consumer)
// Replaces InterruptSafeBuffer with simpler queue semantics
#pragma once

#include <cstddef>
#include <atomic>
#include "utility/immovable.hpp"

namespace usb {

template <typename T, size_t Size>
class RingQueue : utility::Immovable {
    static_assert((Size & (Size - 1)) == 0, "Size must be power of 2");
    static constexpr size_t Mask = Size - 1;

public:
    constexpr RingQueue() {
        head_.store(0, std::memory_order_relaxed);
        tail_.store(0, std::memory_order_relaxed);
    }

    // Producer: push one item (ISR safe)
    bool push(const T& item) {
        size_t h = head_.load(std::memory_order_relaxed);
        size_t t = tail_.load(std::memory_order_acquire);
        if ((h - t) >= Size) return false; // full
        buf_[h & Mask] = item;
        head_.store(h + 1, std::memory_order_release);
        return true;
    }

    // Consumer: pop one item (main loop)
    bool pop(T& item) {
        size_t t = tail_.load(std::memory_order_relaxed);
        size_t h = head_.load(std::memory_order_acquire);
        if (t == h) return false; // empty
        item = buf_[t & Mask];
        tail_.store(t + 1, std::memory_order_release);
        return true;
    }

    bool empty() const {
        return tail_.load(std::memory_order_acquire) == head_.load(std::memory_order_acquire);
    }

    size_t count() const {
        size_t h = head_.load(std::memory_order_acquire);
        size_t t = tail_.load(std::memory_order_acquire);
        return h - t;
    }

private:
    T buf_[Size];
    std::atomic<size_t> head_{0}, tail_{0};
};

} // namespace usb
