// DedupFIFO — 去重先进先出队列
// 同一 TYPE 只保留最新帧（先删旧再入新）
// 所有任务按入队顺序 FIFO 发送
#pragma once

#include <cstddef>
#include <cstdint>
#include <cstring>
#include <atomic>
#include "utility/immovable.hpp"

namespace usb {

struct FrameSlot {
    uint8_t type;
    uint8_t port;
    uint8_t data[64];
    uint32_t len;   // data length
};

template <size_t Size>
class DedupFIFO : utility::Immovable {
    static_assert((Size & (Size - 1)) == 0, "Size must be power of 2");

    static constexpr size_t EMPTY = 0xFF; // slot marker for empty

    struct Slot {
        uint8_t type;
        uint8_t port;
        uint8_t data[64];
        uint8_t data_len;
        bool occupied;
    };

public:
    constexpr DedupFIFO() {
        for (auto& s : slots_) s.occupied = false;
        head_.store(0, std::memory_order_relaxed);
        tail_.store(0, std::memory_order_relaxed);
    }

    // Push: dedup + append to tail
    bool push(const FrameSlot& frame) {
        // Step 1: scan from tail backwards, delete old frame with same type
        size_t t = tail_.load(std::memory_order_relaxed);
        size_t h = head_.load(std::memory_order_acquire);

        // Find and remove duplicate type
        for (size_t i = t; i != h; i++) {
            auto& slot = slots_[i & Mask];
            if (slot.occupied && slot.type == frame.type) {
                slot.occupied = false; // mark deleted (lazy skip)
            }
        }

        // Step 2: try to insert at head
        size_t new_h = h + 1;
        if (new_h - t > Size) return false; // full

        // Check if current head slot is free (skipped deleted slots)
        while (true) {
            size_t cur_h = h;
            auto& slot = slots_[cur_h & Mask];
            if (!slot.occupied) {
                slot.type = frame.type;
                slot.port = frame.port;
                slot.data_len = static_cast<uint8_t>(frame.len);
                if (frame.len > 0 && frame.len <= 64)
                    std::memcpy(slot.data, frame.data, frame.len);
                slot.occupied = true;
                head_.store(h + 1, std::memory_order_release);
                return true;
            }
            h++;
            if (h - t >= Size) return false; // full after skip
        }
    }

    // Pop: return next non-deleted frame from tail
    bool pop(FrameSlot& out) {
        size_t t = tail_.load(std::memory_order_relaxed);
        size_t h = head_.load(std::memory_order_acquire);

        // Skip deleted/empty slots
        while (t < h) {
            auto& slot = slots_[t & Mask];
            if (slot.occupied) {
                out.type = slot.type;
                out.port = slot.port;
                out.len  = slot.data_len;
                if (slot.data_len > 0)
                    std::memcpy(out.data, slot.data, slot.data_len);
                slot.occupied = false;
                tail_.store(t + 1, std::memory_order_release);
                return true;
            }
            t++;
        }
        tail_.store(t, std::memory_order_release);
        return false;
    }

private:
    static constexpr size_t Mask = Size - 1;
    Slot slots_[Size];
    std::atomic<size_t> head_{0}, tail_{0};
};

} // namespace usb
