// DM-H7-que — Queue-based USB CDC transport
// Uses DedupFIFO (same type auto-dedup, FIFO ordering)
#pragma once

#include <cstdint>
#include <cstring>
#include <atomic>

#include <usbd_cdc.h>
#include <usbd_def.h>

#include "app/usb/dedup_fifo.hpp"
#include "app/led/led.hpp"
#include "utility/assert.hpp"
#include "utility/lazy.hpp"

namespace usb {

extern "C" { extern USBD_HandleTypeDef hUsbDeviceHS; }

class Cdc : utility::Immovable {
public:
    using Lazy = utility::Lazy<Cdc>;
    static constexpr size_t QUEUE_SIZE = 32;

    Cdc() = default;
    void init();

    DedupFIFO<QUEUE_SIZE>& get_tx_queue() { return tx_queue_; }

    bool try_transmit() {
        FrameSlot slot;
        if (!tx_queue_.pop(slot)) return false;

        uint8_t buf[68];
        buf[0] = 0xAE; // SOF_UP
        buf[1] = slot.type;
        buf[2] = slot.port;
        if (slot.len > 0) std::memcpy(&buf[3], slot.data, slot.len);
        buf[3 + slot.len] = 0xAF; // EOF
        uint32_t total = 4 + slot.len;

        return USBD_CDC_SetTxBuffer(&hUsbDeviceHS, buf, total) == USBD_OK
            && USBD_CDC_TransmitPacket(&hUsbDeviceHS) == USBD_OK;
    }

    void process_frame(uint8_t type, uint8_t port, const uint8_t* data, uint32_t data_len);

    alignas(size_t) static constinit std::byte rx_buf_[64];

private:
    DedupFIFO<QUEUE_SIZE> tx_queue_{};
};

inline constinit Cdc::Lazy cdc;

} // namespace usb
