#pragma once
#include <cstdint>
#include "app/usb/dedup_fifo.hpp"
struct UplinkWriter {
    static bool write_frame(uint8_t type, uint8_t port, const uint8_t* data, uint32_t len);
};
