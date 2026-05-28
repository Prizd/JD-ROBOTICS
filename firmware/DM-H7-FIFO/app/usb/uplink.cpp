// Uplink writer — dedup FIFO version
#include "app/usb/uplink.hpp"
#include "app/usb/cdc.hpp"
#include "app/usb/field.hpp"

extern volatile bool g_communication_active;

bool UplinkWriter::write_frame(uint8_t type, uint8_t port, const uint8_t* data, uint32_t len) {
    if (!g_communication_active) return false;

    usb::FrameSlot slot;
    slot.type = type;
    slot.port = port;
    slot.len  = len;
    if (data && len > 0 && len <= 64)
        std::memcpy(slot.data, data, len);

    return usb::cdc->get_tx_queue().push(slot);
}
