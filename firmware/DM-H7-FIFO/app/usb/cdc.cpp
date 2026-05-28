// DM-H7-que — USB CDC receive callback
#include "app/usb/field.hpp"
#include "cdc.hpp"

namespace usb {

void Cdc::init() {
    USBD_CDC_SetRxBuffer(&usb::hUsbDeviceHS, reinterpret_cast<uint8_t*>(rx_buf_));
    USBD_CDC_ReceivePacket(&usb::hUsbDeviceHS);
}

} // namespace usb

int8_t hal_cdc_init_callback() {
    using namespace usb;
    USBD_CDC_SetRxBuffer(&usb::hUsbDeviceHS, reinterpret_cast<uint8_t*>(usb::Cdc::rx_buf_));
    USBD_CDC_ReceivePacket(&usb::hUsbDeviceHS);
    return USBD_OK;
}

int8_t hal_cdc_deinit_callback() { return USBD_OK; }

int8_t hal_cdc_control_callback(uint8_t cmd, uint8_t* buf, uint16_t len) {
    (void)cmd; (void)buf; (void)len; return USBD_OK;
}

int8_t hal_cdc_receive_callback(uint8_t* buf, uint32_t* len) {
    if (*len < 4) goto resub;
    if (buf[0] != field::SOF_DOWN) goto resub;
    if (buf[*len - 1] != field::EOF_BYTE) goto resub;

    usb::cdc->process_frame(buf[1], buf[2], &buf[3], *len - 4);

resub:
    USBD_CDC_SetRxBuffer(&usb::hUsbDeviceHS, buf);
    USBD_CDC_ReceivePacket(&usb::hUsbDeviceHS);
    return USBD_OK;
}

int8_t hal_cdc_transmit_complete_callback(uint8_t* buf, uint32_t* len, uint8_t ep) {
    (void)buf; (void)len; (void)ep;
    // Auto-retrigger: try to send next queued frame
    usb::FrameSlot next;
    if (usb::cdc->get_tx_queue().pop(next)) {
        USBD_CDC_SetTxBuffer(&usb::hUsbDeviceHS, next.data, next.len);
        USBD_CDC_TransmitPacket(&usb::hUsbDeviceHS);
    }
    return USBD_OK;
}

extern "C" {
USBD_CDC_ItfTypeDef USBD_Interface_fops_HS = {
    hal_cdc_init_callback,
    hal_cdc_deinit_callback,
    hal_cdc_control_callback,
    hal_cdc_receive_callback,
    hal_cdc_transmit_complete_callback
};
}
