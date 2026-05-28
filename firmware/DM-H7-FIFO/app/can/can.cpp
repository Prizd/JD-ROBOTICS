/**
 * CAN 模块 — FDCAN 中断接收, 直接上行
 */
#include "app/can/can.hpp"
#include "app/usb/uplink.hpp"
#include "app/usb/field.hpp"
#include <cstring>

extern FDCAN_HandleTypeDef hfdcan1;
extern FDCAN_HandleTypeDef hfdcan2;
extern FDCAN_HandleTypeDef hfdcan3;

namespace app {

static int g_can_init_counter = 0;

void Can::init() {
    switch (g_can_init_counter) {
    case 0: hfdcan_ = hfdcan1; can_port_ = 1; break;
    case 1: hfdcan_ = hfdcan2; can_port_ = 2; break;
    case 2: hfdcan_ = hfdcan3; can_port_ = 3; break;
    default: return;
    }
    g_can_init_counter++;
    reconfigure(baudrate_);
}

bool Can::reconfigure(uint32_t baudrate) {
    (void)baudrate;
    hfdcan_.Init.Mode = FDCAN_MODE_NORMAL;
    if (HAL_FDCAN_Init(&hfdcan_) != HAL_OK) return false;
    HAL_FDCAN_ActivateNotification(&hfdcan_, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0);
    HAL_FDCAN_Start(&hfdcan_);
    started_ = true;
    return true;
}

// 中断接收 — 由 HAL_FDCAN_RxFifo0Callback 调用
void Can::on_rx_interrupt() {
    if (!started_) return;

    FDCAN_RxHeaderTypeDef rx_header;
    uint8_t rx_data[8];
    FDCAN_HandleTypeDef* h = &hfdcan_;

    while (HAL_FDCAN_GetRxFifoFillLevel(h, FDCAN_RX_FIFO0) > 0) {
        if (HAL_FDCAN_GetRxMessage(h, FDCAN_RX_FIFO0, &rx_header, rx_data) != HAL_OK)
            break;

        bool is_ext = (rx_header.IdType == FDCAN_EXTENDED_ID);
        uint8_t frame_type = static_cast<uint8_t>(
            is_ext ? field::Type::CAN_EXT : field::Type::CAN_STD);

        uint8_t dlc = static_cast<uint8_t>(rx_header.DataLength >> 16);
        if (dlc > 8) dlc = 8;

        // 上行: id(4B) + dlc(1B) + data(dlc)
        uint8_t buf[13];
        std::memcpy(buf, &rx_header.Identifier, 4);
        buf[4] = dlc;
        if (dlc > 0) std::memcpy(buf + 5, rx_data, dlc);

        UplinkWriter::write_frame(frame_type, can_port_, buf, 5 + dlc);
    }
}

bool Can::send_frame(uint32_t id, bool extended, const uint8_t* data, uint8_t dlc) {
    if (!started_ || dlc > 8) return false;

    FDCAN_TxHeaderTypeDef txh = {};
    txh.Identifier = id;
    txh.IdType = extended ? FDCAN_EXTENDED_ID : FDCAN_STANDARD_ID;
    txh.TxFrameType = FDCAN_DATA_FRAME;
    txh.DataLength = static_cast<uint32_t>(dlc) << 16;
    txh.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    txh.BitRateSwitch = FDCAN_BRS_OFF;
    txh.FDFormat = FDCAN_CLASSIC_CAN;
    txh.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    txh.MessageMarker = 0;

    return HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan_, &txh, const_cast<uint8_t*>(data)) == HAL_OK;
}

} // namespace app

// ── FDCAN 中断回调 ──────────────────────────────────────────
// HAL_FDCAN_ActivateNotification 已启用 FDCAN_IT_RX_FIFO0_NEW_MESSAGE
extern "C" void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef* hfdcan, uint32_t RxFifo0ITs) {
    (void)RxFifo0ITs;
    if (hfdcan->Instance == FDCAN1) {
        can::can1->on_rx_interrupt();
    } else if (hfdcan->Instance == FDCAN2) {
        can::can2->on_rx_interrupt();
    } else if (hfdcan->Instance == FDCAN3) {
        can::can3->on_rx_interrupt();
    }
}
