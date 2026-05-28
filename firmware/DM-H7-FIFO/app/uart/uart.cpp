/**
 * UART 模块 — 中断逐字节接收, 超时后上行
 * 端口: uart1=USART1, uart2=UART5, uart3=UART7, uart4=UART9, uart5=USART10
 */
#include "app/uart/uart.hpp"
#include "app/usb/uplink.hpp"
#include "app/usb/field.hpp"
#include "main.h"

extern UART_HandleTypeDef huart1;
extern UART_HandleTypeDef huart5;
extern UART_HandleTypeDef huart7;
extern UART_HandleTypeDef huart9;
extern UART_HandleTypeDef huart10;

namespace app {

static int g_uart_init_counter = 0;

void Uart::init() {
    switch (g_uart_init_counter) {
    case 0: huart_ = huart1;  uart_port_ = 1; break;
    case 1: huart_ = huart5;  uart_port_ = 2; break;
    case 2: huart_ = huart7;  uart_port_ = 3; break;
    case 3: huart_ = huart9;  uart_port_ = 4; break;
    case 4: huart_ = huart10; uart_port_ = 5; break;
    default: return;
    }
    g_uart_init_counter++;
    reconfigure(config_);
}

bool Uart::reconfigure(const UartConfig& cfg) {
    config_ = cfg;
    HAL_UART_AbortReceive(&huart_);

    huart_.Init.BaudRate    = cfg.baudrate;
    huart_.Init.WordLength  = (cfg.data_bits == 9) ? UART_WORDLENGTH_9B : UART_WORDLENGTH_8B;
    huart_.Init.StopBits    = (cfg.stop_bits == 2) ? UART_STOPBITS_2 : UART_STOPBITS_1;
    switch (cfg.parity) {
    case 1:  huart_.Init.Parity = UART_PARITY_ODD;  break;
    case 2:  huart_.Init.Parity = UART_PARITY_EVEN; break;
    default: huart_.Init.Parity = UART_PARITY_NONE; break;
    }
    huart_.Init.HwFlowCtl    = UART_HWCONTROL_NONE;
    huart_.Init.Mode         = UART_MODE_TX_RX;
    huart_.Init.OverSampling = UART_OVERSAMPLING_16;

    if (HAL_UART_Init(&huart_) != HAL_OK) return false;

    rx_idx_ = 0;
    last_rx_tick_ = 0;
    started_ = true;

    // 启动中断逐字节接收
    HAL_UART_Receive_IT(&huart_, &rx_byte_, 1);
    return true;
}

// 由 HAL_UART_RxCpltCallback 调用 (ISR)
bool Uart::on_rx_byte(uint8_t byte) {
    if (rx_idx_ < 128) {
        rx_buf_[rx_idx_++] = byte;
        last_rx_tick_ = HAL_GetTick();
    }
    // 重新启动接收
    HAL_UART_Receive_IT(&huart_, &rx_byte_, 1);
    return true;
}

// 主循环中检查超时
void Uart::check_timeout() {
    if (!started_ || rx_idx_ == 0) return;
    if (HAL_GetTick() - last_rx_tick_ > 10) {
        uint8_t buf[66];
        buf[0] = static_cast<uint8_t>(rx_idx_);
        std::memcpy(buf + 1, rx_buf_, rx_idx_);
        UplinkWriter::write_frame(static_cast<uint8_t>(field::Type::UART_DATA),
                                  uart_port_, buf, 1 + rx_idx_);
        rx_idx_ = 0;
    }
}

bool Uart::send_data(const uint8_t* data, uint16_t size) {
    if (!started_ || size == 0 || size > 64) return false;
    return HAL_UART_Transmit(&huart_, const_cast<uint8_t*>(data), size, 100) == HAL_OK;
}

} // namespace app

// ── UART 中断回调 ──
extern "C" void HAL_UART_RxCpltCallback(UART_HandleTypeDef* huart) {
    uint8_t byte = huart->Instance->RDR & 0xFF;
    if (huart->Instance == USART1)  { uart::uart1->on_rx_byte(byte); return; }
    if (huart->Instance == UART5)   { uart::uart2->on_rx_byte(byte); return; }
    if (huart->Instance == UART7)   { uart::uart3->on_rx_byte(byte); return; }
    if (huart->Instance == UART9)   { uart::uart4->on_rx_byte(byte); return; }
    if (huart->Instance == USART10) { uart::uart5->on_rx_byte(byte); return; }
}
