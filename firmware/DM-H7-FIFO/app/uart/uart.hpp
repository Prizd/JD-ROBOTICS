#pragma once

#include <cstdint>
#include "main.h"
#include "utility/lazy.hpp"

namespace app {

enum class UartDuplex : uint8_t { FULL = 0, HALF = 1, };

struct UartConfig {
    uint32_t   baudrate  = 115200;
    uint8_t    data_bits = 8;
    uint8_t    parity    = 0;
    uint8_t    stop_bits = 1;
    UartDuplex duplex    = UartDuplex::FULL;
};

class Uart {
public:
    void init();
    void process() {}           // 不用轮询
    void check_timeout();       // 主循环调用, 检测接收超时
    bool on_rx_byte(uint8_t byte);  // ISR
    bool send_data(const uint8_t* data, uint16_t size);
    bool reconfigure(const UartConfig& cfg);
    bool is_ok() const { return started_; }
    uint8_t port() const { return uart_port_; }

private:
    UART_HandleTypeDef huart_;
    UartConfig config_;
    uint8_t uart_port_ = 0;
    bool started_ = false;

    uint8_t rx_buf_[128];
    uint16_t rx_idx_ = 0;
    uint32_t last_rx_tick_ = 0;
    uint8_t rx_byte_ = 0;  // IT 接收用
};

} // namespace app

namespace uart {

inline utility::Lazy<app::Uart> uart1;
inline utility::Lazy<app::Uart> uart2;
inline utility::Lazy<app::Uart> uart3;
inline utility::Lazy<app::Uart> uart4;
inline utility::Lazy<app::Uart> uart5;

} // namespace uart
