#pragma once

#include <cstdint>
#include "stm32h7xx_hal_fdcan.h"
#include "utility/lazy.hpp"

namespace app {

class Can {
public:
    void init();
    void process() {}  // 不再需要轮询, 中断处理
    void on_rx_interrupt();   // ISR 中调用
    bool send_frame(uint32_t id, bool extended, const uint8_t* data, uint8_t dlc);
    bool reconfigure(uint32_t baudrate);
    bool is_ok() const { return started_; }
    uint8_t port() const { return can_port_; }

private:
    FDCAN_HandleTypeDef hfdcan_;
    uint8_t can_port_ = 0;
    bool started_ = false;
    uint32_t baudrate_ = 1000000;
};

} // namespace app

namespace can {

inline utility::Lazy<app::Can> can1;
inline utility::Lazy<app::Can> can2;
inline utility::Lazy<app::Can> can3;

} // namespace can
