#pragma once

#include <cstdint>
#include <atomic>
#include "stm32h7xx_hal.h"
#include "utility/lazy.hpp"

namespace app {

enum class LedState : uint8_t {
    DISCONNECTED = 0,  // 未连接 — 红闪
    CONNECTED    = 1,  // 已连接 — 绿灯常亮
};

class Led {
public:
    void init();
    void update(uint32_t tick);

    void set_state(LedState s) { state_ = s; }
    bool is_connected() const { return state_ == LedState::CONNECTED; }

private:
    void set_rgb(uint8_t r, uint8_t g, uint8_t b);
    LedState state_ = LedState::DISCONNECTED;
    uint8_t max_light_ = 60;
};

} // namespace app

namespace led {
inline utility::Lazy<app::Led> led;
} // namespace led
