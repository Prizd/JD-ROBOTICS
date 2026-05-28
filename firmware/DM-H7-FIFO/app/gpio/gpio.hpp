#pragma once

#include <cstdint>
#include <array>
#include "stm32h7xx_hal.h"

namespace app {

struct PinConfig {
    GPIO_TypeDef* port = nullptr;
    uint16_t pin_mask = 0;
    uint8_t mode = 0;
    uint8_t last_value = 0xFF; // 0xFF = 未初始化
    bool is_configured = false;
};

class Gpio {
    static constexpr unsigned MAX_PINS = 16;

public:
    void init();
    void process();          // 轮询输入, 有变化即上行

    bool configure(unsigned port_idx, uint16_t pin, uint8_t mode, uint8_t pull, uint8_t speed);
    bool set_output(uint8_t port_id, bool high);
    uint8_t read_digital(uint8_t port_id);
    bool is_configured(uint8_t port_id) const {
        return port_id < MAX_PINS && configs_[port_id].is_configured;
    }

private:
    GPIO_TypeDef* lookup_port(unsigned idx);
    std::array<PinConfig, MAX_PINS> configs_{};
};

} // namespace app
