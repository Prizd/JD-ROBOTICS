/**
 * GPIO + ADC 模块
 * 轮询数字输入, 有变化即上行
 */
#include "app/gpio/gpio.hpp"
#include "app/usb/uplink.hpp"
#include "app/usb/field.hpp"
#include "main.h"

namespace app {

static constexpr GPIO_TypeDef* PORT_MAP[] = {GPIOA, GPIOB, GPIOC, GPIOD, GPIOE, GPIOF, GPIOG, nullptr};

void Gpio::init() {
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOD_CLK_ENABLE();
    __HAL_RCC_GPIOE_CLK_ENABLE();
    __HAL_RCC_GPIOF_CLK_ENABLE();
    __HAL_RCC_GPIOG_CLK_ENABLE();
}

GPIO_TypeDef* Gpio::lookup_port(unsigned idx) {
    if (idx >= sizeof(PORT_MAP) / sizeof(PORT_MAP[0])) return nullptr;
    return PORT_MAP[idx];
}

void Gpio::process() {
    // 轮询所有已配置的输入引脚, 有变化即上行
    for (unsigned i = 0; i < MAX_PINS; i++) {
        auto& cfg = configs_[i];
        if (!cfg.is_configured || !cfg.port) continue;
        if (cfg.mode != 0) continue; // 只轮询输入模式

        uint8_t val = (HAL_GPIO_ReadPin(cfg.port, cfg.pin_mask) == GPIO_PIN_SET) ? 1 : 0;
        if (val != cfg.last_value) {
            cfg.last_value = val;
            uint8_t buf[1] = {val};
            UplinkWriter::write_frame(static_cast<uint8_t>(field::Type::GPIO_DIN_L),
                                      static_cast<uint8_t>(i), buf, 1);
        }
    }
}

bool Gpio::configure(unsigned port_idx, uint16_t pin, uint8_t mode, uint8_t pull, uint8_t speed) {
    auto* port = lookup_port(port_idx);
    if (!port || pin > 15) return false;

    GPIO_InitTypeDef g = {};
    g.Pin = (uint16_t)(1 << pin);

    switch (mode) {
    case 0:  g.Mode = GPIO_MODE_INPUT;           break;
    case 1:  g.Mode = GPIO_MODE_OUTPUT_PP;       break;
    case 2:  g.Mode = GPIO_MODE_OUTPUT_OD;       break;
    case 3:  g.Mode = GPIO_MODE_AF_PP;           break;
    case 4:  g.Mode = GPIO_MODE_ANALOG;          break;
    default: return false;
    }

    switch (pull) {
    case 0: g.Pull = GPIO_NOPULL;   break;
    case 1: g.Pull = GPIO_PULLUP;   break;
    case 2: g.Pull = GPIO_PULLDOWN; break;
    default: return false;
    }

    switch (speed) {
    case 0: g.Speed = GPIO_SPEED_FREQ_LOW;       break;
    case 1: g.Speed = GPIO_SPEED_FREQ_MEDIUM;    break;
    case 2: g.Speed = GPIO_SPEED_FREQ_HIGH;      break;
    case 3: g.Speed = GPIO_SPEED_FREQ_VERY_HIGH; break;
    default: return false;
    }

    HAL_GPIO_Init(port, &g);

    // 保存配置, 最多 16 个引脚
    for (unsigned i = 0; i < MAX_PINS; i++) {
        if (!configs_[i].is_configured) {
            configs_[i].port = port;
            configs_[i].pin_mask = (uint16_t)(1 << pin);
            configs_[i].mode = mode;
            configs_[i].is_configured = true;
            configs_[i].last_value = (mode == 0)
                ? ((HAL_GPIO_ReadPin(port, g.Pin) == GPIO_PIN_SET) ? 1 : 0)
                : 0xFF;
            break;
        }
    }

    return true;
}

bool Gpio::set_output(uint8_t port_id, bool high) {
    if (port_id >= MAX_PINS) return false;
    auto& cfg = configs_[port_id];
    if (!cfg.is_configured || !cfg.port) return false;
    HAL_GPIO_WritePin(cfg.port, cfg.pin_mask, high ? GPIO_PIN_SET : GPIO_PIN_RESET);
    return true;
}

uint8_t Gpio::read_digital(uint8_t port_id) {
    if (port_id >= MAX_PINS) return 0;
    auto& cfg = configs_[port_id];
    if (!cfg.is_configured || !cfg.port) return 0;
    return (HAL_GPIO_ReadPin(cfg.port, cfg.pin_mask) == GPIO_PIN_SET) ? 1 : 0;
}

} // namespace app
