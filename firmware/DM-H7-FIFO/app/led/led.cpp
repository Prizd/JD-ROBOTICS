#include "app/led/led.hpp"
#include "main.h"

extern SPI_HandleTypeDef hspi6;

namespace app {

void Led::init() {}

void Led::update(uint32_t tick) {
    if (state_ == LedState::CONNECTED) {
        set_rgb(0, max_light_, 0); // 绿常亮
    } else {
        // 红闪 (~2Hz: bit9 周期 ~512ms)
        if (tick >> 9 & 0x01)
            set_rgb(max_light_, 0, 0);
        else
            set_rgb(0, 0, 0);
    }
}

void Led::set_rgb(uint8_t r, uint8_t g, uint8_t b) {
    static uint32_t last_color = 0xFFFFFFFF;
    uint32_t color = (r << 16) | (g << 8) | b;
    if (color == last_color) return;
    last_color = color;

    uint8_t txbuf[124] = {0};
    const uint8_t HI = 0xF0, LO = 0xC0;
    for (int i = 0; i < 8; i++) {
        txbuf[7-i]  = (((g >> i) & 0x01) ? HI : LO) >> 1;
        txbuf[15-i] = (((r >> i) & 0x01) ? HI : LO) >> 1;
        txbuf[23-i] = (((b >> i) & 0x01) ? HI : LO) >> 1;
    }
    hspi6.Instance->CFG2 |= 0x41020000;
    HAL_SPI_Transmit(&hspi6, txbuf, 124, 100);
}

} // namespace app
