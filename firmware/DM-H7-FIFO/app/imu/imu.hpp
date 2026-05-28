#pragma once

#include <cstdint>
#include "stm32h7xx_hal.h"

namespace app {

class Imu {
public:
    void init();                    // 初始化 BMI088（SPI2）
    void process();                 // 主循环处理
    bool is_ok() const { return initialized_; }
    
    bool get_accel_data(int16_t& x, int16_t& y, int16_t& z);
    bool get_gyro_data(int16_t& x, int16_t& y, int16_t& z);
    
private:
    bool spi_read(uint8_t reg, uint8_t* rx, uint16_t len);
    bool initialized_ = false;
};

} // namespace app
