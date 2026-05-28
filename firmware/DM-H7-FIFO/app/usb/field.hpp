#pragma once

#include <cstdint>

namespace field {

// JD Protocol v1.0 TYPE codes (bit6:0)
enum class Type : uint8_t {
    // Control frames
    HEARTBEAT  = 0x00,
    RESET      = 0x01,
    STATUS     = 0x02,
    VERSION    = 0x03,
    ERROR      = 0x04,
    ESTOP      = 0x0F,

    // IMU frames
    IMU_ACC    = 0x10,
    IMU_GYRO   = 0x11,
    IMU_TEMP   = 0x12,

    // CAN frames
    CAN_STD    = 0x20,
    CAN_EXT    = 0x21,

    // UART frames
    UART_DATA  = 0x30,

    // GPIO/ADC frames
    GPIO_DIN_L = 0x40,
    GPIO_DIN_H = 0x41,
    GPIO_ADC   = 0x42,
    GPIO_DOUT  = 0x44,
    GPIO_PWM   = 0x45,

    // Config frames (bit7=1)
    GPIO_CFG   = 0x80,
    UART_CFG   = 0x81,
    CAN_CFG    = 0x82,
};

constexpr bool is_config(Type t) { return (static_cast<uint8_t>(t) & 0x80) != 0; }

// Frame layout
constexpr uint8_t SOF_DOWN = 0x81;
constexpr uint8_t SOF_UP   = 0xAE;
constexpr uint8_t EOF_BYTE = 0xAF;

} // namespace field
