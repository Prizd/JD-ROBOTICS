// JD Protocol v1.0 — Type codes & frame constants
// Shared between host SDK and firmware
#pragma once

#include <cstdint>

namespace jd {

// ── Frame markers ────────────────────────────────────────────
constexpr uint8_t SOF_DOWN  = 0x81;  // Host → Device
constexpr uint8_t SOF_UP    = 0xAE;  // Device → Host
constexpr uint8_t EOF_BYTE  = 0xAF;

// ── TYPE codes (bit6:0, bit7=config flag) ────────────────────
enum class Type : uint8_t {
    // Control
    HEARTBEAT   = 0x00,
    RESET       = 0x01,
    STATUS      = 0x02,
    VERSION     = 0x03,
    ERROR       = 0x04,
    ESTOP       = 0x0F,

    // IMU
    IMU_ACC     = 0x10,
    IMU_GYRO    = 0x11,
    IMU_TEMP    = 0x12,

    // CAN
    CAN_STD     = 0x20,
    CAN_EXT     = 0x21,

    // UART
    UART_DATA   = 0x30,

    // GPIO / ADC
    GPIO_DIN_L  = 0x40,
    GPIO_DIN_H  = 0x41,
    GPIO_ADC    = 0x42,
    GPIO_DOUT   = 0x44,
    GPIO_PWM    = 0x45,

    // Config (bit7=1)
    GPIO_CFG    = 0x80,
    UART_CFG    = 0x81,
    CAN_CFG     = 0x82,
};

inline bool is_config(Type t) { return (static_cast<uint8_t>(t) & 0x80) != 0; }

// ── Frame layout ─────────────────────────────────────────────
struct __attribute__((packed)) FrameHeader {
    uint8_t sof;
    uint8_t type;
    uint8_t port;
};

constexpr uint8_t MAX_DATA_LEN = 128;
constexpr uint8_t FRAME_OVERHEAD = 4; // SOF+TYPE+PORT+EOF

// ── Status flags ─────────────────────────────────────────────
enum class StatusBit : uint8_t {
    IMU_OK      = 0,
    CAN1_OK     = 1,
    CAN2_OK     = 2,
    CAN3_OK     = 3,
    UART1_OK    = 4,
    UART2_OK    = 5,
    DBUS_OK     = 6,
    UART4_OK    = 7,
    LED_GREEN   = 8,
    ERROR       = 9,
};

// ── Error codes ──────────────────────────────────────────────
enum class ErrorCode : uint8_t {
    UNKNOWN_TYPE    = 0x01,
    INVALID_PARAM   = 0x02,
    BUFFER_OVERFLOW = 0x03,
    PERIPH_TIMEOUT  = 0x04,
};

} // namespace jd
