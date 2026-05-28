// JD Protocol — Device Interface
#pragma once

#include <atomic>
#include <cstdint>
#include <chrono>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "jd_rc/protocol.hpp"
#include "jd_rc/usb_transport.hpp"

namespace jd {

// ── Data structures ─────────────────────────────────────────

struct ImuAccel {
    int16_t x, y, z;
    uint32_t timestamp_ms;
};

struct ImuGyro {
    int16_t x, y, z;
    uint32_t timestamp_ms;
};

struct CanFrame {
    uint32_t id;
    bool is_extended;
    uint8_t can_port;  // 1 or 2
    std::vector<uint8_t> data;
    uint32_t timestamp_ms;
};

struct UartData {
    uint8_t port;
    std::vector<uint8_t> data;
    uint32_t timestamp_ms;
};

struct DeviceStatus {
    bool imu_ok : 1, can1_ok : 1, can2_ok : 1, can3_ok : 1;
    bool uart1_ok : 1, uart2_ok : 1, dbus_ok : 1, uart4_ok : 1;
    bool led_green : 1, error : 1;
    uint32_t timestamp_ms;
};

// ── Callback types ──────────────────────────────────────────

using ImuAccelCallback   = std::function<void(const ImuAccel&)>;
using ImuGyroCallback    = std::function<void(const ImuGyro&)>;
using CanFrameCallback   = std::function<void(const CanFrame&)>;
using UartDataCallback   = std::function<void(const UartData&)>;
using StatusCallback     = std::function<void(const DeviceStatus&)>;
using ErrorCallback      = std::function<void(uint8_t code)>;

// ── Device class ────────────────────────────────────────────

class Device {
public:
    static constexpr int HEARTBEAT_INTERVAL_MS = 150;
    static constexpr int HEARTBEAT_TIMEOUT_MS  = 500; // host-side guard

    Device();
    ~Device();

    bool init(const std::string& device = "/dev/ttyACM0");
    void shutdown();
    bool is_connected() const { return connected_; }

    // Control commands
    void reset();
    void estop();
    void request_status();
    void request_version();

    // Data sending
    bool send_can_frame(uint32_t id, bool extended, const uint8_t* data, uint8_t dlc, uint8_t can_port = 0);
    bool send_uart_data(uint8_t uart_port, const uint8_t* data, uint8_t len);
    bool set_gpio_output(uint8_t port, bool high);
    bool config_gpio(uint8_t port, uint8_t mode, uint8_t pull, uint8_t speed);

    // Callback registration
    void on_imu_accel(ImuAccelCallback cb) { cb_imu_accel_ = std::move(cb); }
    void on_imu_gyro(ImuGyroCallback cb)   { cb_imu_gyro_ = std::move(cb); }
    void on_can_frame(CanFrameCallback cb)  { cb_can_ = std::move(cb); }
    void on_uart_data(UartDataCallback cb)  { cb_uart_ = std::move(cb); }
    void on_status(StatusCallback cb)       { cb_status_ = std::move(cb); }
    void on_error(ErrorCallback cb)         { cb_error_ = std::move(cb); }

private:
    void on_frame(const uint8_t* data, size_t len);
    void dispatch_frame(Type type, uint8_t port, const uint8_t* data, size_t len);
    void parse_imu_accel(const uint8_t* data, size_t len);
    void parse_imu_gyro(const uint8_t* data, size_t len);
    void parse_can_frame(const uint8_t* data, size_t len, bool ext, uint8_t port = 0);
    void parse_uart_data(const uint8_t* data, size_t len);
    void parse_status(const uint8_t* data, size_t len);
    void parse_error(const uint8_t* data, size_t len);
    void heartbeat_loop();

    UsbTransport transport_;
    std::atomic<bool> connected_{false};
    std::atomic<bool> running_{false};
    std::thread heartbeat_thread_;
    uint32_t last_hb_ms_ = 0;

    // Callbacks
    ImuAccelCallback cb_imu_accel_;
    ImuGyroCallback  cb_imu_gyro_;
    CanFrameCallback cb_can_;
    UartDataCallback cb_uart_;
    StatusCallback   cb_status_;
    ErrorCallback    cb_error_;
};

} // namespace jd
