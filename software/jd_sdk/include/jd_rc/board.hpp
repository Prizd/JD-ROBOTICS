// Board — JD Robotics device high-level API
// Can be used standalone (without ROS2) or inside a ROS2 node
#pragma once

#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>
#include "jd_rc/device.hpp"

namespace jd {

struct ImuData {
    double accel_x, accel_y, accel_z;  // m/s²
    double gyro_x, gyro_y, gyro_z;    // rad/s
    uint32_t timestamp_ms;
};

struct CanMsg {
    uint32_t id;
    bool is_extended;
    uint8_t can_port;  // 1 or 2 (which CAN received this)
    std::vector<uint8_t> data;
};

struct StatusInfo {
    bool imu_ok, can1_ok, can2_ok, can3_ok;
    bool uart1_ok, uart2_ok, dbus_ok, uart4_ok;
    bool led_green, error;
};

// ── Callback types for user ─────────────────────────────────
using ImuCallback    = std::function<void(const ImuData&)>;
using CanCallback    = std::function<void(const CanMsg&)>;
using UartCallback   = std::function<void(const std::vector<uint8_t>&)>;
using CbStatus       = std::function<void(const StatusInfo&)>;
using CbError        = std::function<void(uint8_t code, const std::string& msg)>;

// ── Board class ─────────────────────────────────────────────
class Board {
public:
    Board();
    ~Board();

    // —— Connection ——
    bool open(const std::string& device = "/dev/ttyACM0");
    void close();
    bool is_connected() const;

    // —— Control ——
    void reset();
    void estop();
    void request_status();
    std::string request_version();

    // —— Data send ——
    bool can_send(const CanMsg& msg);
    bool uart_send(uint8_t port, const uint8_t* data, size_t len);
    bool gpio_write(uint8_t pin, bool high);
    bool gpio_config(uint8_t pin, uint8_t mode, uint8_t pull = 0, uint8_t speed = 0);

    // —— Callbacks (set before open) ——
    void set_imu_callback(ImuCallback cb);
    void set_can_callback(CanCallback cb);
    void set_uart_callback(UartCallback cb);
    void set_status_callback(CbStatus cb);
    void set_error_callback(CbError cb);

private:
    void setup_callbacks();

    std::unique_ptr<Device> device_;
    std::string version_;

    // User callbacks
    ImuCallback    cb_imu_;
    CanCallback    cb_can_;
    UartCallback   cb_uart_;
    CbStatus cb_status_;
    CbError  cb_error_;
};

} // namespace jd
