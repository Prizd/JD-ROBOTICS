// Board — JD Robotics device implementation
#include "jd_rc/board.hpp"
#include <cstring>

namespace jd {

static constexpr double ACC_SCALE  = 24.0 * 9.81 / 32768.0;
static constexpr double GYRO_SCALE = 2000.0 * 3.1415926535 / 180.0 / 32768.0;

Board::Board() : device_(std::make_unique<Device>()) {}

Board::~Board() { close(); }

bool Board::open(const std::string& device) {
    setup_callbacks();
    if (!device_->init(device)) return false;
    return true;
}

void Board::close() {
    if (device_) device_->shutdown();
}

bool Board::is_connected() const {
    return device_ && device_->is_connected();
}

// ── Control ─────────────────────────────────────────────────

void Board::reset()    { if (device_) device_->reset(); }
void Board::estop()    { if (device_) device_->estop(); }

void Board::request_status() {
    if (device_) device_->request_status();
}

std::string Board::request_version() {
    if (device_) device_->request_version();
    return version_;
}

// ── Data send ────────────────────────────────────────────────

bool Board::can_send(const CanMsg& msg) {
    if (!device_) return false;
    return device_->send_can_frame(msg.id, msg.is_extended,
        msg.data.data(), static_cast<uint8_t>(msg.data.size()), msg.can_port);
}

bool Board::uart_send(uint8_t port, const uint8_t* data, size_t len) {
    if (!device_ || len > 63) return false;
    return device_->send_uart_data(port, data, static_cast<uint8_t>(len));
}

bool Board::gpio_write(uint8_t pin, bool high) {
    if (!device_) return false;
    return device_->set_gpio_output(pin, high);
}

bool Board::gpio_config(uint8_t pin, uint8_t mode, uint8_t pull, uint8_t speed) {
    if (!device_) return false;
    return device_->config_gpio(pin, mode, pull, speed);
}

// ── Callbacks ────────────────────────────────────────────────

void Board::set_imu_callback(ImuCallback cb)     { cb_imu_ = std::move(cb); }
void Board::set_can_callback(CanCallback cb)     { cb_can_ = std::move(cb); }
void Board::set_uart_callback(UartCallback cb)   { cb_uart_ = std::move(cb); }
void Board::set_status_callback(CbStatus cb) { cb_status_ = std::move(cb); }
void Board::set_error_callback(CbError cb) { cb_error_ = std::move(cb); }

void Board::setup_callbacks() {
    device_->on_imu_accel([this](const ImuAccel& a) {
        if (!cb_imu_) return;
        ImuData d;
        d.accel_x = a.x * ACC_SCALE; d.accel_y = a.y * ACC_SCALE; d.accel_z = a.z * ACC_SCALE;
        d.gyro_x = 0; d.gyro_y = 0; d.gyro_z = 0;
        d.timestamp_ms = a.timestamp_ms;
        cb_imu_(d);
    });

    device_->on_imu_gyro([this](const ImuGyro& g) {
        if (!cb_imu_) return;
        ImuData d;
        d.gyro_x = g.x * GYRO_SCALE; d.gyro_y = g.y * GYRO_SCALE; d.gyro_z = g.z * GYRO_SCALE;
        d.accel_x = 0; d.accel_y = 0; d.accel_z = 0;
        d.timestamp_ms = g.timestamp_ms;
        cb_imu_(d);
    });

    device_->on_can_frame([this](const CanFrame& cf) {
        if (!cb_can_) return;
        CanMsg m;
        m.id = cf.id; m.is_extended = cf.is_extended;
        m.can_port = cf.can_port;
        m.data.assign(cf.data.begin(), cf.data.end());
        cb_can_(m);
    });

    device_->on_uart_data([this](const UartData& ud) {
        if (!cb_uart_) return;
        cb_uart_(ud.data);
    });

    device_->on_status([this](const DeviceStatus& s) {
        version_ = "1.0.0"; // TODO: fetch from device
        if (!cb_status_) return;
        StatusInfo si;
        si.imu_ok = s.imu_ok; si.can1_ok = s.can1_ok; si.can2_ok = s.can2_ok; si.can3_ok = s.can3_ok;
        si.uart1_ok = s.uart1_ok; si.uart2_ok = s.uart2_ok; si.dbus_ok = s.dbus_ok; si.uart4_ok = s.uart4_ok;
        si.led_green = s.led_green; si.error = s.error;
        cb_status_(si);
    });

    device_->on_error([this](uint8_t code) {
        if (!cb_error_) return;
        const char* msgs[] = {"Unknown","Invalid TYPE","Invalid PORT","Bad data","Periph uninit","","","Buffer ovf"};
        cb_error_(code, code < 8 ? msgs[code] : "Unknown");
    });
}

} // namespace jd
