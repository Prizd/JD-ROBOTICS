// JD Protocol — Device (frame encoding/decoding)
#include "jd_rc/device.hpp"
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstring>

namespace jd {

static uint32_t now_ms() {
    using namespace std::chrono;
    return static_cast<uint32_t>(
        duration_cast<milliseconds>(steady_clock::now().time_since_epoch()).count());
}

// ── Helpers ────────────────────────────────────────────────

static bool is_valid_type(uint8_t t) {
    // Valid JD Protocol TYPEs
    return (t <= 0x04) || (t == 0x0F)
        || (t >= 0x10 && t <= 0x13)  // IMU
        || (t >= 0x20 && t <= 0x21)  // CAN
        || (t == 0x30)                // UART
        || (t >= 0x40 && t <= 0x45)  // GPIO
        || (t >= 0x80 && t <= 0x82); // Config
}

// ── Helper: build & send a frame ───────────────────────────

static std::vector<uint8_t> build_frame(Type type, uint8_t port,
                                         const uint8_t* data, size_t len) {
    std::vector<uint8_t> f;
    f.reserve(FRAME_OVERHEAD + len);
    f.push_back(SOF_DOWN);
    f.push_back(static_cast<uint8_t>(type));
    f.push_back(port);
    if (data && len) f.insert(f.end(), data, data + len);
    f.push_back(EOF_BYTE);
    return f;
}

// ── Construction ───────────────────────────────────────────

Device::Device() = default;

Device::~Device() { shutdown(); }

bool Device::init(const std::string& device) {
    if (!transport_.open(device)) return false;

    transport_.set_frame_callback([this](const uint8_t* data, size_t len) {
        on_frame(data, len);
    });

    connected_ = true;
    running_ = true;
    heartbeat_thread_ = std::thread(&Device::heartbeat_loop, this);
    return true;
}

void Device::shutdown() {
    running_ = false;
    if (heartbeat_thread_.joinable()) heartbeat_thread_.join();
    connected_ = false;
    transport_.close();
}

// ── Heartbeat ──────────────────────────────────────────────

void Device::heartbeat_loop() {
    while (running_) {
        auto f = build_frame(Type::HEARTBEAT, 0x00, nullptr, 0);
        transport_.send(f.data(), f.size());
        last_hb_ms_ = now_ms();

        std::this_thread::sleep_for(std::chrono::milliseconds(HEARTBEAT_INTERVAL_MS));
    }
}

// ── Control commands ───────────────────────────────────────

void Device::reset() {
    auto f = build_frame(Type::RESET, 0x00, nullptr, 0);
    transport_.send(f.data(), f.size());
}

void Device::estop() {
    auto f = build_frame(Type::ESTOP, 0x00, nullptr, 0);
    transport_.send(f.data(), f.size());
}

void Device::request_status() {
    auto f = build_frame(Type::STATUS, 0x00, nullptr, 0);
    transport_.send(f.data(), f.size());
}

void Device::request_version() {
    auto f = build_frame(Type::VERSION, 0x00, nullptr, 0);
    transport_.send(f.data(), f.size());
}

// ── Data senders ───────────────────────────────────────────

bool Device::send_can_frame(uint32_t id, bool extended, const uint8_t* data, uint8_t dlc, uint8_t can_port) {
    if (dlc > 8) return false;
    uint8_t buf[13];
    memcpy(buf, &id, 4);
    buf[4] = dlc;
    memcpy(buf + 5, data, dlc);
    // can_port: 0/1=CAN1, 2=CAN2, 3=CAN3
    uint8_t port = (can_port == 0) ? 0 : can_port;
    auto f = build_frame(extended ? Type::CAN_EXT : Type::CAN_STD, port, buf, 5 + dlc);
    return transport_.send(f.data(), f.size());
}

bool Device::send_uart_data(uint8_t uart_port, const uint8_t* data, uint8_t len) {
    if (len > 63) return false;
    uint8_t buf[65];
    buf[0] = len;
    memcpy(buf + 1, data, len);
    auto f = build_frame(Type::UART_DATA, uart_port, buf, 1 + len);
    return transport_.send(f.data(), f.size());
}

bool Device::set_gpio_output(uint8_t port, bool high) {
    uint8_t d = high ? 1 : 0;
    auto f = build_frame(Type::GPIO_DOUT, port, &d, 1);
    return transport_.send(f.data(), f.size());
}

bool Device::config_gpio(uint8_t port, uint8_t mode, uint8_t pull, uint8_t speed) {
    uint8_t d[] = {mode, pull, speed};
    auto f = build_frame(Type::GPIO_CFG, port, d, 3);
    return transport_.send(f.data(), f.size());
}

// ── Frame parsing (uplink) ─────────────────────────────────

void Device::on_frame(const uint8_t* data, size_t len) {
    // JD Protocol batch format:
    //   First frame in USB batch: SOF TYPE PORT DATA EOF
    //   Consecutive frames:       TYPE PORT DATA EOF (no SOF)
    size_t pos = 0;
    bool need_sof = true;

    while (pos + 4 <= len) {
        if (need_sof) {
            while (pos < len && data[pos] != SOF_UP) pos++;
            if (pos >= len) return;
            pos++; // skip SOF
            need_sof = false;
        }

        if (pos + 3 > len) return;
        uint8_t type_byte = data[pos];
        uint8_t port      = data[pos + 1];

        if (!is_valid_type(type_byte)) {
            pos++; need_sof = true; continue;
        }

        // Find EOF
        size_t data_start = pos + 2;
        size_t eof_pos = data_start;
        while (eof_pos < len && data[eof_pos] != EOF_BYTE) eof_pos++;
        if (eof_pos >= len) return;

        dispatch_frame(static_cast<Type>(type_byte), port,
                       data + data_start, eof_pos - data_start);

        // Next frame immediately after EOF
        pos = eof_pos + 1;
    }
}

void Device::dispatch_frame(Type type, uint8_t port, const uint8_t* payload, size_t len) {
    (void)port;
    switch (type) {
    case Type::IMU_ACC:
        parse_imu_accel(payload, len);
        break;
    case Type::IMU_GYRO:
        parse_imu_gyro(payload, len);
        break;
    case Type::CAN_STD:
        parse_can_frame(payload, len, false, port);
        break;
    case Type::CAN_EXT:
        parse_can_frame(payload, len, true, port);
        break;
    case Type::UART_DATA:
        parse_uart_data(payload, len);
        break;
    case Type::STATUS:
        parse_status(payload, len);
        break;
    case Type::ERROR:
        parse_error(payload, len);
        break;
    case Type::VERSION:
        printf("[JD] Firmware version: ");
        for (size_t i = 0; i < len; i++) printf("%c", payload[i]);
        printf("\n");
        break;
    case Type::GPIO_CFG:
        printf("[JD] GPIO_CFG reply: port=%d mode=%d\n", port, len>0?payload[0]:0);
        break;
    case Type::UART_CFG:
        printf("[JD] UART_CFG reply: port=%d\n", port);
        break;
    case Type::CAN_CFG:
        printf("[JD] CAN_CFG reply: port=%d\n", port);
        break;
    default:
        break;
    }
}

void Device::parse_imu_accel(const uint8_t* data, size_t len) {
    if (len < 6) return;
    ImuAccel a;
    a.x = (int16_t)(data[0] | (data[1] << 8));
    a.y = (int16_t)(data[2] | (data[3] << 8));
    a.z = (int16_t)(data[4] | (data[5] << 8));
    a.timestamp_ms = now_ms();
    if (cb_imu_accel_) cb_imu_accel_(a);
}

void Device::parse_imu_gyro(const uint8_t* data, size_t len) {
    if (len < 6) return;
    ImuGyro g;
    g.x = (int16_t)(data[0] | (data[1] << 8));
    g.y = (int16_t)(data[2] | (data[3] << 8));
    g.z = (int16_t)(data[4] | (data[5] << 8));
    g.timestamp_ms = now_ms();
    if (cb_imu_gyro_) cb_imu_gyro_(g);
}

void Device::parse_can_frame(const uint8_t* data, size_t len, bool ext, uint8_t port) {
    if (len < 5) return;
    CanFrame cf;
    memcpy(&cf.id, data, 4);
    cf.is_extended = ext;
    cf.can_port = port;  // from frame PORT field
    uint8_t dlc = std::min<uint8_t>(data[4], 8);
    cf.data.assign(data + 5, data + 5 + dlc);
    cf.timestamp_ms = now_ms();
    if (cb_can_) cb_can_(cf);
}

void Device::parse_uart_data(const uint8_t* data, size_t len) {
    // 上行: LEN(1B) + DATA(LEN), 下行也是同样格式
    if (len < 1) return;
    UartData ud;
    ud.port = 0; // port 通过 dispatch_frame 传入, 但 UART callback 不带 port, 暂时从 data 首字节后推断
    uint8_t dlen = std::min<uint8_t>(data[0], static_cast<uint8_t>(len - 1));
    ud.data.assign(data + 1, data + 1 + dlen);
    ud.timestamp_ms = now_ms();
    if (cb_uart_) cb_uart_(ud);
}

void Device::parse_status(const uint8_t* data, size_t len) {
    if (len < 10) return;
    DeviceStatus s{};
    s.imu_ok    = data[0] & 0x01;
    s.can1_ok   = data[1] & 0x01;
    s.can2_ok   = data[2] & 0x01;
    s.can3_ok   = data[3] & 0x01;
    s.uart1_ok  = data[4] & 0x01;
    s.uart2_ok  = data[5] & 0x01;
    s.dbus_ok   = data[6] & 0x01;
    s.uart4_ok  = data[7] & 0x01;
    s.led_green = data[8] & 0x01;
    s.error     = data[9] & 0x01;
    s.timestamp_ms = now_ms();
    if (cb_status_) cb_status_(s);
}

void Device::parse_error(const uint8_t* data, size_t len) {
    if (len < 1) return;
    uint8_t code = data[0];
    static int err_count = 0;
    if (++err_count <= 3) {
        fprintf(stderr, "[JD] Device error: 0x%02X (suppressing further)\n", code);
    }
    if (cb_error_) cb_error_(code);
}

} // namespace jd
