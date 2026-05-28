// Protocol dispatcher — JD Protocol v1.0
//
// 初始化帧 (TYPE=0x05, INIT): 上位机下发, 包含 CAN/UART/GPIO 配置
//   格式: SOF + 0x05 + 0x00 + CONFIG_DATA + EOF
//   CONFIG_DATA: 多段 [PERIPH_TYPE(1B) + PORT(1B) + LEN(1B) + DATA(LEN)]...
//   PERIPH_TYPE: 0x20=CAN, 0x30=UART, 0x80=GPIO
//   CAN:   0x20 + PORT + 4 + BAUDRATE(4B)
//   UART:  0x30 + PORT + 5 + BAUDRATE(4B) + FORMAT(1B)
//   GPIO:  0x80 + PORT + 3 + MODE(1B) + PULL(1B) + SPEED(1B)
//
// 超时重发: 100ms 无下行 → 红灯闪烁, 重新发送保存的配置到外设
#include "cdc.hpp"
#include "app/usb/field.hpp"
#include "app/usb/uplink.hpp"
#include "app/led/led.hpp"
#include "app/gpio/gpio.hpp"
#include "app/can/can.hpp"
#include "app/uart/uart.hpp"
#include <cstring>

using app::LedState;

// ── Reply state (set in ISR, consumed in main loop) ────────
volatile bool g_has_reply = false;
volatile uint8_t g_reply_type, g_reply_port;
volatile uint32_t g_reply_len;
uint8_t g_reply_data[32];

extern volatile bool g_communication_active;
extern volatile uint32_t g_last_comm_time;
extern app::Gpio gpio;

// 保存的初始化配置 (用于超时后重发)
struct SavedConfig {
    uint8_t data[128];
    uint32_t len = 0;
    bool has_init = false;
};
static SavedConfig g_saved_init;

// ── Helpers ──────────────────────────────────────────────────
static app::Can*  get_can(uint8_t port);
static app::Uart* get_uart(uint8_t port);
static void apply_init_config(const uint8_t* data, uint32_t len);
static void resend_init_config();

// ── Error ────────────────────────────────────────────────────
static void report_error(uint8_t errcode, uint8_t port) {
    uint8_t d = errcode;
    UplinkWriter::write_frame(static_cast<uint8_t>(field::Type::ERROR), port, &d, 1);
}

// ── CAN lookup ───────────────────────────────────────────────
static app::Can* get_can(uint8_t port) {
    switch (port) {
    case 1: return can::can1.get();
    case 2: return can::can2.get();
    case 3: return can::can3.get();
    default: return can::can1.get();
    }
}

// ── UART lookup ──────────────────────────────────────────────
static app::Uart* get_uart(uint8_t port) {
    switch (port) {
    case 1: return uart::uart1.get();
    case 2: return uart::uart2.get();
    case 3: return uart::uart3.get();
    case 4: return uart::uart4.get();
    case 5: return uart::uart5.get();
    default: return uart::uart1.get();
    }
}

// ── 应用单条配置 ─────────────────────────────────────────────
static void apply_one_config(uint8_t ptype, uint8_t port, const uint8_t* d, uint8_t dlen) {
    switch (ptype) {
    case 0x20: // CAN: BAUDRATE(4B)
        if (dlen >= 4) {
            uint32_t baud; std::memcpy(&baud, d, 4);
            get_can(port)->reconfigure(baud);
        }
        break;
    case 0x30: // UART: BAUDRATE(4B) + FORMAT(1B)
        if (dlen >= 5) {
            uint32_t baud; std::memcpy(&baud, d, 4);
            uint8_t fmt = d[4];
            app::UartConfig cfg;
            cfg.baudrate  = baud;
            cfg.data_bits = ((fmt & 0x03) == 3) ? 9 : 8;
            cfg.parity    = (fmt >> 2) & 0x03;
            cfg.stop_bits = (fmt & 0x10) ? 2 : 1;
            cfg.duplex    = (fmt & 0x20) ? app::UartDuplex::HALF : app::UartDuplex::FULL;
            get_uart(port)->reconfigure(cfg);
        }
        break;
    case 0x80: // GPIO: MODE(1B) + FREQ(1B) + PULL(1B)
        if (dlen >= 3) {
            gpio.configure(port >> 4, 1 << (port & 0xF), d[0], d[1], d[2]);
        }
        break;
    }
}

// ── 应用完整初始化配置 ───────────────────────────────────────
static void apply_init_config(const uint8_t* data, uint32_t len) {
    uint32_t pos = 0;
    while (pos + 3 <= len) {
        uint8_t ptype = data[pos];
        uint8_t port  = data[pos + 1];
        uint8_t dlen  = data[pos + 2];
        if (pos + 3 + dlen > len) break;
        apply_one_config(ptype, port, data + pos + 3, dlen);
        pos += 3 + dlen;
    }
}

// ── 超时后重发配置到外设 ─────────────────────────────────────
static void resend_init_config() {
    if (!g_saved_init.has_init) return;
    apply_init_config(g_saved_init.data, g_saved_init.len);
}

// ── Main dispatcher ──────────────────────────────────────────
void usb::Cdc::process_frame(uint8_t type, uint8_t port, const uint8_t* data, uint32_t data_len) {
    g_communication_active = true;
    g_last_comm_time = HAL_GetTick();
    led::led->set_state(LedState::CONNECTED);

    auto set_reply = [](uint8_t t, uint8_t p, const uint8_t* d, uint32_t l) {
        g_reply_type = t;
        g_reply_port = p;
        g_reply_len = l;
        if (d && l > 0 && l <= 32) std::memcpy(g_reply_data, d, l);
        g_has_reply = true;
    };

    switch (type) {
    // ── 控制帧 ──────────────────────────────────────────────
    case 0x00: break; // HEARTBEAT

    case 0x01: // RESET
        g_communication_active = false;
        led::led->set_state(LedState::DISCONNECTED);
        break;

    case 0x02: // STATUS
        set_reply(0x02, 0, nullptr, 0);
        break;

    case 0x03: // VERSION
        {
            const char* ver = "JD-v1.0.0";
            set_reply(0x03, 0, reinterpret_cast<const uint8_t*>(ver), 8);
        }
        break;

    case 0x05: // INIT 初始化帧
        // 保存并立即应用
        if (data_len <= sizeof(g_saved_init.data)) {
            std::memcpy(g_saved_init.data, data, data_len);
            g_saved_init.len = data_len;
            g_saved_init.has_init = true;
            apply_init_config(data, data_len);
        }
        // 回复确认
        set_reply(0x05, 0, reinterpret_cast<const uint8_t*>("OK"), 2);
        break;

    case 0x0F: // ESTOP
        g_communication_active = false;
        led::led->set_state(LedState::DISCONNECTED);
        break;

    // ── CAN 数据帧 ───────────────────────────────────────────
    case 0x20: case 0x21:
        if (data_len >= 5) {
            uint32_t id; std::memcpy(&id, data, 4);
            uint8_t dlc = data[4];
            if (dlc > 8) dlc = 8;
            if (data_len < 5 + dlc) { report_error(0x03, type); break; }
            auto* c = get_can(port);
            if (!c->is_ok()) { report_error(0x04, type); break; }
            c->send_frame(id, type == 0x21, data + 5, dlc);
        } else {
            report_error(0x03, type);
        }
        break;

    // ── UART 数据帧 ─────────────────────────────────────────
    case 0x30:
        if (data_len >= 1) {
            uint8_t len = data[0];
            if (len == 0 || len > 64 || data_len < 1 + len) {
                report_error(0x03, type); break;
            }
            auto* u = get_uart(port);
            if (!u->is_ok()) { report_error(0x04, type); break; }
            u->send_data(data + 1, len);
        }
        break;

    // ── GPIO ─────────────────────────────────────────────────
    case 0x44: // GPIO_DOUT
        if (data_len >= 1) gpio.set_output(port, data[0] != 0);
        break;

    // ── 配置帧 ───────────────────────────────────────────────
    case 0x80: // GPIO_CFG
        apply_one_config(0x80, port, data, data_len);
        set_reply(0x80, port, data, data_len);
        break;

    case 0x81: // UART_CFG
        apply_one_config(0x30, port, data, data_len);
        set_reply(0x81, port, data, data_len);
        break;

    case 0x82: // CAN_CFG
        apply_one_config(0x20, port, data, data_len);
        set_reply(0x82, port, data, data_len);
        break;

    default:
        report_error(0x01, type);
        break;
    }
}

// 导出超时重置函数, 供 app.cpp 调用
bool protocol_is_active() { return g_communication_active; }

void protocol_check_timeout(uint32_t now_ms) {
    if (!g_communication_active) return;

    // 100ms 无下行 → 超时
    if (now_ms - g_last_comm_time > 100) {
        g_communication_active = false;
        led::led->set_state(LedState::DISCONNECTED);
        // 重发配置
        resend_init_config();
    }
}
