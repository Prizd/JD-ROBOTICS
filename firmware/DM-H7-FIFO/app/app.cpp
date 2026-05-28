/**
 * DM-H7 — JD Protocol v1.0 固件
 * 
 * CAN:  FDCAN1/2/3 (NORMAL, 中断接收→上行)
 * UART: USART1/UART5/UART7/UART9/USART10 (IDLE中断接收→上行)
 * GPIO: 轮询数字输入, 有变化→上行
 * LED:  未连接红闪, 连接绿常亮
 * 超时: 100ms 无下行 → 红闪 + 重发初始化配置
 */
#include <cstdint>
#include "main.h"
#include "app/led/led.hpp"
#include "app/gpio/gpio.hpp"
#include "app/can/can.hpp"
#include "app/uart/uart.hpp"
#include "app/imu/imu.hpp"
#include "app/usb/cdc.hpp"
#include "app/usb/uplink.hpp"

app::Gpio gpio;
app::Imu imu;

volatile bool g_communication_active = false;
volatile uint32_t g_last_comm_time = 0;

extern volatile bool g_has_reply;
extern volatile uint8_t g_reply_type, g_reply_port;
extern volatile uint32_t g_reply_len;
extern uint8_t g_reply_data[32];

// 从 protocol.cpp 导入
void protocol_check_timeout(uint32_t now_ms);
bool protocol_is_active();

extern "C" void AppEntry() {
    led::led.init();
    gpio.init();

    can::can1.init();
    can::can2.init();
    can::can3.init();

    // UART 暂时不初始化(排查问题)
    // uart::uart1.init();
    // uart::uart2.init();
    // uart::uart3.init();
    // uart::uart4.init();
    // uart::uart5.init();

    imu.init();
    usb::cdc.init();
    __asm volatile("cpsie i");

    while (1) {
        uint32_t now = HAL_GetTick();
        led::led->update(now);

        // ── 超时检测 (100ms) ──
        protocol_check_timeout(now);

        // ── Config reply ──
        if (g_has_reply) {
            g_has_reply = false;
            if (g_reply_type == 0x02) {
                uint8_t status[10] = {};
                status[0] = imu.is_ok()    ? 1 : 0;
                status[1] = can::can1->is_ok() ? 1 : 0;
                status[2] = can::can2->is_ok() ? 1 : 0;
                status[3] = can::can3->is_ok() ? 1 : 0;
                status[4] = uart::uart1->is_ok() ? 1 : 0;
                status[5] = uart::uart2->is_ok() ? 1 : 0;
                status[6] = uart::uart3->is_ok() ? 1 : 0;
                status[7] = uart::uart4->is_ok() ? 1 : 0;
                status[8] = led::led->is_connected() ? 1 : 0;
                status[9] = 0;
                UplinkWriter::write_frame(0x02, 0, status, 10);
            } else {
                UplinkWriter::write_frame(g_reply_type, g_reply_port,
                                          g_reply_data, g_reply_len);
            }
        }

        // ── 外设处理 ──
        if (g_communication_active) {
            gpio.process();   // 轮询 GPIO 输入
            imu.process();    // 轮询 IMU
        }
        // UART 超时检查 (通信活跃/不活跃都要, 保证数据不丢)
        uart::uart1->check_timeout();
        uart::uart2->check_timeout();
        uart::uart3->check_timeout();
        uart::uart4->check_timeout();
        uart::uart5->check_timeout();
        // CAN/UART 不再需要主循环 process (中断驱动)

        // ── USB TX ──
        usb::cdc->try_transmit();
    }
}
