/**
 * JD Board API 使用示例
 *
 * 编译: 已编译为 jd_rc_core 库的一部分
 * 运行: ./board_demo
 *
 * 展示 Board 类的所有接口用法
 */
#include <iostream>
#include <chrono>
#include <thread>
#include "jd_rc/board.hpp"

int main() {
    using namespace std::chrono_literals;

    // ── 1. 创建 Board ──
    jd::Board board;

    // ── 2. 设置回调 (在 open 之前) ──
    board.set_imu_callback([](const jd::ImuData& imu) {
        std::cout << "IMU: accel(" << imu.accel_x << ", " << imu.accel_y << ", " << imu.accel_z
                  << ") gyro(" << imu.gyro_x << ", " << imu.gyro_y << ", " << imu.gyro_z << ")\n";
    });

    board.set_can_callback([](const jd::CanMsg& msg) {
        std::cout << "CAN: id=0x" << std::hex << msg.id << std::dec
                  << " ext=" << msg.is_extended
                  << " data(" << msg.data.size() << "B)\n";
    });

    board.set_uart_callback([](const std::vector<uint8_t>& data) {
        std::cout << "UART: " << data.size() << " bytes\n";
    });

    board.set_status_callback([](const jd::StatusInfo& s) {
        std::cout << "STATUS: IMU=" << s.imu_ok << " CAN=" << s.can1_ok
                  << " LED=" << (s.led_green ? "GREEN" : "RED")
                  << " ERR=" << s.error << "\n";
    });

    board.set_error_callback([](uint8_t code, const std::string& msg) {
        std::cerr << "ERROR: 0x" << std::hex << (int)code << " " << msg << "\n";
    });

    // ── 3. 打开设备 ──
    if (!board.open("/dev/ttyACM0")) {
        std::cerr << "Failed to open device\n";
        return 1;
    }
    std::cout << "Board connected!\n";

    // ── 4. 主动查询 ──
    board.request_status();
    board.request_version();
    std::this_thread::sleep_for(500ms);

    // ── 5. 控制 GPIO ──
    board.gpio_config(0, 1);        // PA0 → 输出推挽
    board.gpio_write(0, true);      // PA0 HIGH
    std::this_thread::sleep_for(100ms);
    board.gpio_write(0, false);     // PA0 LOW

    // ── 6. 发送 CAN ──
    jd::CanMsg can_msg;
    can_msg.id = 0x123;
    can_msg.is_extended = false;
    can_msg.data = {0xAA, 0xBB, 0xCC, 0xDD};
    board.can_send(can_msg);

    // ── 7. 发送 UART ──
    uint8_t uart_data[] = {'H', 'e', 'l', 'l', 'o'};
    board.uart_send(0, uart_data, sizeof(uart_data));

    // ── 8. 急停 / 复位 ──
    board.estop();
    std::this_thread::sleep_for(500ms);
    board.reset();

    // ── 9. 主循环 ──
    for (int i = 0; i < 10; i++) {
        std::this_thread::sleep_for(500ms);
        if (!board.is_connected()) {
            std::cerr << "Device disconnected!\n";
            break;
        }
    }

    board.close();
    std::cout << "Done\n";
    return 0;
}
