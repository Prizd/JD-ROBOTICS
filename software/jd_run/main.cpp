#include <cstdio>
#include <cstring>
#include <memory>
#include <chrono>
#include <thread>
#include "jd_rc/board.hpp"

int main(int argc, char* argv[]) {
    const char* dev = argc > 1 ? argv[1] : "/dev/serial/by-id/usb-lhyauwd_JD_ROBOTICS_LLD_DMH7_314036793233-if00";
    
    auto board = std::make_unique<jd::Board>();

    board->set_imu_callback([](const jd::ImuData& d) {
        printf("IMU: acc(%.1f,%.1f,%.1f) gyr(%.4f,%.4f,%.4f)\n",
               d.accel_x, d.accel_y, d.accel_z, d.gyro_x, d.gyro_y, d.gyro_z);
    });

    board->set_status_callback([](const jd::StatusInfo& s) {
        printf("STATUS: IMU=%d LED=%s ERR=%d\n", s.imu_ok, s.led_green?"GREEN":"RED", s.error);
    });

    board->set_can_callback([](const jd::CanMsg& m) {
        printf("CAN: id=0x%X data(%zuB)\n", m.id, m.data.size());
    });

    board->set_error_callback([](uint8_t code, const std::string& msg) {
        printf("ERROR: 0x%02X %s\n", code, msg.c_str());
    });

    if (!board->open(dev)) {
        fprintf(stderr, "Cannot open %s\n", dev);
        return 1;
    }
    printf("✅ Board opened: %s\n", dev);

    // Test commands
    printf("Requesting STATUS...\n"); board->request_status();
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
    
    printf("Requesting VERSION...\n"); board->request_version();
    std::this_thread::sleep_for(std::chrono::milliseconds(500));

    // Read IMU for 5 seconds
    printf("Streaming IMU for 5s...\n");
    for (int i = 0; i < 10; i++) {
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
        if (!board->is_connected()) { printf("Disconnected!\n"); break; }
    }

    printf("ESTOP...\n"); board->estop();
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
    printf("RESET...\n"); board->reset();
    std::this_thread::sleep_for(std::chrono::milliseconds(500));

    board->close();
    printf("✅ Done\n");
    return 0;
}
