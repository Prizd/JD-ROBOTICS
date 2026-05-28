/**
 * CAN Loopback Test — CAN1↔CAN2 物理回环
 * 
 * 固件: CAN1/2/3 NORMAL mode, 全部可收发
 * 物理: CAN1_TX(PD1)→CAN2_RX(PB5), CAN1_RX(PD0)→CAN2_TX(PB6)
 * 
 * 运行: LD_LIBRARY_PATH=build/jd_rc:$LD_LIBRARY_PATH ./build/jd_rc/can_loopback_test
 */
#include <iostream>
#include <iomanip>
#include <chrono>
#include <thread>
#include <atomic>
#include <mutex>
#include <condition_variable>
#include <vector>
#include <csignal>
#include "jd_rc/board.hpp"

static volatile bool g_running = true;
void sig_handler(int) { g_running = false; }

struct RxRecord {
    uint32_t id;
    uint8_t can_port;
    std::vector<uint8_t> data;
    bool received = false;
};
static RxRecord g_last_rx;
static std::mutex g_mtx;
static std::condition_variable g_cv;

int main(int argc, char** argv) {
    signal(SIGINT, sig_handler);
    const char* dev  = (argc >= 2) ? argv[1] : "/dev/ttyACM0";
    int count        = (argc >= 3) ? std::atoi(argv[2]) : 10;
    if (count <= 0) count = 10;

    jd::Board board;
    board.set_can_callback([](const jd::CanMsg& msg) {
        std::lock_guard<std::mutex> lk(g_mtx);
        g_last_rx.id       = msg.id;
        g_last_rx.can_port = msg.can_port;
        g_last_rx.data     = msg.data;
        g_last_rx.received = true;
        g_cv.notify_one();
    });

    if (!board.open(dev)) { std::cerr << "Cannot open " << dev << "\n"; return 1; }
    std::cout << "✅ Connected: " << dev << "\n";
    std::this_thread::sleep_for(std::chrono::milliseconds(300));

    int passed = 0, failed = 0, timeout = 0;

    std::cout << "\n==================================================\n"
              << "  CAN1 → CAN2 Loopback Test (" << count << " frames)\n"
              << "==================================================\n\n";

    for (int i = 0; i < count && g_running; i++) {
        uint32_t cid = 0x100 + i;
        std::vector<uint8_t> data(8);
        for (int j = 0; j < 8; j++) data[j] = (cid + j) & 0xFF;

        jd::CanMsg tx;
        tx.id = cid;
        tx.is_extended = false;
        tx.can_port = 1;  // 从 CAN1 发出
        tx.data = data;

        { std::lock_guard<std::mutex> lk(g_mtx); g_last_rx.received = false; }
        board.can_send(tx);

        std::cout << "  TX: CAN1 ID=0x" << std::hex << std::setw(3) << std::setfill('0')
                  << cid << std::dec << " DATA=";
        for (auto b : data) std::cout << std::hex << std::setw(2) << (int)b << " ";
        std::cout << std::dec << "\n";

        {
            std::unique_lock<std::mutex> lk(g_mtx);
            auto ok = g_cv.wait_for(lk, std::chrono::seconds(2), [] { return g_last_rx.received; });
            if (!ok) { std::cout << "  ❌ TIMEOUT\n"; timeout++; failed++; continue; }
        }

        // 只接受 CAN2 收到的帧
        if (g_last_rx.can_port != 2) {
            // 可能是 CAN1 的 echo，再等
            { std::lock_guard<std::mutex> lk(g_mtx); g_last_rx.received = false; }
            std::unique_lock<std::mutex> lk(g_mtx);
            auto ok = g_cv.wait_for(lk, std::chrono::milliseconds(500), [] { return g_last_rx.received; });
            if (!ok || g_last_rx.can_port != 2) {
                std::cout << "  ❌ No CAN2 response (got port=" << (int)g_last_rx.can_port << ")\n";
                timeout++; failed++; continue;
            }
        }

        bool match = (g_last_rx.id == cid && g_last_rx.data.size() == 8 && g_last_rx.data == data);
        if (match) {
            std::cout << "  ✅ PASS (CAN2 RX)\n";
            passed++;
        } else {
            std::cout << "  ❌ MISMATCH: ID=0x" << std::hex << g_last_rx.id << std::dec
                      << " DATA=";
            for (auto b : g_last_rx.data) std::cout << std::hex << std::setw(2) << (int)b << " ";
            std::cout << std::dec << "\n";
            failed++;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }

    std::cout << "\n==================================================\n";
    std::cout << "Results: " << passed << "/" << count << " PASS";
    if (timeout > 0) std::cout << ", " << timeout << " TIMEOUT";
    if (failed > timeout) std::cout << ", " << (failed - timeout) << " MISMATCH";
    std::cout << "\n" << (passed == count ? "🎉 ALL PASSED" : "⚠️  FAILED") << "\n";
    std::cout << "==================================================\n";

    board.close();
    return (passed == count) ? 0 : 1;
}
