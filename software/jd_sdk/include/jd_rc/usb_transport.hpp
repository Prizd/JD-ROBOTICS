// JD Protocol — Serial Transport (/dev/ttyACM0)
#pragma once

#include <atomic>
#include <cstdint>
#include <functional>
#include <string>
#include <thread>

namespace jd {

class UsbTransport {
public:
    using FrameCallback = std::function<void(const uint8_t* data, size_t len)>;

    static constexpr int HEARTBEAT_INTERVAL_MS = 150;

    UsbTransport();
    ~UsbTransport();

    bool open(const std::string& device = "/dev/ttyACM0");
    void close();
    bool is_open() const { return fd_ >= 0; }

    bool send(const uint8_t* data, size_t len);
    void set_frame_callback(FrameCallback cb) { frame_callback_ = std::move(cb); }

private:
    void read_loop();

    int fd_ = -1;
    std::atomic<bool> running_{false};
    std::thread read_thread_;
    FrameCallback frame_callback_;
};

} // namespace jd
