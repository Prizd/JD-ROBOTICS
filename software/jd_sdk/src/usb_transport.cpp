// JD Protocol — Serial Transport (CDC ACM)
#include "jd_rc/usb_transport.hpp"

#include <cerrno>
#include <cstdio>
#include <cstring>
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

namespace jd {

UsbTransport::UsbTransport() = default;
UsbTransport::~UsbTransport() { close(); }

bool UsbTransport::open(const std::string& device) {
    fd_ = ::open(device.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd_ < 0) {
        fprintf(stderr, "[JD] Cannot open %s: %s\n", device.c_str(), strerror(errno));
        return false;
    }

    // Clear non-blocking for reads (writes stay non-blocking)
    int flags = fcntl(fd_, F_GETFL, 0);
    fcntl(fd_, F_SETFL, flags & ~O_NONBLOCK); // blocking for read loop

    struct termios tty;
    memset(&tty, 0, sizeof(tty));
    if (tcgetattr(fd_, &tty) != 0) {
        fprintf(stderr, "[JD] tcgetattr failed: %s\n", strerror(errno));
        ::close(fd_); fd_ = -1; return false;
    }
    cfsetospeed(&tty, B115200);
    cfsetispeed(&tty, B115200);
    tty.c_cflag = CS8 | CREAD | CLOCAL;
    tty.c_iflag = tty.c_oflag = tty.c_lflag = 0;
    tty.c_cc[VMIN] = 0;
    tty.c_cc[VTIME] = 1;
    tcsetattr(fd_, TCSANOW, &tty);

    printf("[JD] opened %s\n", device.c_str());

    running_ = true;
    read_thread_ = std::thread(&UsbTransport::read_loop, this);
    return true;
}

void UsbTransport::close() {
    running_ = false;
    if (read_thread_.joinable()) read_thread_.join();
    if (fd_ >= 0) { ::close(fd_); fd_ = -1; }
}

bool UsbTransport::send(const uint8_t* data, size_t len) {
    if (fd_ < 0 || len == 0) return false;
    // Non-blocking write
    ssize_t written = ::write(fd_, data, len);
    if (written < 0) {
        if (errno == EAGAIN || errno == EWOULDBLOCK) return true; // buffer full, OK
        fprintf(stderr, "[JD] write err: %s\n", strerror(errno));
        return false;
    }
    return static_cast<size_t>(written) == len;
}

void UsbTransport::read_loop() {
    uint8_t buf[4096];
    while (running_) {
        ssize_t n = ::read(fd_, buf, sizeof(buf));
        if (n > 0 && frame_callback_) {
            frame_callback_(buf, static_cast<size_t>(n));
        } else if (n < 0 && errno != EAGAIN) {
            break; // device disconnected
        }
    }
}

} // namespace jd
