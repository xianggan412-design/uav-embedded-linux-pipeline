#include "uav_ref/graceful_udp_gateway.hpp"

#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <unistd.h>

#include <cerrno>
#include <chrono>
#include <cstring>
#include <utility>
#include <vector>

namespace uav_ref {

GracefulUdpGateway::GracefulUdpGateway() = default;

GracefulUdpGateway::~GracefulUdpGateway() {
    stop();
    if (sock_fd_ >= 0) {
        ::close(sock_fd_);
        sock_fd_ = -1;
    }
}

bool GracefulUdpGateway::open(const std::string& local_ip,
                              uint16_t local_port,
                              const std::string& remote_ip,
                              uint16_t remote_port,
                              int rcv_timeout_ms) {
    if (sock_fd_ >= 0) {
        return false;
    }

    const int fd = ::socket(AF_INET, SOCK_DGRAM, 0);
    if (fd < 0) {
        return false;
    }

    int opt = 1;
    ::setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));

    const int safe_timeout_ms = rcv_timeout_ms > 0 ? rcv_timeout_ms : 200;
    struct timeval tv{};
    tv.tv_sec = safe_timeout_ms / 1000;
    tv.tv_usec = (safe_timeout_ms % 1000) * 1000;
    ::setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));

    struct sockaddr_in local_addr{};
    local_addr.sin_family = AF_INET;
    local_addr.sin_port = htons(local_port);
    if (::inet_pton(AF_INET, local_ip.c_str(), &local_addr.sin_addr) != 1) {
        ::close(fd);
        return false;
    }

    if (::bind(fd, reinterpret_cast<struct sockaddr*>(&local_addr), sizeof(local_addr)) < 0) {
        ::close(fd);
        return false;
    }

    struct sockaddr_in actual_addr{};
    socklen_t actual_len = sizeof(actual_addr);
    if (::getsockname(fd, reinterpret_cast<struct sockaddr*>(&actual_addr), &actual_len) == 0) {
        bound_port_ = ntohs(actual_addr.sin_port);
    } else {
        bound_port_ = local_port;
    }

    sock_fd_ = fd;
    remote_ip_ = remote_ip;
    remote_port_ = remote_port;
    return true;
}

void GracefulUdpGateway::start(FrameCallback on_frame, int heartbeat_interval_ms) {
    if (sock_fd_ < 0) {
        return;
    }
    bool expected = false;
    if (!running_.compare_exchange_strong(expected, true)) {
        return;
    }

    parser_.reset();
    parser_.set_callback(std::move(on_frame));
    heartbeat_interval_ms_ = heartbeat_interval_ms > 0 ? heartbeat_interval_ms : 30000;

    rx_thread_ = std::thread(&GracefulUdpGateway::rx_loop, this);
    hb_thread_ = std::thread(&GracefulUdpGateway::heartbeat_loop, this);
}

void GracefulUdpGateway::stop() {
    if (!running_.exchange(false)) {
        return;
    }

    // 1. Wake long-period heartbeat thread immediately via condition_variable.
    hb_cv_.notify_all();

    // 2. Interrupt blocked recvfrom() cleanly via shutdown() BEFORE join().
    //    Do NOT call close(sock_fd_) until rx_thread_ has exited (avoids FD reuse race).
    if (sock_fd_ >= 0) {
        ::shutdown(sock_fd_, SHUT_RDWR);
    }

    if (rx_thread_.joinable()) {
        rx_thread_.join();
    }
    if (hb_thread_.joinable()) {
        hb_thread_.join();
    }

    if (sock_fd_ >= 0) {
        ::close(sock_fd_);
        sock_fd_ = -1;
    }
}

bool GracefulUdpGateway::send_frame(uint8_t cmd, const uint8_t* payload, std::size_t len) {
    if (sock_fd_ < 0) {
        return false;
    }

    const std::vector<uint8_t> encoded = encode_binary_frame(cmd, payload, len);
    if (encoded.empty()) {
        return false;
    }

    struct sockaddr_in dst{};
    dst.sin_family = AF_INET;
    dst.sin_port = htons(remote_port_);
    if (::inet_pton(AF_INET, remote_ip_.c_str(), &dst.sin_addr) != 1) {
        return false;
    }

    std::lock_guard<std::mutex> lock(send_mutex_);
    if (sock_fd_ < 0) {
        return false;
    }
    const ssize_t sent = ::sendto(sock_fd_,
                                  encoded.data(),
                                  encoded.size(),
                                  0,
                                  reinterpret_cast<const struct sockaddr*>(&dst),
                                  sizeof(dst));
    return sent == static_cast<ssize_t>(encoded.size());
}

void GracefulUdpGateway::rx_loop() {
    uint8_t buf[2048];
    while (running_.load()) {
        struct sockaddr_in src{};
        socklen_t src_len = sizeof(src);
        const ssize_t n = ::recvfrom(sock_fd_,
                                     buf,
                                     sizeof(buf),
                                     0,
                                     reinterpret_cast<struct sockaddr*>(&src),
                                     &src_len);
        if (n > 0) {
            parser_.feed_buffer(buf, static_cast<std::size_t>(n));
            continue;
        }
        if (!running_.load()) {
            break;
        }
        if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR)) {
            continue;
        }
        break;
    }
}

void GracefulUdpGateway::heartbeat_loop() {
    while (running_.load()) {
        // Send online heartbeat frame (CMD 0x00, empty payload)
        send_frame(0x00u, nullptr, 0u);

        std::unique_lock<std::mutex> lock(hb_mutex_);
        hb_cv_.wait_for(lock,
                        std::chrono::milliseconds(heartbeat_interval_ms_),
                        [this]() { return !running_.load(); });
    }
}

}  // namespace uav_ref
