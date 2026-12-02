#ifndef UAV_REF_GRACEFUL_UDP_GATEWAY_HPP
#define UAV_REF_GRACEFUL_UDP_GATEWAY_HPP

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <mutex>
#include <string>
#include <thread>

#include "uav_ref/binary_protocol.hpp"

namespace uav_ref {

/// Multi-threaded UDP transceiver demonstrating embedded Linux graceful shutdown:
/// - Receiver thread uses SO_RCVTIMEO + shutdown(fd, SHUT_RDWR) before join() and close(fd),
///   eliminating both blocking-join hang and cross-thread FD reuse races.
/// - Heartbeat thread uses condition_variable::wait_for(..., predicate) instead of sleep(),
///   enabling millisecond-level wakeup on stop() even with a 30-second heartbeat interval.
class GracefulUdpGateway {
public:
    using FrameCallback = BinaryFrameParser::FrameCallback;

    GracefulUdpGateway();
    ~GracefulUdpGateway();

    GracefulUdpGateway(const GracefulUdpGateway&) = delete;
    GracefulUdpGateway& operator=(const GracefulUdpGateway&) = delete;

    /// Binds local UDP socket (pass local_port=0 for OS-assigned ephemeral port).
    bool open(const std::string& local_ip,
              uint16_t local_port,
              const std::string& remote_ip,
              uint16_t remote_port,
              int rcv_timeout_ms = 200);

    uint16_t bound_port() const { return bound_port_; }

    void start(FrameCallback on_frame, int heartbeat_interval_ms = 30000);
    void stop();

    bool send_frame(uint8_t cmd, const uint8_t* payload, std::size_t len);

private:
    void rx_loop();
    void heartbeat_loop();

    int sock_fd_ = -1;
    uint16_t bound_port_ = 0;
    std::string remote_ip_;
    uint16_t remote_port_ = 0;
    int heartbeat_interval_ms_ = 30000;

    std::atomic<bool> running_{false};
    std::mutex send_mutex_;
    std::mutex hb_mutex_;
    std::condition_variable hb_cv_;

    BinaryFrameParser parser_;
    std::thread rx_thread_;
    std::thread hb_thread_;
};

}  // namespace uav_ref

#endif  // UAV_REF_GRACEFUL_UDP_GATEWAY_HPP
