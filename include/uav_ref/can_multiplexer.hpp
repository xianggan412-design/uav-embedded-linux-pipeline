#ifndef UAV_REF_CAN_MULTIPLEXER_HPP
#define UAV_REF_CAN_MULTIPLEXER_HPP

#include <array>
#include <cstdint>
#include <functional>
#include <string>
#include <vector>

namespace uav_ref {

/// Wire-compatible classic CAN frame layout (16 bytes, matching Linux struct can_frame).
struct WireCanFrame {
    uint32_t can_id = 0;
    uint8_t can_dlc = 0;
    uint8_t pad = 0;
    uint8_t res0 = 0;
    uint8_t res1 = 0;
    std::array<uint8_t, 8> data{{0, 0, 0, 0, 0, 0, 0, 0}};
};

static_assert(sizeof(WireCanFrame) == 16, "WireCanFrame must be 16 bytes");

struct PollChannel {
    int fd = -1;
    std::string label;
};

/// Fair multi-channel POSIX poll() CAN reader preventing high-rate channel starvation.
/// Each poll_and_drain() call iterates across ALL POLLIN-ready channels (never returning
/// early after 1 frame) and drains each non-blocking fd until EAGAIN or `max_frames_per_fd`.
class FairCanMultiplexer {
public:
    using FrameHandler = std::function<void(const std::string& label, const WireCanFrame& frame)>;

    FairCanMultiplexer(std::vector<PollChannel> channels, int max_frames_per_fd = 64);

    /// Polls all configured non-blocking descriptors and drains up to `max_frames_per_fd`
    /// frames per ready channel. Returns total frames dispatched, or -1 on fatal poll error.
    int poll_and_drain(int timeout_ms, const FrameHandler& handler) const;

    /// Helper to set O_NONBLOCK on a POSIX file descriptor.
    static bool set_nonblocking(int fd);

#ifdef __linux__
    /// Opens a Linux SocketCAN raw socket, sets O_NONBLOCK, and installs kernel-level
    /// CAN_RAW_FILTER rules for the specified standard 11-bit CAN IDs.
    static int open_filtered_socketcan(const std::string& ifname,
                                       const std::vector<uint32_t>& accepted_std_ids);
#endif

private:
    std::vector<PollChannel> channels_;
    int max_frames_per_fd_ = 64;
};

/// Decodes a 16-bit unsigned heading field scaled by 0.01 deg (range [0, 360.00)).
/// Using uint16_t avoids signed int16_t sign-bit overflow above 327.67 deg.
double decode_unsigned_yaw_deg_x100(uint16_t raw_u16);

/// Normalizes angle difference into (-180, 180] degrees (phase unwrapping).
double wrap_angle_diff_deg(double delta_deg);

/// Converts aviation NED yaw (deg, clockwise from North) to ENU yaw (rad, CCW from East).
double ned_yaw_deg_to_enu_rad(double yaw_ned_deg);

/// Phase-unwrapped glitch suppressor with anti-deadlock benchmark reset:
/// rejects transient yaw spikes exceeding `jump_threshold_deg`, but commits the new
/// heading if the jump persists for `max_consecutive_rejects` frames (e.g., 50 frames).
class YawGlitchFilter {
public:
    YawGlitchFilter(double jump_threshold_deg = 30.0, int max_consecutive_rejects = 50);

    double update(double raw_yaw_deg);
    int consecutive_rejects() const { return consecutive_rejects_; }

private:
    double jump_threshold_deg_;
    int max_consecutive_rejects_;
    bool initialized_ = false;
    double accepted_yaw_deg_ = 0.0;
    int consecutive_rejects_ = 0;
};

/// Dynamic rate-limited laser altimeter filter:
/// validates range [min_m, max_m] and rejects single-step jumps above (base_m + max_rate_mps * dt).
class AltimeterGlitchFilter {
public:
    AltimeterGlitchFilter(double min_m = -2.0,
                          double max_m = 300.0,
                          double base_jump_m = 1.5,
                          double max_rate_mps = 8.0);

    bool update(double raw_alt_m, double dt_sec, double& filtered_out_m);

private:
    double min_m_;
    double max_m_;
    double base_jump_m_;
    double max_rate_mps_;
    bool initialized_ = false;
    double last_valid_m_ = 0.0;
};

}  // namespace uav_ref

#endif  // UAV_REF_CAN_MULTIPLEXER_HPP
