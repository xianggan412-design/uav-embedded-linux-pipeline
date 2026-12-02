#include "uav_ref/can_multiplexer.hpp"

#include <fcntl.h>
#include <poll.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstring>
#include <utility>

#ifdef __linux__
#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#endif

namespace uav_ref {

namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr double kDegToRad = kPi / 180.0;
}  // namespace

FairCanMultiplexer::FairCanMultiplexer(std::vector<PollChannel> channels, int max_frames_per_fd)
    : channels_(std::move(channels)),
      max_frames_per_fd_(max_frames_per_fd > 0 ? max_frames_per_fd : 64) {}

bool FairCanMultiplexer::set_nonblocking(int fd) {
    if (fd < 0) {
        return false;
    }
    const int flags = ::fcntl(fd, F_GETFL, 0);
    if (flags < 0) {
        return false;
    }
    return ::fcntl(fd, F_SETFL, flags | O_NONBLOCK) == 0;
}

int FairCanMultiplexer::poll_and_drain(int timeout_ms, const FrameHandler& handler) const {
    if (channels_.empty()) {
        return 0;
    }

    std::vector<struct pollfd> fds;
    fds.reserve(channels_.size());
    for (const auto& ch : channels_) {
        struct pollfd pfd{};
        pfd.fd = ch.fd;
        pfd.events = POLLIN;
        pfd.revents = 0;
        fds.push_back(pfd);
    }

    const int ret = ::poll(fds.data(), static_cast<nfds_t>(fds.size()), timeout_ms);
    if (ret < 0) {
        if (errno == EINTR) {
            return 0;
        }
        return -1;
    }
    if (ret == 0) {
        return 0;
    }

    int total_frames = 0;

    // Fair traversal across ALL ready channels: never return early after 1 frame.
    for (std::size_t i = 0; i < fds.size(); ++i) {
        if ((fds[i].revents & POLLIN) == 0) {
            continue;
        }

        // Drain non-blocking fd until EAGAIN or per-call frame budget cap.
        for (int n = 0; n < max_frames_per_fd_; ++n) {
            WireCanFrame frame{};
            const ssize_t nbytes = ::read(fds[i].fd, &frame, sizeof(frame));
            if (nbytes < 0) {
                if (errno == EAGAIN || errno == EWOULDBLOCK) {
                    break;
                }
                break;
            }
            if (nbytes == 0 || nbytes < static_cast<ssize_t>(sizeof(frame))) {
                break;
            }
            if (frame.can_dlc > 8) {
                frame.can_dlc = 8;
            }
            if (handler) {
                handler(channels_[i].label, frame);
            }
            ++total_frames;
        }
    }

    return total_frames;
}

#ifdef __linux__
int FairCanMultiplexer::open_filtered_socketcan(const std::string& ifname,
                                                const std::vector<uint32_t>& accepted_std_ids) {
    const int fd = ::socket(PF_CAN, SOCK_RAW, CAN_RAW);
    if (fd < 0) {
        return -1;
    }

    struct ifreq ifr{};
    const std::size_t copy_len = std::min(ifname.size(), static_cast<std::size_t>(IFNAMSIZ - 1));
    std::memcpy(ifr.ifr_name, ifname.data(), copy_len);
    ifr.ifr_name[copy_len] = '\0';

    if (::ioctl(fd, SIOCGIFINDEX, &ifr) < 0) {
        ::close(fd);
        return -1;
    }

    struct sockaddr_can addr{};
    addr.can_family = AF_CAN;
    addr.can_ifindex = ifr.ifr_ifindex;

    if (::bind(fd, reinterpret_cast<struct sockaddr*>(&addr), sizeof(addr)) < 0) {
        ::close(fd);
        return -1;
    }

    if (!set_nonblocking(fd)) {
        ::close(fd);
        return -1;
    }

    if (!accepted_std_ids.empty()) {
        std::vector<struct can_filter> filters;
        filters.reserve(accepted_std_ids.size());
        for (uint32_t id : accepted_std_ids) {
            struct can_filter flt{};
            flt.can_id = id & CAN_SFF_MASK;
            flt.can_mask = CAN_SFF_MASK;
            filters.push_back(flt);
        }
        if (::setsockopt(fd, SOL_CAN_RAW, CAN_RAW_FILTER,
                         filters.data(),
                         static_cast<socklen_t>(filters.size() * sizeof(struct can_filter))) < 0) {
            ::close(fd);
            return -1;
        }
    }

    return fd;
}
#endif

double decode_unsigned_yaw_deg_x100(uint16_t raw_u16) {
    double deg = static_cast<double>(raw_u16) * 0.01;
    while (deg >= 360.0) {
        deg -= 360.0;
    }
    return deg;
}

double wrap_angle_diff_deg(double delta_deg) {
    while (delta_deg > 180.0) {
        delta_deg -= 360.0;
    }
    while (delta_deg <= -180.0) {
        delta_deg += 360.0;
    }
    return delta_deg;
}

double ned_yaw_deg_to_enu_rad(double yaw_ned_deg) {
    double yaw_enu = (kPi * 0.5) - (yaw_ned_deg * kDegToRad);
    while (yaw_enu > kPi) {
        yaw_enu -= 2.0 * kPi;
    }
    while (yaw_enu <= -kPi) {
        yaw_enu += 2.0 * kPi;
    }
    return yaw_enu;
}

YawGlitchFilter::YawGlitchFilter(double jump_threshold_deg, int max_consecutive_rejects)
    : jump_threshold_deg_(jump_threshold_deg),
      max_consecutive_rejects_(max_consecutive_rejects > 0 ? max_consecutive_rejects : 50) {}

double YawGlitchFilter::update(double raw_yaw_deg) {
    if (!initialized_) {
        initialized_ = true;
        accepted_yaw_deg_ = raw_yaw_deg;
        consecutive_rejects_ = 0;
        return accepted_yaw_deg_;
    }

    const double diff = std::fabs(wrap_angle_diff_deg(raw_yaw_deg - accepted_yaw_deg_));
    if (diff <= jump_threshold_deg_) {
        accepted_yaw_deg_ = raw_yaw_deg;
        consecutive_rejects_ = 0;
        return accepted_yaw_deg_;
    }

    ++consecutive_rejects_;
    if (consecutive_rejects_ >= max_consecutive_rejects_) {
        // Persistent shift indicates genuine heading change or reference reset: break deadlock.
        accepted_yaw_deg_ = raw_yaw_deg;
        consecutive_rejects_ = 0;
    }
    return accepted_yaw_deg_;
}

AltimeterGlitchFilter::AltimeterGlitchFilter(double min_m,
                                             double max_m,
                                             double base_jump_m,
                                             double max_rate_mps)
    : min_m_(min_m),
      max_m_(max_m),
      base_jump_m_(base_jump_m),
      max_rate_mps_(max_rate_mps) {}

bool AltimeterGlitchFilter::update(double raw_alt_m, double dt_sec, double& filtered_out_m) {
    if (!std::isfinite(raw_alt_m) || raw_alt_m < min_m_ || raw_alt_m > max_m_) {
        if (initialized_) {
            filtered_out_m = last_valid_m_;
        }
        return false;
    }

    if (!initialized_) {
        initialized_ = true;
        last_valid_m_ = raw_alt_m;
        filtered_out_m = last_valid_m_;
        return true;
    }

    const double safe_dt = (std::isfinite(dt_sec) && dt_sec > 0.0) ? dt_sec : 0.0;
    const double max_allowed_jump = base_jump_m_ + max_rate_mps_ * safe_dt;
    if (std::fabs(raw_alt_m - last_valid_m_) > max_allowed_jump) {
        filtered_out_m = last_valid_m_;
        return false;
    }

    last_valid_m_ = raw_alt_m;
    filtered_out_m = last_valid_m_;
    return true;
}

}  // namespace uav_ref
