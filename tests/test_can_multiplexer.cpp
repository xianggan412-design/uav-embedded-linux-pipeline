#include <unistd.h>

#include <cmath>
#include <cstdlib>
#include <iostream>
#include <string>

#include "uav_ref/can_multiplexer.hpp"

using namespace uav_ref;

#define REQUIRE(cond)                                                                           \
    do {                                                                                        \
        if (!(cond)) {                                                                          \
            std::cerr << "[FAIL] " << __FILE__ << ":" << __LINE__ << ": " << #cond << "\n";     \
            std::abort();                                                                       \
        }                                                                                       \
    } while (0)

namespace {

bool approx_eq(double a, double b, double tol = 1e-4) {
    return std::fabs(a - b) <= tol;
}

void write_frame(int fd, uint32_t can_id, uint8_t b0, uint8_t b1) {
    WireCanFrame frame{};
    frame.can_id = can_id;
    frame.can_dlc = 8;
    frame.data[0] = b0;
    frame.data[1] = b1;
    const ssize_t n = ::write(fd, &frame, sizeof(frame));
    REQUIRE(n == static_cast<ssize_t>(sizeof(frame)));
}

void test_fair_poll_prevents_low_rate_starvation() {
    int can0_pipe[2];
    int can2_pipe[2];
    REQUIRE(::pipe(can0_pipe) == 0);
    REQUIRE(::pipe(can2_pipe) == 0);

    REQUIRE(FairCanMultiplexer::set_nonblocking(can0_pipe[0]));
    REQUIRE(FairCanMultiplexer::set_nonblocking(can2_pipe[0]));

    // Cap per-call drain at 20 frames per fd so a burst on can0 never stalls the thread.
    FairCanMultiplexer mux(
        {
            {can0_pipe[0], "can0_ins"},
            {can2_pipe[0], "can2_alt"},
        },
        20);

    // Flood high-rate can0 with 30 frames while low-rate can2 only has 2 frames.
    for (int i = 0; i < 30; ++i) {
        write_frame(can0_pipe[1], 0x306u, static_cast<uint8_t>(i), 0);
    }
    write_frame(can2_pipe[1], 0x003u, 0x28u, 0x00u);  // 40 cm
    write_frame(can2_pipe[1], 0x003u, 0x32u, 0x00u);  // 50 cm

    int can0_count = 0;
    int can2_count = 0;

    // First call: must drain capped 20 frames from can0 AND BOTH frames from can2 (zero starvation!).
    const int n1 = mux.poll_and_drain(50, [&](const std::string& label, const WireCanFrame&) {
        if (label == "can0_ins") {
            ++can0_count;
        } else if (label == "can2_alt") {
            ++can2_count;
        }
    });
    REQUIRE(n1 == 22);
    REQUIRE(can0_count == 20);
    REQUIRE(can2_count == 2);

    // Second call: drains remaining 10 frames from can0 until EAGAIN.
    const int n2 = mux.poll_and_drain(50, [&](const std::string& label, const WireCanFrame&) {
        if (label == "can0_ins") {
            ++can0_count;
        }
    });
    REQUIRE(n2 == 10);
    REQUIRE(can0_count == 30);

    // Third call: both pipes empty -> returns 0 immediately on timeout.
    REQUIRE(mux.poll_and_drain(5, [&](const std::string&, const WireCanFrame&) {}) == 0);

    ::close(can0_pipe[0]); ::close(can0_pipe[1]);
    ::close(can2_pipe[0]); ::close(can2_pipe[1]);
}

void test_yaw_uint16_overflow_ned_to_enu_and_glitch_filter() {
    // 1. uint16_t heading above 327.67 deg (0x8000 = 32768) must NOT overflow negative.
    const double yaw_350 = decode_unsigned_yaw_deg_x100(35000u);
    REQUIRE(approx_eq(yaw_350, 350.0));

    // 2. Aviation NED -> ENU yaw conversion check:
    //    North (0 deg NED) -> +pi/2 ENU; East (90 deg NED) -> 0 rad ENU
    REQUIRE(approx_eq(ned_yaw_deg_to_enu_rad(0.0), 3.14159265358979323846 * 0.5));
    REQUIRE(approx_eq(ned_yaw_deg_to_enu_rad(90.0), 0.0));

    // 3. Phase-unwrapped glitch filter across +/-180 boundary & 50-frame anti-deadlock reset.
    YawGlitchFilter yaw_filter(30.0, 50);
    REQUIRE(approx_eq(yaw_filter.update(179.0), 179.0));
    // Normal 2 deg motion across +179 -> -179 must be accepted (NOT treated as 358 deg jump).
    REQUIRE(approx_eq(yaw_filter.update(-179.0), -179.0));
    REQUIRE(yaw_filter.consecutive_rejects() == 0);

    // Transient 90 deg EMI spike must be rejected (holds previous safe value -179.0).
    REQUIRE(approx_eq(yaw_filter.update(-89.0), -179.0));
    REQUIRE(yaw_filter.consecutive_rejects() == 1);

    // Persistent real heading shift lasting 50 consecutive frames breaks deadlock & commits new value.
    double out = 0.0;
    for (int i = 0; i < 49; ++i) {
        out = yaw_filter.update(-89.0);
    }
    REQUIRE(approx_eq(out, -89.0));
    REQUIRE(yaw_filter.consecutive_rejects() == 0);
}

void test_altimeter_dynamic_rate_filter() {
    AltimeterGlitchFilter alt_filter(-2.0, 300.0, 1.5, 8.0);
    double out = 0.0;

    REQUIRE(alt_filter.update(10.0, 0.05, out));
    REQUIRE(approx_eq(out, 10.0));

    // Normal climb of 0.3m in 0.05s (max allowed = 1.5 + 8*0.05 = 1.9m) -> accepted
    REQUIRE(alt_filter.update(10.3, 0.05, out));
    REQUIRE(approx_eq(out, 10.3));

    // Tree-canopy spike of 5.0m in 0.05s -> rejected, preserves 10.3m
    REQUIRE(!alt_filter.update(5.3, 0.05, out));
    REQUIRE(approx_eq(out, 10.3));

    // Out-of-bounds reading (> 300m) -> rejected
    REQUIRE(!alt_filter.update(350.0, 0.05, out));
    REQUIRE(approx_eq(out, 10.3));
}

}  // namespace

int main() {
    test_fair_poll_prevents_low_rate_starvation();
    test_yaw_uint16_overflow_ned_to_enu_and_glitch_filter();
    test_altimeter_dynamic_rate_filter();
    std::cout << "[PASS] test_can_multiplexer (poll starvation fix, yaw unwrap & altimeter verified)\n";
    return 0;
}
