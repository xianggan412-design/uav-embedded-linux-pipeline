#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <mutex>
#include <thread>
#include <vector>

#include "uav_ref/binary_protocol.hpp"
#include "uav_ref/graceful_udp_gateway.hpp"

using namespace uav_ref;

#define REQUIRE(cond)                                                                           \
    do {                                                                                        \
        if (!(cond)) {                                                                          \
            std::cerr << "[FAIL] " << __FILE__ << ":" << __LINE__ << ": " << #cond << "\n";     \
            std::abort();                                                                       \
        }                                                                                       \
    } while (0)

namespace {

void test_binary_fsm_sticky_split_noise_and_bounds() {
    std::vector<BinaryFrame> parsed;
    BinaryFrameParser parser([&](const BinaryFrame& f) { parsed.push_back(f); });

    const std::vector<uint8_t> p1 = {0x11, 0x22, 0x33, 0x44};
    const std::vector<uint8_t> p2 = {0xAA, 0xBB};
    const auto f1 = encode_binary_frame(0x40u, p1.data(), p1.size());
    const auto f2 = encode_binary_frame(0x70u, p2.data(), p2.size());

    // 1. Corrupt frame (flipped checksum byte) + garbage noise + sticky back-to-back f1+f2
    std::vector<uint8_t> stream = {0x00, 0xFF, 0x05, 0xFF};
    auto bad_f1 = f1;
    bad_f1[bad_f1.size() - 3] ^= 0x55u;  // Corrupt XOR checksum
    stream.insert(stream.end(), bad_f1.begin(), bad_f1.end());

    // Oversized length header (> kMaxPayloadBytes) must be rejected without OOB write
    const std::vector<uint8_t> oversize = {0xFF, 0xFC, 0x40, 0xFF, 0xFF, 0x00, 0xA1, 0xA2};
    stream.insert(stream.end(), oversize.begin(), oversize.end());

    // Sticky f1 + f2
    stream.insert(stream.end(), f1.begin(), f1.end());
    stream.insert(stream.end(), f2.begin(), f2.end());

    // Feed 1 byte at a time (worst-case split-packet fragmentation)
    for (uint8_t b : stream) {
        parser.feed_byte(b);
    }

    REQUIRE(parser.checksum_errors() == 1);
    REQUIRE(parser.length_errors() == 1);
    REQUIRE(parser.frames_parsed() == 2);
    REQUIRE(parsed.size() == 2);
    REQUIRE(parsed[0].cmd == 0x40u && parsed[0].payload == p1);
    REQUIRE(parsed[1].cmd == 0x70u && parsed[1].payload == p2);

    // Empty-payload heartbeat frame (CMD 0x00)
    const auto hb = encode_binary_frame(0x00u, nullptr, 0u);
    parser.feed_buffer(hb.data(), hb.size());
    REQUIRE(parsed.size() == 3);
    REQUIRE(parsed[2].cmd == 0x00u && parsed[2].payload.empty());
}

void test_dual_source_aggregator_and_manual_silence() {
    DualSourceCommandAggregator agg;

    GroundStationCommand gs{};
    gs.kp_roll = 1.8f;
    gs.cmd_idx = 14;  // Takeoff
    const AggregatedMcuPacket p1 = agg.on_ground_station_command(gs);
    REQUIRE(p1.has_gs == 1 && p1.has_plan == 0);
    REQUIRE(p1.gs.cmd_idx == 14);

    // 50 Hz planner output merges cached GS config and converts mm/s -> m/s
    PlannerFixedPointCmd plan{};
    plan.vx_mmps = 1500;
    plan.vy_mmps = -500;
    plan.vz_mmps = 250;
    plan.yaw_err_mrad = 100;
    plan.yaw_rate_mradps = 1000;
    plan.lidar_valid = true;
    plan.manual_override = false;

    AggregatedMcuPacket p2{};
    REQUIRE(agg.on_planner_command(plan, p2));
    REQUIRE(p2.has_gs == 1 && p2.has_plan == 1);
    REQUIRE(p2.gs.cmd_idx == 14);
    REQUIRE(std::fabs(p2.vx_mps - 1.5f) < 1e-4f);
    REQUIRE(std::fabs(p2.vy_mps + 0.5f) < 1e-4f);
    REQUIRE(std::fabs(p2.yaw_rate_dps - 57.29578f) < 1e-2f);

    // Manual takeover MUST silence autonomous planner output
    plan.manual_override = true;
    AggregatedMcuPacket p3{};
    REQUIRE(!agg.on_planner_command(plan, p3));
}

void test_udp_loopback_and_graceful_fast_shutdown() {
    GracefulUdpGateway rx_gw;
    GracefulUdpGateway tx_gw;

    // Bind receiver on OS-assigned ephemeral loopback port
    REQUIRE(rx_gw.open("127.0.0.1", 0, "127.0.0.1", 0, 50));
    const uint16_t rx_port = rx_gw.bound_port();
    REQUIRE(rx_port > 0);

    REQUIRE(tx_gw.open("127.0.0.1", 0, "127.0.0.1", rx_port, 50));

    std::mutex mu;
    std::vector<BinaryFrame> received;
    rx_gw.start(
        [&](const BinaryFrame& f) {
            std::lock_guard<std::mutex> lock(mu);
            received.push_back(f);
        },
        30000);  // 30-second heartbeat interval

    const uint8_t payload[4] = {0xDE, 0xAD, 0xBE, 0xEF};
    REQUIRE(tx_gw.send_frame(0x41u, payload, sizeof(payload)));

    // Wait briefly for loopback frame delivery
    for (int i = 0; i < 40; ++i) {
        {
            std::lock_guard<std::mutex> lock(mu);
            if (!received.empty()) {
                break;
            }
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }

    {
        std::lock_guard<std::mutex> lock(mu);
        REQUIRE(!received.empty());
        REQUIRE(received[0].cmd == 0x41u);
        REQUIRE(received[0].payload.size() == 4);
        REQUIRE(received[0].payload[0] == 0xDE && received[0].payload[3] == 0xEF);
    }

    // Even with a 30-second heartbeat thread and blocked recvfrom(), stop() must finish fast (< 500ms).
    const auto t0 = std::chrono::steady_clock::now();
    rx_gw.stop();
    tx_gw.stop();
    const auto elapsed_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now() - t0).count();
    REQUIRE(elapsed_ms < 500);
}

}  // namespace

int main() {
    test_binary_fsm_sticky_split_noise_and_bounds();
    test_dual_source_aggregator_and_manual_silence();
    test_udp_loopback_and_graceful_fast_shutdown();
    std::cout << "[PASS] test_protocol_and_udp (FSM, aggregator, loopback & graceful shutdown verified)\n";
    return 0;
}
