#ifndef UAV_REF_BINARY_PROTOCOL_HPP
#define UAV_REF_BINARY_PROTOCOL_HPP

#include <cstddef>
#include <cstdint>
#include <functional>
#include <mutex>
#include <vector>

namespace uav_ref {

constexpr uint8_t kFrameHead0 = 0xFFu;
constexpr uint8_t kFrameHead1 = 0xFCu;
constexpr uint8_t kFrameTail0 = 0xA1u;
constexpr uint8_t kFrameTail1 = 0xA2u;
constexpr std::size_t kFrameOverheadBytes = 8u;      ///< 2 head + 1 cmd + 2 len + 1 xor + 2 tail
constexpr std::size_t kMaxPayloadBytes = 1388u;      ///< Keeps full frame <= 1396B (< 1500B MTU)
constexpr std::size_t kMtuSafeEventLimit = 1396u;    ///< UDP/SOME-IP payload cap avoiding IP fragmentation

struct BinaryFrame {
    uint8_t cmd = 0;
    std::vector<uint8_t> payload;
};

/// Encodes a command + payload into a framed binary packet with big-endian length and XOR checksum.
/// Returns empty vector if payload exceeds kMaxPayloadBytes.
std::vector<uint8_t> encode_binary_frame(uint8_t cmd, const uint8_t* payload, std::size_t len);

/// Reentrant 9-state byte-by-byte binary protocol parser.
/// Resilient to sticky packets, split packets, noise bytes, bad checksums, and oversized headers.
class BinaryFrameParser {
public:
    using FrameCallback = std::function<void(const BinaryFrame&)>;

    explicit BinaryFrameParser(FrameCallback on_frame = nullptr);

    void set_callback(FrameCallback on_frame);
    void reset();

    /// Feeds one byte or a contiguous buffer into the FSM.
    void feed_byte(uint8_t byte);
    void feed_buffer(const uint8_t* data, std::size_t len);

    uint64_t frames_parsed() const { return frames_parsed_; }
    uint64_t checksum_errors() const { return checksum_errors_; }
    uint64_t length_errors() const { return length_errors_; }

private:
    enum class State : uint8_t {
        kWaitHead0 = 0,
        kWaitHead1,
        kWaitCmd,
        kWaitLenHigh,
        kWaitLenLow,
        kReadPayload,
        kReadChecksum,
        kWaitTail0,
        kWaitTail1,
    };

    State state_ = State::kWaitHead0;
    uint8_t cmd_ = 0;
    uint16_t expected_len_ = 0;
    uint16_t payload_cnt_ = 0;
    uint8_t running_xor_ = 0;
    uint8_t received_xor_ = 0;
    std::vector<uint8_t> payload_buf_;
    FrameCallback on_frame_;

    uint64_t frames_parsed_ = 0;
    uint64_t checksum_errors_ = 0;
    uint64_t length_errors_ = 0;
};

/// Low-rate asynchronous ground-station parameter/mission command (desensitized subset).
struct GroundStationCommand {
    float kp_roll = 0.0f;
    float kp_pitch = 0.0f;
    int32_t cmd_idx = 0;
    int32_t mission_code = 0;
    float mission_value = 0.0f;
};

/// High-rate 50 Hz planner fixed-point output (mm/s, mrad, mrad/s).
struct PlannerFixedPointCmd {
    int32_t vx_mmps = 0;
    int32_t vy_mmps = 0;
    int32_t vz_mmps = 0;
    int32_t yaw_err_mrad = 0;
    int32_t yaw_rate_mradps = 0;
    bool lidar_valid = false;
    bool manual_override = false;  ///< When true, enforces bus silence for safety
};

/// Aggregated cross-core command packet sent to real-time MCU (<= kMtuSafeEventLimit).
struct AggregatedMcuPacket {
    GroundStationCommand gs{};
    float vx_mps = 0.0f;
    float vy_mps = 0.0f;
    float vz_mps = 0.0f;
    float yaw_err_rad = 0.0f;
    float yaw_rate_dps = 0.0f;
    uint8_t lidar_valid = 0;
    uint8_t has_gs = 0;
    uint8_t has_plan = 0;
};

static_assert(sizeof(AggregatedMcuPacket) <= kMtuSafeEventLimit,
              "AggregatedMcuPacket must fit within non-fragmented UDP MTU limit");

/// Thread-safe complementary cache aggregating slow async ground-station commands
/// with fast 50 Hz planner velocity commands, enforcing manual-override bus silence.
class DualSourceCommandAggregator {
public:
    AggregatedMcuPacket on_ground_station_command(const GroundStationCommand& gs);

    /// Returns false if manual_override is active (bus silence: do not compete with pilot).
    bool on_planner_command(const PlannerFixedPointCmd& plan, AggregatedMcuPacket& out);

private:
    std::mutex gs_mutex_;
    GroundStationCommand cached_gs_{};
    bool has_gs_ = false;

    std::mutex plan_mutex_;
    AggregatedMcuPacket cached_plan_{};
    bool has_plan_ = false;
};

}  // namespace uav_ref

#endif  // UAV_REF_BINARY_PROTOCOL_HPP
