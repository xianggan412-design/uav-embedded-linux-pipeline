#include "uav_ref/binary_protocol.hpp"

#include <cstring>
#include <utility>

namespace uav_ref {

namespace {
constexpr float kMradToDeg = 0.0572957795f;
}  // namespace

std::vector<uint8_t> encode_binary_frame(uint8_t cmd, const uint8_t* payload, std::size_t len) {
    if (len > kMaxPayloadBytes || (len > 0 && payload == nullptr)) {
        return {};
    }

    std::vector<uint8_t> frame;
    frame.reserve(len + kFrameOverheadBytes);

    frame.push_back(kFrameHead0);
    frame.push_back(kFrameHead1);
    frame.push_back(cmd);
    frame.push_back(static_cast<uint8_t>((len >> 8u) & 0xFFu));
    frame.push_back(static_cast<uint8_t>(len & 0xFFu));

    if (len > 0) {
        frame.insert(frame.end(), payload, payload + len);
    }

    uint8_t checksum = 0;
    for (uint8_t b : frame) {
        checksum ^= b;
    }
    frame.push_back(checksum);
    frame.push_back(kFrameTail0);
    frame.push_back(kFrameTail1);
    return frame;
}

BinaryFrameParser::BinaryFrameParser(FrameCallback on_frame)
    : on_frame_(std::move(on_frame)) {}

void BinaryFrameParser::set_callback(FrameCallback on_frame) {
    on_frame_ = std::move(on_frame);
}

void BinaryFrameParser::reset() {
    state_ = State::kWaitHead0;
    cmd_ = 0;
    expected_len_ = 0;
    payload_cnt_ = 0;
    running_xor_ = 0;
    received_xor_ = 0;
    payload_buf_.clear();
}

void BinaryFrameParser::feed_buffer(const uint8_t* data, std::size_t len) {
    if (data == nullptr) {
        return;
    }
    for (std::size_t i = 0; i < len; ++i) {
        feed_byte(data[i]);
    }
}

void BinaryFrameParser::feed_byte(uint8_t byte) {
    switch (state_) {
        case State::kWaitHead0:
            if (byte == kFrameHead0) {
                running_xor_ = byte;
                state_ = State::kWaitHead1;
            }
            break;

        case State::kWaitHead1:
            if (byte == kFrameHead1) {
                running_xor_ ^= byte;
                state_ = State::kWaitCmd;
            } else if (byte == kFrameHead0) {
                // Handle back-to-back 0xFF 0xFF 0xFC sequences cleanly.
                running_xor_ = byte;
                state_ = State::kWaitHead1;
            } else {
                reset();
            }
            break;

        case State::kWaitCmd:
            if (byte < 0xF1u) {
                cmd_ = byte;
                running_xor_ ^= byte;
                state_ = State::kWaitLenHigh;
            } else {
                reset();
            }
            break;

        case State::kWaitLenHigh:
            expected_len_ = static_cast<uint16_t>(static_cast<uint16_t>(byte) << 8u);
            running_xor_ ^= byte;
            state_ = State::kWaitLenLow;
            break;

        case State::kWaitLenLow:
            expected_len_ = static_cast<uint16_t>(expected_len_ | byte);
            running_xor_ ^= byte;
            if (expected_len_ > kMaxPayloadBytes) {
                ++length_errors_;
                reset();
                break;
            }
            payload_cnt_ = 0;
            payload_buf_.resize(expected_len_);
            state_ = (expected_len_ == 0u) ? State::kReadChecksum : State::kReadPayload;
            break;

        case State::kReadPayload:
            payload_buf_[payload_cnt_++] = byte;
            running_xor_ ^= byte;
            if (payload_cnt_ >= expected_len_) {
                state_ = State::kReadChecksum;
            }
            break;

        case State::kReadChecksum:
            received_xor_ = byte;
            state_ = State::kWaitTail0;
            break;

        case State::kWaitTail0:
            if (byte == kFrameTail0) {
                state_ = State::kWaitTail1;
            } else {
                reset();
            }
            break;

        case State::kWaitTail1:
            if (byte == kFrameTail1) {
                if (received_xor_ == running_xor_) {
                    ++frames_parsed_;
                    if (on_frame_) {
                        BinaryFrame frame{};
                        frame.cmd = cmd_;
                        frame.payload = payload_buf_;
                        on_frame_(frame);
                    }
                } else {
                    ++checksum_errors_;
                }
            }
            reset();
            break;
    }
}

AggregatedMcuPacket DualSourceCommandAggregator::on_ground_station_command(
    const GroundStationCommand& gs) {
    AggregatedMcuPacket packet{};

    {
        std::lock_guard<std::mutex> lock(gs_mutex_);
        cached_gs_ = gs;
        has_gs_ = true;
        packet.gs = cached_gs_;
        packet.has_gs = 1;
    }

    {
        std::lock_guard<std::mutex> lock(plan_mutex_);
        if (has_plan_) {
            packet.vx_mps = cached_plan_.vx_mps;
            packet.vy_mps = cached_plan_.vy_mps;
            packet.vz_mps = cached_plan_.vz_mps;
            packet.yaw_err_rad = cached_plan_.yaw_err_rad;
            packet.yaw_rate_dps = cached_plan_.yaw_rate_dps;
            packet.lidar_valid = cached_plan_.lidar_valid;
            packet.has_plan = 1;
        }
    }

    return packet;
}

bool DualSourceCommandAggregator::on_planner_command(const PlannerFixedPointCmd& plan,
                                                     AggregatedMcuPacket& out) {
    if (plan.manual_override) {
        // Manual takeover safety invariant: maintain bus silence so planner cannot fight pilot.
        return false;
    }

    AggregatedMcuPacket packet{};
    {
        std::lock_guard<std::mutex> lock(gs_mutex_);
        if (has_gs_) {
            packet.gs = cached_gs_;
            packet.has_gs = 1;
        }
    }

    packet.vx_mps = static_cast<float>(plan.vx_mmps) / 1000.0f;
    packet.vy_mps = static_cast<float>(plan.vy_mmps) / 1000.0f;
    packet.vz_mps = static_cast<float>(plan.vz_mmps) / 1000.0f;
    packet.yaw_err_rad = static_cast<float>(plan.yaw_err_mrad) / 1000.0f;
    packet.yaw_rate_dps = static_cast<float>(plan.yaw_rate_mradps) * kMradToDeg;
    packet.lidar_valid = plan.lidar_valid ? 1u : 0u;
    packet.has_plan = 1;

    {
        std::lock_guard<std::mutex> lock(plan_mutex_);
        cached_plan_ = packet;
        has_plan_ = true;
    }

    out = packet;
    return true;
}

}  // namespace uav_ref
