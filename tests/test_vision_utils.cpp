#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <vector>

#include "uav_ref/vision_buffer_utils.hpp"

using namespace uav_ref;

#define REQUIRE(cond)                                                                           \
    do {                                                                                        \
        if (!(cond)) {                                                                          \
            std::cerr << "[FAIL] " << __FILE__ << ":" << __LINE__ << ": " << #cond << "\n";     \
            std::abort();                                                                       \
        }                                                                                       \
    } while (0)

namespace {

void test_yuv_size_detection_and_uyvy_conversion() {
    // 1920x1080 UYVY frame = 4,147,200 bytes -> detected as YUV422 regardless of private enum
    REQUIRE(detect_yuv_format_by_size(1920, 1080, 1920u * 1080u * 2u) ==
            YuvPixelFormat::kYuv422PackedUyvy);
    REQUIRE(detect_yuv_format_by_size(1920, 1080, 1920u * 1080u * 3u / 2u) ==
            YuvPixelFormat::kYuv420Sp);

    // 4x2 UYVY pixel block (8 pixels = 16 bytes) -> verify Y plane and UV plane layout
    const std::vector<uint8_t> uyvy = {
        10, 100, 20, 101,   30, 102, 40, 103,
        50, 104, 60, 105,   70, 106, 80, 107,
    };
    std::vector<uint8_t> sp;
    REQUIRE(convert_uyvy_to_yuv422sp(4, 2, uyvy.data(), uyvy.size(), sp));
    REQUIRE(sp.size() == 16);

    // First 8 bytes: Y plane [100..107]; next 8 bytes: UV plane [10,20,30,40,50,60,70,80]
    for (std::size_t i = 0; i < 8; ++i) {
        REQUIRE(sp[i] == static_cast<uint8_t>(100 + i));
    }
    for (std::size_t i = 0; i < 8; ++i) {
        REQUIRE(sp[8 + i] == static_cast<uint8_t>((i + 1) * 10));
    }

    // Odd width must be rejected (2-byte alignment invariant for YUV422 hardware preprocessing)
    REQUIRE(!convert_uyvy_to_yuv422sp(3, 2, uyvy.data(), uyvy.size(), sp));
}

void test_five_slot_mbuf_pool_immediate_release() {
    FixedDepthBufferPool pool(5);
    const std::vector<uint8_t> dummy_uyvy(16, 0x80u);

    // Stream 25 consecutive frames through a depth-5 ring pool with immediate RAII release
    // right after UYVY extraction (before simulated NPU inference). Pool must NEVER exhaust.
    for (int frame = 0; frame < 25; ++frame) {
        int slot = -1;
        REQUIRE(pool.acquire(slot));
        ScopedPoolBuffer guard(slot, [&](int id) { pool.release(id); });

        std::vector<uint8_t> converted;
        REQUIRE(convert_uyvy_to_yuv422sp(4, 2, dummy_uyvy.data(), dummy_uyvy.size(), converted));

        // Release upstream zero-copy buffer immediately before heavy inference
        guard.release();
        REQUIRE(!guard.is_held());
        REQUIRE(pool.free_slots() == 5);
    }
}

void test_double_sigmoid_regression_and_nms() {
    // Model whose .om graph already applies Sigmoid outputs probability 0.85 directly:
    // - raw_max preserves 0.85
    // - mistakenly applying Sigmoid a second time pushes 0.0 -> 0.50 and 0.85 -> 0.70 (false positives!)
    const float prob = 0.85f;
    REQUIRE(std::fabs(decode_detection_score(prob, ScoreDecodeMode::kRawMax) - 0.85f) < 1e-6f);
    REQUIRE(std::fabs(decode_detection_score(0.0f, ScoreDecodeMode::kSigmoidIndep) - 0.5f) < 1e-6f);

    // Class-agnostic NMS suppresses overlapping duplicate across different classes
    std::vector<DetectionBox> boxes = {
        {10.0f, 10.0f, 50.0f, 50.0f, 0.92f, 0},
        {12.0f, 12.0f, 52.0f, 52.0f, 0.75f, 1},  // High IoU overlap -> suppressed
        {100.0f, 100.0f, 140.0f, 140.0f, 0.80f, 2},
    };
    const auto kept = apply_nms(boxes, 0.35f, true);
    REQUIRE(kept.size() == 2);
    REQUIRE(kept[0].class_id == 0);
    REQUIRE(kept[1].class_id == 2);
}

}  // namespace

int main() {
    test_yuv_size_detection_and_uyvy_conversion();
    test_five_slot_mbuf_pool_immediate_release();
    test_double_sigmoid_regression_and_nms();
    std::cout << "[PASS] test_vision_utils (UYVY->YUV422SP, 5-slot MBUF pool & NMS verified)\n";
    return 0;
}
