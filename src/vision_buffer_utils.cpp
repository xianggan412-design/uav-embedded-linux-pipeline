#include "uav_ref/vision_buffer_utils.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

namespace uav_ref {

namespace {

uint64_t abs_diff_u64(uint64_t a, uint64_t b) {
    return (a > b) ? (a - b) : (b - a);
}

float compute_iou(const DetectionBox& a, const DetectionBox& b) {
    const float ix1 = std::max(a.x1, b.x1);
    const float iy1 = std::max(a.y1, b.y1);
    const float ix2 = std::min(a.x2, b.x2);
    const float iy2 = std::min(a.y2, b.y2);

    const float iw = std::max(0.0f, ix2 - ix1);
    const float ih = std::max(0.0f, iy2 - iy1);
    const float inter = iw * ih;

    const float area_a = std::max(0.0f, a.x2 - a.x1) * std::max(0.0f, a.y2 - a.y1);
    const float area_b = std::max(0.0f, b.x2 - b.x1) * std::max(0.0f, b.y2 - b.y1);
    const float denom = area_a + area_b - inter;
    return (denom > 1e-6f) ? (inter / denom) : 0.0f;
}

}  // namespace

YuvPixelFormat detect_yuv_format_by_size(uint32_t width,
                                         uint32_t height,
                                         std::size_t actual_data_bytes) {
    if (width == 0 || height == 0 || actual_data_bytes == 0) {
        return YuvPixelFormat::kUnknown;
    }

    const uint64_t pixels = static_cast<uint64_t>(width) * static_cast<uint64_t>(height);
    const uint64_t expected_420 = pixels * 3ULL / 2ULL;
    const uint64_t expected_422 = pixels * 2ULL;
    const uint64_t actual = static_cast<uint64_t>(actual_data_bytes);

    const uint64_t diff_420 = abs_diff_u64(actual, expected_420);
    const uint64_t diff_422 = abs_diff_u64(actual, expected_422);

    if (diff_420 < diff_422 && diff_420 * 100ULL < expected_420) {
        return YuvPixelFormat::kYuv420Sp;
    }
    if (diff_422 * 100ULL < expected_422) {
        return YuvPixelFormat::kYuv422PackedUyvy;
    }
    return YuvPixelFormat::kUnknown;
}

bool convert_uyvy_to_yuv422sp(uint32_t width,
                              uint32_t height,
                              const uint8_t* uyvy_src,
                              std::size_t src_bytes,
                              std::vector<uint8_t>& yuv422sp_dst) {
    if (uyvy_src == nullptr || width == 0 || height == 0 || (width % 2u) != 0u) {
        return false;
    }

    const std::size_t y_plane_bytes = static_cast<std::size_t>(width) * height;
    const std::size_t expected_bytes = y_plane_bytes * 2u;
    if (src_bytes < expected_bytes) {
        return false;
    }

    yuv422sp_dst.resize(expected_bytes);
    uint8_t* y_plane = yuv422sp_dst.data();
    uint8_t* uv_plane = yuv422sp_dst.data() + y_plane_bytes;

    // Input layout per 2 pixels: [U0, Y0, V0, Y1] -> Y plane: [Y0, Y1], UV plane: [U0, V0]
    const std::size_t pair_count = y_plane_bytes / 2u;
    for (std::size_t i = 0; i < pair_count; ++i) {
        const std::size_t src_idx = i * 4u;
        const std::size_t dst_idx = i * 2u;
        uv_plane[dst_idx] = uyvy_src[src_idx];
        y_plane[dst_idx] = uyvy_src[src_idx + 1u];
        uv_plane[dst_idx + 1u] = uyvy_src[src_idx + 2u];
        y_plane[dst_idx + 1u] = uyvy_src[src_idx + 3u];
    }

    return true;
}

ScopedPoolBuffer::ScopedPoolBuffer(int slot_id, ReleaseFn release_fn)
    : slot_id_(slot_id), held_(slot_id >= 0), release_fn_(std::move(release_fn)) {}

ScopedPoolBuffer::~ScopedPoolBuffer() {
    release();
}

ScopedPoolBuffer::ScopedPoolBuffer(ScopedPoolBuffer&& other) noexcept
    : slot_id_(other.slot_id_), held_(other.held_), release_fn_(std::move(other.release_fn_)) {
    other.slot_id_ = -1;
    other.held_ = false;
}

void ScopedPoolBuffer::release() {
    if (held_) {
        held_ = false;
        if (release_fn_) {
            release_fn_(slot_id_);
        }
    }
}

FixedDepthBufferPool::FixedDepthBufferPool(std::size_t depth)
    : in_use_(depth > 0 ? depth : 1, false) {}

bool FixedDepthBufferPool::acquire(int& slot_id_out) {
    for (std::size_t i = 0; i < in_use_.size(); ++i) {
        if (!in_use_[i]) {
            in_use_[i] = true;
            slot_id_out = static_cast<int>(i);
            return true;
        }
    }
    slot_id_out = -1;
    return false;
}

void FixedDepthBufferPool::release(int slot_id) {
    if (slot_id >= 0 && static_cast<std::size_t>(slot_id) < in_use_.size()) {
        in_use_[static_cast<std::size_t>(slot_id)] = false;
    }
}

std::size_t FixedDepthBufferPool::free_slots() const {
    std::size_t count = 0;
    for (bool used : in_use_) {
        if (!used) {
            ++count;
        }
    }
    return count;
}

float decode_detection_score(float raw_value, ScoreDecodeMode mode) {
    if (mode == ScoreDecodeMode::kRawMax) {
        return raw_value;
    }
    return 1.0f / (1.0f + std::exp(-raw_value));
}

std::vector<DetectionBox> apply_nms(std::vector<DetectionBox> boxes,
                                    float iou_threshold,
                                    bool class_agnostic) {
    std::sort(boxes.begin(), boxes.end(),
              [](const DetectionBox& a, const DetectionBox& b) { return a.score > b.score; });

    std::vector<bool> suppressed(boxes.size(), false);
    std::vector<DetectionBox> kept;
    kept.reserve(boxes.size());

    for (std::size_t i = 0; i < boxes.size(); ++i) {
        if (suppressed[i]) {
            continue;
        }
        kept.push_back(boxes[i]);
        for (std::size_t j = i + 1; j < boxes.size(); ++j) {
            if (suppressed[j]) {
                continue;
            }
            if (!class_agnostic && boxes[i].class_id != boxes[j].class_id) {
                continue;
            }
            if (compute_iou(boxes[i], boxes[j]) > iou_threshold) {
                suppressed[j] = true;
            }
        }
    }
    return kept;
}

}  // namespace uav_ref
