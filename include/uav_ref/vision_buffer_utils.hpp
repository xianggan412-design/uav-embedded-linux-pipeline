#ifndef UAV_REF_VISION_BUFFER_UTILS_HPP
#define UAV_REF_VISION_BUFFER_UTILS_HPP

#include <cstddef>
#include <cstdint>
#include <functional>
#include <vector>

namespace uav_ref {

enum class YuvPixelFormat : uint8_t {
    kUnknown = 0,
    kYuv420Sp,
    kYuv422PackedUyvy,
};

/// Infers true pixel layout from actual frame byte count (<1% tolerance),
/// bypassing non-standard vendor private enum values (e.g., 1004).
YuvPixelFormat detect_yuv_format_by_size(uint32_t width,
                                         uint32_t height,
                                         std::size_t actual_data_bytes);

/// Converts packed UYVY (U0 Y0 V0 Y1) to semi-planar YUV422SP (Y plane followed by UV plane).
/// Requires 2-byte aligned width.
bool convert_uyvy_to_yuv422sp(uint32_t width,
                              uint32_t height,
                              const uint8_t* uyvy_src,
                              std::size_t src_bytes,
                              std::vector<uint8_t>& yuv422sp_dst);

/// RAII handle representing a zero-copy buffer borrowed from a small fixed-depth ring pool
/// (e.g., 5-slot camera MBUF pool). Calling release() immediately after pixel extraction
/// guarantees upstream camera producers never stall even on early error returns.
class ScopedPoolBuffer {
public:
    using ReleaseFn = std::function<void(int slot_id)>;

    ScopedPoolBuffer(int slot_id, ReleaseFn release_fn);
    ~ScopedPoolBuffer();

    ScopedPoolBuffer(const ScopedPoolBuffer&) = delete;
    ScopedPoolBuffer& operator=(const ScopedPoolBuffer&) = delete;
    ScopedPoolBuffer(ScopedPoolBuffer&& other) noexcept;

    void release();
    bool is_held() const { return held_; }
    int slot_id() const { return slot_id_; }

private:
    int slot_id_ = -1;
    bool held_ = false;
    ReleaseFn release_fn_;
};

/// Fixed-depth ring pool model illustrating zero-copy slot exhaustion & immediate-release fix.
class FixedDepthBufferPool {
public:
    explicit FixedDepthBufferPool(std::size_t depth = 5);

    /// Acquires an available slot, or returns slot_id = -1 if pool is exhausted.
    bool acquire(int& slot_id_out);
    void release(int slot_id);
    std::size_t free_slots() const;

private:
    std::vector<bool> in_use_;
};

enum class ScoreDecodeMode : uint8_t {
    kRawMax,       ///< Model output already passed through Sigmoid inside .om graph
    kSigmoidIndep, ///< Raw logits requiring host-side Sigmoid activation
};

struct DetectionBox {
    float x1 = 0.0f;
    float y1 = 0.0f;
    float x2 = 0.0f;
    float y2 = 0.0f;
    float score = 0.0f;
    int class_id = -1;
};

/// Decodes class confidence according to model export graph (avoiding double-sigmoid saturation).
float decode_detection_score(float raw_value, ScoreDecodeMode mode);

/// Class-agnostic or per-class Non-Maximum Suppression.
std::vector<DetectionBox> apply_nms(std::vector<DetectionBox> boxes,
                                    float iou_threshold,
                                    bool class_agnostic = true);

}  // namespace uav_ref

#endif  // UAV_REF_VISION_BUFFER_UTILS_HPP
