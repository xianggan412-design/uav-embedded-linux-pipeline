#ifndef UAV_REF_DROP_OLDEST_QUEUE_HPP
#define UAV_REF_DROP_OLDEST_QUEUE_HPP

#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <mutex>
#include <utility>

namespace uav_ref {

/// Anti-backpressure bounded queue for real-time perception pipelines (e.g., 10 Hz LiDAR).
/// Prioritizes freshness over completeness: when full, evicts the oldest queued frame so
/// downstream obstacle tracking never accumulates stale latency under processing spikes.
template <typename T>
class DropOldestQueue {
public:
    explicit DropOldestQueue(std::size_t capacity)
        : capacity_(capacity > 0 ? capacity : 1) {}

    /// Pushes item by move. Returns true if an older item had to be evicted.
    bool push(T item) {
        bool evicted = false;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (closed_) {
                return false;
            }
            if (queue_.size() >= capacity_) {
                queue_.pop_front();
                ++dropped_count_;
                evicted = true;
            }
            queue_.push_back(std::move(item));
            ++received_count_;
        }
        cv_.notify_one();
        return evicted;
    }

    /// Blocks until an item is available or the queue is closed and drained.
    bool wait_pop(T& out) {
        std::unique_lock<std::mutex> lock(mutex_);
        cv_.wait(lock, [this]() { return closed_ || !queue_.empty(); });
        if (queue_.empty()) {
            return false;
        }
        out = std::move(queue_.front());
        queue_.pop_front();
        return true;
    }

    /// Closes queue and wakes all waiting consumers cleanly.
    void close() {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            closed_ = true;
        }
        cv_.notify_all();
    }

    std::size_t size() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return queue_.size();
    }

    uint64_t received_count() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return received_count_;
    }

    uint64_t dropped_count() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return dropped_count_;
    }

private:
    std::size_t capacity_;
    mutable std::mutex mutex_;
    std::condition_variable cv_;
    std::deque<T> queue_;
    bool closed_ = false;
    uint64_t received_count_ = 0;
    uint64_t dropped_count_ = 0;
};

/// Sliding-window latency tracker (e.g., last 10 frames) for real-time observability.
class SlidingWindowLatencyStats {
public:
    explicit SlidingWindowLatencyStats(std::size_t window_size = 10)
        : window_size_(window_size > 0 ? window_size : 1) {}

    void add_sample_ms(double elapsed_ms) {
        samples_.push_back(elapsed_ms);
        if (samples_.size() > window_size_) {
            samples_.pop_front();
        }
    }

    double average_ms() const {
        if (samples_.empty()) {
            return 0.0;
        }
        double sum = 0.0;
        for (double v : samples_) {
            sum += v;
        }
        return sum / static_cast<double>(samples_.size());
    }

    double max_ms() const {
        if (samples_.empty()) {
            return 0.0;
        }
        double peak = samples_.front();
        for (double v : samples_) {
            if (v > peak) {
                peak = v;
            }
        }
        return peak;
    }

    std::size_t count() const { return samples_.size(); }

private:
    std::size_t window_size_;
    std::deque<double> samples_;
};

}  // namespace uav_ref

#endif  // UAV_REF_DROP_OLDEST_QUEUE_HPP
