#ifndef UAV_REF_ROTATING_LOGGER_HPP
#define UAV_REF_ROTATING_LOGGER_HPP

#include <cstddef>
#include <cstdint>
#include <fstream>
#include <mutex>
#include <string>
#include <vector>

namespace uav_ref {

/// Thread-safe binary flight black-box logger with automatic file size rotation.
/// Record layout: [int64_t timestamp_ms][uint32_t payload_len][payload bytes].
/// Production default rotation size is 300 MB; configurable for testing.
class RotatingBinaryLogger {
public:
    static constexpr uint64_t kDefaultMaxFileBytes = 300ULL * 1024ULL * 1024ULL;

    RotatingBinaryLogger(std::string output_dir,
                         std::string file_prefix = "flight_log",
                         uint64_t max_file_bytes = kDefaultMaxFileBytes);
    ~RotatingBinaryLogger();

    RotatingBinaryLogger(const RotatingBinaryLogger&) = delete;
    RotatingBinaryLogger& operator=(const RotatingBinaryLogger&) = delete;

    /// Appends one timestamped binary record, rotating to a new file if size threshold is reached.
    bool append_record(int64_t timestamp_ms, const void* payload, uint32_t payload_len);

    void flush();
    void close();

    std::vector<std::string> created_files() const;
    uint64_t total_records_written() const;

private:
    bool open_next_file_locked();

    std::string output_dir_;
    std::string file_prefix_;
    uint64_t max_file_bytes_;

    mutable std::mutex mutex_;
    std::ofstream stream_;
    uint64_t current_file_bytes_ = 0;
    uint32_t file_sequence_ = 0;
    uint64_t total_records_ = 0;
    std::vector<std::string> created_files_;
};

}  // namespace uav_ref

#endif  // UAV_REF_ROTATING_LOGGER_HPP
