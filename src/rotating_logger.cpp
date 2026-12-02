#include "uav_ref/rotating_logger.hpp"

#include <sys/stat.h>

#include <iomanip>
#include <sstream>
#include <utility>

namespace uav_ref {

RotatingBinaryLogger::RotatingBinaryLogger(std::string output_dir,
                                           std::string file_prefix,
                                           uint64_t max_file_bytes)
    : output_dir_(std::move(output_dir)),
      file_prefix_(std::move(file_prefix)),
      max_file_bytes_(max_file_bytes > 0 ? max_file_bytes : kDefaultMaxFileBytes) {
    ::mkdir(output_dir_.c_str(), 0755);
}

RotatingBinaryLogger::~RotatingBinaryLogger() {
    close();
}

bool RotatingBinaryLogger::open_next_file_locked() {
    if (stream_.is_open()) {
        stream_.flush();
        stream_.close();
    }

    std::ostringstream oss;
    oss << output_dir_ << "/" << file_prefix_ << "_"
        << std::setw(4) << std::setfill('0') << file_sequence_++ << ".bin";
    const std::string path = oss.str();

    stream_.open(path, std::ios::binary | std::ios::out | std::ios::trunc);
    if (!stream_.is_open()) {
        return false;
    }

    current_file_bytes_ = 0;
    created_files_.push_back(path);
    return true;
}

bool RotatingBinaryLogger::append_record(int64_t timestamp_ms,
                                         const void* payload,
                                         uint32_t payload_len) {
    if (payload_len > 0 && payload == nullptr) {
        return false;
    }

    const uint64_t record_bytes =
        sizeof(timestamp_ms) + sizeof(payload_len) + static_cast<uint64_t>(payload_len);

    std::lock_guard<std::mutex> lock(mutex_);
    if (!stream_.is_open() ||
        (current_file_bytes_ > 0 && current_file_bytes_ + record_bytes > max_file_bytes_)) {
        if (!open_next_file_locked()) {
            return false;
        }
    }

    stream_.write(reinterpret_cast<const char*>(&timestamp_ms), sizeof(timestamp_ms));
    stream_.write(reinterpret_cast<const char*>(&payload_len), sizeof(payload_len));
    if (payload_len > 0) {
        stream_.write(reinterpret_cast<const char*>(payload), payload_len);
    }

    if (!stream_.good()) {
        return false;
    }

    current_file_bytes_ += record_bytes;
    ++total_records_;
    return true;
}

void RotatingBinaryLogger::flush() {
    std::lock_guard<std::mutex> lock(mutex_);
    if (stream_.is_open()) {
        stream_.flush();
    }
}

void RotatingBinaryLogger::close() {
    std::lock_guard<std::mutex> lock(mutex_);
    if (stream_.is_open()) {
        stream_.flush();
        stream_.close();
    }
}

std::vector<std::string> RotatingBinaryLogger::created_files() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return created_files_;
}

uint64_t RotatingBinaryLogger::total_records_written() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return total_records_;
}

}  // namespace uav_ref
