#include <unistd.h>

#include <cassert>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <iostream>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "uav_ref/drop_oldest_queue.hpp"
#include "uav_ref/rotating_logger.hpp"

using namespace uav_ref;

namespace {

void test_drop_oldest_queue_and_sliding_stats() {
    // Move-only payload type mimicking point-cloud smart pointers
    DropOldestQueue<std::unique_ptr<int>> queue(2);

    assert(!queue.push(std::unique_ptr<int>(new int(1))));
    assert(!queue.push(std::unique_ptr<int>(new int(2))));
    // Pushing 3 and 4 must evict oldest frames (1 and 2), keeping fresh frames (3 and 4).
    assert(queue.push(std::unique_ptr<int>(new int(3))));
    assert(queue.push(std::unique_ptr<int>(new int(4))));

    assert(queue.received_count() == 4);
    assert(queue.dropped_count() == 2);
    assert(queue.size() == 2);

    std::unique_ptr<int> item;
    assert(queue.wait_pop(item) && *item == 3);
    assert(queue.wait_pop(item) && *item == 4);

    // Consumer waiting on empty queue must wake cleanly when close() is called.
    std::thread consumer([&]() {
        std::unique_ptr<int> dummy;
        const bool ok = queue.wait_pop(dummy);
        assert(!ok);
    });
    queue.close();
    consumer.join();

    // Verify 10-frame sliding-window latency statistics
    SlidingWindowLatencyStats stats(3);
    stats.add_sample_ms(50.0);
    stats.add_sample_ms(60.0);
    stats.add_sample_ms(70.0);
    stats.add_sample_ms(97.0);  // Evicts 50.0 -> window is {60, 70, 97}
    assert(stats.count() == 3);
    assert(std::fabs(stats.max_ms() - 97.0) < 1e-6);
    assert(std::fabs(stats.average_ms() - (227.0 / 3.0)) < 1e-6);
}

void test_rotating_binary_logger() {
    const std::string dir = "/tmp/uav_ref_logger_test_" + std::to_string(::getpid());

    // Use small 128-byte threshold in test to verify rotation across multiple files.
    // Production default is RotatingBinaryLogger::kDefaultMaxFileBytes (300 MB).
    std::vector<std::string> files;
    {
        RotatingBinaryLogger logger(dir, "flight_log", 128);
        const std::vector<uint8_t> rec(40, 0x5Au);  // Each record = 8 + 4 + 40 = 52 bytes
        for (int i = 0; i < 5; ++i) {
            assert(logger.append_record(1700000000000LL + i * 10, rec.data(),
                                        static_cast<uint32_t>(rec.size())));
        }
        logger.flush();
        files = logger.created_files();
        assert(logger.total_records_written() == 5);
        // 2 records (104B) fit in file 0, 2 in file 1, 1 in file 2 -> 3 rotated files
        assert(files.size() == 3);
    }

    // Verify binary readback of first record in file 0
    std::ifstream in(files[0], std::ios::binary);
    assert(in.is_open());
    int64_t ts = 0;
    uint32_t len = 0;
    in.read(reinterpret_cast<char*>(&ts), sizeof(ts));
    in.read(reinterpret_cast<char*>(&len), sizeof(len));
    assert(ts == 1700000000000LL);
    assert(len == 40u);
    in.close();

    // Clean up temporary files
    for (const auto& f : files) {
        ::unlink(f.c_str());
    }
    ::rmdir(dir.c_str());
}

}  // namespace

int main() {
    test_drop_oldest_queue_and_sliding_stats();
    test_rotating_binary_logger();
    std::cout << "[PASS] test_queue_and_logger (Drop-Oldest queue & rotating binary log verified)\n";
    return 0;
}
