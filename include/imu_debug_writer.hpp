#pragma once
#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <fstream>
#include <iomanip>
#include <locale>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

// Only numeric snapshots enter this bounded queue. CSV formatting and disk I/O
// belong exclusively to the writer thread, never to the FTDI producer.
class ImuDebugWriter {
public:
    struct Record {
        std::int64_t session = 0;
        std::uint64_t revision = 0;
        unsigned cycle = 0, sensor = 0;
        double time = 0, dt = 0, unchanged = 0;
        int k = 0;
        bool valid = false, calibrated = false, orientation = false;
        std::array<unsigned, 18> bytes{};
        std::array<double, 30> vectors{};
        double norm = 0, smoothNorm = 0;
        std::array<char, 512> error{};
    };
    explicit ImuDebugWriter(const char* path = "imu_debug.csv", bool timing = false)
        : path_(path), timing_(timing), queue_(new std::array<Record, 2048>), worker_([this] { run(); }) {}
    ~ImuDebugWriter() { stop(); }
    bool push(const Record& record) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (stopping_ || failed_) return false;
        if (count_ == queue_->size()) { ++dropped_; return false; }
        (*queue_)[(head_ + count_) % queue_->size()] = record;
        ++count_;
        if (count_ == 1 || count_ >= 128) wake_.notify_one();
        return true;
    }
    void flush() {
        std::lock_guard<std::mutex> lock(mutex_);
        flush_ = true; wake_.notify_one();
    }
    void stop() {
        { std::lock_guard<std::mutex> lock(mutex_); stopping_ = true; wake_.notify_one(); }
        if (worker_.joinable()) worker_.join();
    }
    bool failed() const { return failed_.load(); }
    unsigned long long dropped() const { return dropped_.load(); }
private:
    static void header(std::ostream& out) {
        out << "session_unix_ms,online_revision,cycle,time_ms,sensor,read_ok,dt_ms,k,calibrated,orientation_ok,mag_unchanged_ms";
        for (const char* group : {"mag_bytes", "motion_bytes"})
            for (int i = 0; i < (group[0] == 'm' && group[1] == 'a' ? 6 : 12); ++i) out << ',' << group << i;
        for (const char* group : {"raw_robot", "mag_scaled", "center", "radii", "mag_calibrated",
                "mag_kalman", "mag_kalman_calibrated", "accel_g", "gyro_dps", "orientation_deg"})
            for (const char* axis : {"x", "y", "z"}) out << ',' << group << '_' << axis;
        out << ",mag_norm,mag_kalman_norm,error\n";
    }
    static void row(std::ostream& out, const Record& r) {
        const char* names[] = {"base", "neck", "head"};
        out << r.session << ',' << r.revision << ',' << r.cycle << ',' << r.time << ','
            << names[r.sensor] << ',' << r.valid << ',' << r.dt << ',' << r.k << ','
            << r.calibrated << ',' << r.orientation << ',' << r.unchanged;
        for (auto v : r.bytes) out << ',' << v;
        for (auto v : r.vectors) out << ',' << v;
        out << ',' << r.norm << ',' << r.smoothNorm << ",\"";
        for (char c : r.error) {
            if (!c) break;
            out << ((c == '"' || c == '\r' || c == '\n') ? ' ' : c);
        }
        out << "\"\n";
    }
    void run() noexcept {
        try {
            std::ofstream file;
            std::array<Record, 128> batch;
            for (;;) {
                size_t n;
                bool finish;
                {
                    std::unique_lock<std::mutex> lock(mutex_);
                    // When diagnostics are disabled and the queue is empty,
                    // sleep without a periodic wakeup or file flush.
                    wake_.wait(lock, [this] { return stopping_ || flush_ || count_ != 0; });
                    wake_.wait_for(lock, std::chrono::seconds(1), [this] { return stopping_ || flush_ || count_ >= 128; });
                    n = std::min(count_, batch.size());
                    for (size_t i = 0; i < n; ++i) batch[i] = (*queue_)[(head_ + i) % queue_->size()];
                    head_ = (head_ + n) % queue_->size(); count_ -= n;
                    finish = stopping_ && count_ == 0;
                    if (count_ == 0) flush_ = false;
                }
                if (n && !file.is_open()) {
                    std::ifstream existing(path_, std::ios::binary | std::ios::ate);
                    const bool needsHeader = !existing || existing.tellg() == std::streampos(0);
                    existing.close();
                    file.open(path_, std::ios::app);
                    file.imbue(std::locale::classic()); file << std::setprecision(10);
                    if (needsHeader) {
                        if (timing_) file << "session_unix_ms,online_revision,cycle,time_ms,operation,cs_options,register_address,bytes_requested,status,duration_ms\n";
                        else header(file);
                    }
                }
                for (size_t i = 0; i < n; ++i) {
                    const auto& r = batch[i];
                    if (timing_) file << r.session << ',' << r.revision << ',' << r.cycle << ',' << r.time
                        << ',' << r.error.data() << ',' << r.bytes[0] << ',' << r.bytes[1] << ',' << r.bytes[2]
                        << ',' << r.bytes[3] << ',' << r.dt << '\n';
                    else row(file, r);
                }
                if (file.is_open()) {
                    file.flush();
                    if (!file) { failed_ = true; return; }
                } else if (n) { failed_ = true; return; }
                if (finish) {
                    if (file.is_open()) { file.close(); if (!file) failed_ = true; }
                    return;
                }
            }
        } catch (...) { failed_ = true; }
    }
    const std::string path_;
    const bool timing_;
    std::unique_ptr<std::array<Record, 2048>> queue_;
    std::mutex mutex_;
    std::condition_variable wake_;
    size_t head_ = 0, count_ = 0;
    bool stopping_ = false, flush_ = false;
    std::atomic<bool> failed_{false};
    std::atomic<unsigned long long> dropped_{0};
    std::thread worker_;
};
