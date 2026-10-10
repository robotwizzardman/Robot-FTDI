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

// One row per ESP exchange. Same scheme as ImuDebugWriter: the FTDI thread only
// copies numeric snapshots into a bounded queue; formatting and disk I/O belong
// exclusively to the writer thread.
class EspDebugWriter {
public:
    struct Record {
        std::int64_t session = 0;
        std::uint64_t revision = 0;
        unsigned cycle = 0;
        double time = 0;
        int board = 0;          // 0: eye, 1: neck
        int phase = 0;          // esp_safety::Link::Phase after processing the reply
        bool transferred = false;
        unsigned status = 0;    // FT_STATUS of the transfer
        std::uint8_t txRequests = 0, txSequence = 0, txZero = 0, txJog = 0;
        std::array<std::uint8_t, 8> rxFlags{};
        bool pairOk = false, crcOk = false;
        std::array<float, 8> txMotor{}, rxPosition{}; // rxPosition: encoder[0..5], analog[0..1]
        std::array<char, 256> event{};
    };
    explicit EspDebugWriter(const char* path = "esp_debug.csv")
        : path_(path), queue_(new std::array<Record, 2048>), worker_([this] { run(); }) {}
    ~EspDebugWriter() { stop(); }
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
        out << "session_unix_ms,online_revision,cycle,time_ms,board,phase,transferred,ft_status,"
               "tx_requests,tx_seq,tx_zero,tx_jog";
        for (int i = 0; i < 8; ++i) out << ",rx_flags" << i;
        out << ",pair_ok,crc_ok";
        for (int i = 0; i < 8; ++i) out << ",tx_motor" << i;
        for (int i = 0; i < 8; ++i) out << ",rx_pos" << i;
        out << ",event\n";
    }
    static void hex(std::ostream& out, unsigned v) {
        const char* digits = "0123456789ABCDEF";
        out << ',' << digits[(v >> 4) & 15] << digits[v & 15];
    }
    static void row(std::ostream& out, const Record& r) {
        const char* boards[] = {"eye", "neck"};
        const char* phases[] = {"Resetting", "Synchronizing", "Ready", "Fault"};
        out << r.session << ',' << r.revision << ',' << r.cycle << ',' << r.time << ','
            << boards[r.board & 1] << ',' << phases[std::clamp(r.phase, 0, 3)] << ','
            << r.transferred << ',' << r.status;
        hex(out, r.txRequests); hex(out, r.txSequence); hex(out, r.txZero); hex(out, r.txJog);
        for (auto v : r.rxFlags) hex(out, v);
        out << ',' << r.pairOk << ',' << r.crcOk;
        for (auto v : r.txMotor) out << ',' << v;
        for (auto v : r.rxPosition) out << ',' << v;
        out << ",\"";
        for (char c : r.event) {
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
                    if (needsHeader) header(file);
                }
                for (size_t i = 0; i < n; ++i) row(file, batch[i]);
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
    std::unique_ptr<std::array<Record, 2048>> queue_;
    std::mutex mutex_;
    std::condition_variable wake_;
    size_t head_ = 0, count_ = 0;
    bool stopping_ = false, flush_ = false;
    std::atomic<bool> failed_{false};
    std::atomic<unsigned long long> dropped_{0};
    std::thread worker_;
};
