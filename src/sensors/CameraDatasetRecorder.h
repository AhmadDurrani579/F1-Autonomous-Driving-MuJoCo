#pragma once

#include <atomic>
#include <cmath>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <limits>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace f1 {

// Writes RGB frames on a background thread. A fresh session directory is
// required; existing datasets are never reused or overwritten.
class CameraDatasetRecorder {
public:
    struct Stats {
        std::uint64_t accepted, dropped, rejected, written, failed;
    };

    CameraDatasetRecorder(const std::filesystem::path& session,
                          int width, int height, std::size_t capacity = 2)
        : session_(session), width_(width), height_(height), capacity_(capacity) {
        if (width <= 0 || height <= 0 || capacity == 0 || capacity > 64) {
            throw std::invalid_argument("Invalid recorder configuration");
        }
        const auto w = static_cast<std::size_t>(width);
        const auto h = static_cast<std::size_t>(height);
        if (w > std::numeric_limits<std::size_t>::max() / 3 / h) {
            throw std::invalid_argument("Image dimensions overflow");
        }
        expectedBytes_ = w * h * 3;
        if (!std::filesystem::create_directory(session_)) {
            throw std::runtime_error("Session directory already exists");
        }
        manifest_.open(session_ / "frames.csv", std::ios::out);
        if (!manifest_) throw std::runtime_error("Cannot open frame manifest");
        manifest_ << "file,sequence,simulation_time,width,height\n";
        manifest_.flush();
        if (!manifest_) throw std::runtime_error("Cannot write frame manifest");
        worker_ = std::thread(&CameraDatasetRecorder::run, this);
    }

    CameraDatasetRecorder(const CameraDatasetRecorder&) = delete;
    CameraDatasetRecorder& operator=(const CameraDatasetRecorder&) = delete;
    ~CameraDatasetRecorder() { stop(); }

    // Never waits for the queue mutex. Copying the RGB frame still takes time.
    bool submit(const std::vector<std::uint8_t>& pixels, double timestamp,
                std::uint64_t sequence) noexcept {
        if (pixels.size() != expectedBytes_ || !std::isfinite(timestamp) || timestamp < 0) {
            ++rejected_;
            return false;
        }
        try {
            std::unique_lock<std::mutex> lock(mutex_, std::try_to_lock);
            if (!lock.owns_lock()) { ++dropped_; return false; }
            if (stopping_) { ++rejected_; return false; }
            if (queue_.size() >= capacity_) { ++dropped_; return false; }
            const auto id = nextId_;
            queue_.push_back(Frame{pixels, timestamp, sequence, id});
            ++nextId_;
            ++accepted_;
            lock.unlock();
            cv_.notify_one();
            return true;
        } catch (...) {
            ++rejected_;
            return false;
        }
    }

    // Call on shutdown, not on the render path: this drains pending writes.
    void stop() {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            stopping_ = true;
        }
        cv_.notify_one();
        if (worker_.joinable()) worker_.join();
    }

    Stats stats() const noexcept {
        return {accepted_.load(), dropped_.load(), rejected_.load(),
                written_.load(), failed_.load()};
    }

private:
    struct Frame {
        std::vector<std::uint8_t> pixels;
        double timestamp;
        std::uint64_t sequence, id;
    };

    void run() noexcept {
        for (;;) {
            Frame frame;
            {
                std::unique_lock<std::mutex> lock(mutex_);
                cv_.wait(lock, [this] { return stopping_ || !queue_.empty(); });
                if (queue_.empty() && stopping_) break;
                frame = std::move(queue_.front());
                queue_.pop_front();
            }
            try {
                const auto name = "frame_" + std::to_string(frame.id) + ".ppm";
                std::ofstream out(session_ / name, std::ios::binary | std::ios::out);
                out << "P6\n" << width_ << ' ' << height_ << "\n255\n";
                out.write(reinterpret_cast<const char*>(frame.pixels.data()),
                          static_cast<std::streamsize>(frame.pixels.size()));
                out.close();
                if (!out) { ++failed_; continue; }
                manifest_ << name << ',' << frame.sequence << ','
                          << std::setprecision(17) << frame.timestamp << ','
                          << width_ << ',' << height_ << '\n';
                manifest_.flush();
                if (!manifest_) { ++failed_; continue; }
                ++written_;
            } catch (...) { ++failed_; }
        }
    }

    std::filesystem::path session_;
    int width_, height_;
    std::size_t capacity_, expectedBytes_ = 0;
    std::ofstream manifest_;
    std::mutex mutex_;
    std::condition_variable cv_;
    std::deque<Frame> queue_;
    std::thread worker_;
    bool stopping_ = false;
    std::uint64_t nextId_ = 1;
    std::atomic<std::uint64_t> accepted_{0}, dropped_{0}, rejected_{0}, written_{0}, failed_{0};
};
}  // namespace f1
