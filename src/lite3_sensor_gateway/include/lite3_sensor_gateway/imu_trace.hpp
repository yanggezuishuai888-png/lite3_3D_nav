#pragma once

#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdio>
#include <cstdlib>
#include <initializer_list>
#include <memory>
#include <mutex>
#include <thread>

namespace lite3_gateway {

class ImuTrace {
public:
  enum Lane { Input, Send, Receive, Publish, LaneCount };

  ImuTrace(const char *env, std::initializer_list<Lane> lanes) {
    const auto *path = std::getenv(env);
    if (!path || !*path)
      return;
    for (const auto lane : lanes)
      rings_[lane] = std::make_unique<Ring>();
    file_ = std::fopen(path, "wx");
    if (!file_) {
      std::perror(path);
      return;
    }
    try {
      writer_ = std::thread([this] { write(); });
    } catch (...) {
      std::fclose(file_);
      file_ = nullptr;
      std::fprintf(stderr, "Could not start IMU trace writer: %s\n", path);
    }
  }

  // The owner stops producers before destruction. Each lane has one producer.
  ~ImuTrace() {
    if (!file_)
      return;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      stopping_ = true;
    }
    wake_.notify_one();
    writer_.join();
    const bool failed = std::ferror(file_);
    if (std::fclose(file_) != 0 || failed)
      std::fputs("Could not finish writing IMU trace\n", stderr);
  }

  bool enabled() const noexcept { return file_ != nullptr; }

  // Stage names are string literals. No allocation, locks or disk I/O on this path.
  void record(Lane lane, const char *stage, uint64_t session, uint64_t sequence,
              uint64_t raw_ns, uint64_t source_ns, uint64_t value = 0,
              uint64_t detail = 0) noexcept {
    if (!enabled())
      return;
    auto &ring = *rings_[lane];
    const auto head = ring.head.load(std::memory_order_relaxed);
    if (head >= kMaxRows) {
      if (!ring.limited.load(std::memory_order_relaxed))
        ring.limited.store(true, std::memory_order_relaxed);
      return;
    }
    if (head - ring.tail.load(std::memory_order_acquire) >= kCapacity) {
      ring.dropped.fetch_add(1, std::memory_order_relaxed);
      return;
    }
    const auto now = std::chrono::steady_clock::now().time_since_epoch();
    ring.rows[head % kCapacity] = {
        stage, static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(now).count()),
        session, sequence, raw_ns, source_ns, value, detail};
    ring.head.store(head + 1, std::memory_order_release);
  }

  template <class Envelope>
  void record(Lane lane, const char *stage, const Envelope &env, uint64_t value = 0,
              uint64_t detail = 0) noexcept {
    record(lane, stage, env.session, env.sequence, env.raw_source_ns, env.source_ns, value, detail);
  }

private:
  static constexpr size_t kCapacity = 8192;
  static constexpr size_t kMaxRows = 240000;
  struct Row {
    const char *stage;
    uint64_t mono, session, sequence, raw, source, value, detail;
  };
  struct Ring {
    std::array<Row, kCapacity> rows;
    std::atomic<size_t> head{0}, tail{0}, dropped{0};
    std::atomic<bool> limited{false};
  };

  void write() {
    std::fputs("stage,mono_ns,session,sequence,raw_ns,source_ns,value,detail\n", file_);
    for (;;) {
      bool stopping;
      {
        std::unique_lock<std::mutex> lock(mutex_);
        wake_.wait_for(lock, std::chrono::seconds(1), [this] { return stopping_; });
        stopping = stopping_;
      }
      for (size_t lane = 0; lane < rings_.size(); ++lane) {
        const auto &ring = rings_[lane];
        if (!ring)
          continue;
        const auto head = ring->head.load(std::memory_order_acquire);
        auto tail = ring->tail.load(std::memory_order_relaxed);
        while (tail < head) {
          const auto &row = ring->rows[tail++ % kCapacity];
          std::fprintf(file_, "%s,%llu,%llu,%llu,%llu,%llu,%llu,%llu\n",
                       row.stage, number(row.mono), number(row.session), number(row.sequence),
                       number(row.raw), number(row.source), number(row.value), number(row.detail));
        }
        ring->tail.store(tail, std::memory_order_release);
        const auto dropped = ring->dropped.load(std::memory_order_relaxed);
        const auto limited = ring->limited.load(std::memory_order_relaxed);
        if (stopping || dropped != last_dropped_[lane] || limited != last_limited_[lane])
          std::fprintf(file_, "# lane=%zu rows=%zu dropped=%zu limited=%d\n",
                       lane, head, dropped, limited);
        last_dropped_[lane] = dropped;
        last_limited_[lane] = limited;
      }
      if (std::fflush(file_) != 0) {
        std::fputs("Could not flush IMU trace\n", stderr);
        return;
      }
      if (stopping)
        return;
    }
  }

  static unsigned long long number(uint64_t value) { return value; }

  std::array<std::unique_ptr<Ring>, LaneCount> rings_;
  std::array<size_t, LaneCount> last_dropped_{};
  std::array<bool, LaneCount> last_limited_{};
  std::FILE *file_ = nullptr;
  std::mutex mutex_;
  std::condition_variable wake_;
  bool stopping_ = false;
  std::thread writer_;
};

} // namespace lite3_gateway
