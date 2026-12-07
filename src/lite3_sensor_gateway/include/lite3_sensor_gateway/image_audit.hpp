#pragma once

#include "lite3_sensor_gateway/protocol.hpp"
#include <array>
#include <chrono>
#include <cstdio>
#include <initializer_list>
#include <utility>
#include <cstdlib>
#include <string>
#include <vector>

namespace lite3_gateway {

enum class ImageStage {
  CameraInput, GateRejected, StampRejected, RateRejected, PairUnmatched, PairLate,
  Queued, QueueReplaced, EncodeStart, Encoded, EncodeFailed, FragmentStart,
  SendStart, Sent, SendFailed, SendRetries, PairAborted,
  ReassemblyStart, Reassembled, Expired, Evicted, MissingFragment,
  PublishReplaced, PublishStart, Decoded, Published, PublishFailed, OldMissingFragment,
  SendOverBudget, SendOverBudgetTiming
};

class ImageAudit {
public:
  enum Lane { Input, Encode, Send, Receive, Publish, LaneCount };

  static const char *default_path() {
    const auto *path = std::getenv("LITE3_IMAGE_AUDIT_FILE");
    return path ? path : "";
  }

  ImageAudit(std::string path, std::initializer_list<Lane> lanes) : path_(std::move(path)) {
    if (enabled())
      for (const auto lane : lanes)
        lanes_[lane].records.resize(kCapacity);
  }

  bool enabled() const { return !path_.empty(); }

  static uint64_t now_ns() {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
               std::chrono::steady_clock::now().time_since_epoch()).count();
  }

  // One producer per lane. Input callbacks are in a mutually exclusive ROS group.
  // The owner stops all workers before destruction. Disk output happens only then.
  void record(Lane lane, ImageStage stage, const Envelope &env, uint64_t value = 0,
              uint64_t detail = 0, uint64_t time_ns = 0) noexcept {
    if (!enabled())
      return;
    auto &buffer = lanes_[lane];
    if (buffer.records.empty())
      return;
    buffer.records[buffer.written++ % kCapacity] =
        {time_ns ? time_ns : now_ns(), env.session, env.source_ns, env.sequence,
         value, detail, env.type, stage};
  }

  ~ImageAudit() {
    if (!enabled())
      return;
    auto *file = std::fopen(path_.c_str(), "wx");
    if (!file) {
      std::perror(path_.c_str());
      return;
    }
    std::fputs("kind,lane,stage,mono_ns,session,source_ns,type,sequence,value,detail\n", file);
    for (size_t lane = 0; lane < lanes_.size(); ++lane) {
      const auto &buffer = lanes_[lane];
      const auto first = buffer.written > kCapacity ? buffer.written - kCapacity : 0;
      std::fprintf(file, "lane,%zu,,,0,0,0,0,%zu,%zu\n", lane, buffer.written, first);
      for (auto i = first; i < buffer.written; ++i) {
        const auto &event = buffer.records[i % kCapacity];
        std::fprintf(file, "event,%zu,%s,%llu,%llu,%llu,%u,%llu,%llu,%llu\n",
                     lane, name(event.stage), number(event.time_ns), number(event.session),
                     number(event.source_ns), static_cast<unsigned>(event.type),
                     number(event.sequence), number(event.value), number(event.detail));
      }
    }
    const auto write_failed = std::ferror(file);
    if (std::fclose(file) != 0 || write_failed)
      std::fprintf(stderr, "Could not finish image audit: %s\n", path_.c_str());
  }

  ImageAudit(const ImageAudit &) = delete;
  ImageAudit &operator=(const ImageAudit &) = delete;

private:
  static constexpr size_t kCapacity = 65536;
  struct Record {
    uint64_t time_ns, session, source_ns, sequence, value, detail;
    Type type;
    ImageStage stage;
  };
  struct Ring {
    std::vector<Record> records;
    size_t written = 0;
  };
  std::string path_;
  std::array<Ring, LaneCount> lanes_;

  static unsigned long long number(uint64_t value) { return value; }
  static const char *name(ImageStage stage) {
    static constexpr const char *names[] = {
        "camera_input", "gate_rejected", "stamp_rejected", "rate_rejected",
        "pair_unmatched", "pair_late", "queued", "queue_replaced", "encode_start",
        "encoded", "encode_failed", "fragment_start", "send_start", "sent",
        "send_failed", "send_retries", "pair_aborted", "reassembly_start",
        "reassembled", "expired", "evicted", "missing_fragment",
        "publish_replaced", "publish_start", "decoded", "published", "publish_failed",
        "old_missing_fragment", "send_over_budget", "send_over_budget_timing"};
    static_assert(sizeof(names) / sizeof(*names) ==
                  static_cast<size_t>(ImageStage::SendOverBudgetTiming) + 1);
    return names[static_cast<size_t>(stage)];
  }
};

} // namespace lite3_gateway
