#include "lite3_sensor_gateway/codecs.hpp"
#include "lite3_sensor_gateway/frame_trace.hpp"
#include "lite3_sensor_gateway/image_audit.hpp"
#include "lite3_sensor_gateway/imu_trace.hpp"
#include "lite3_sensor_gateway/net.hpp"
#include "lite3_sensor_gateway/time_sync.hpp"
#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <condition_variable>
#include <cstdio>
#include <deque>
#include <functional>
#include <limits>
#include <mutex>
#include <optional>
#include <poll.h>
#include <random>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/executors/multi_threaded_executor.hpp>
#include <opencv2/core.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float64.hpp>
#include <thread>
#include <time.h>
using namespace lite3_gateway;

/*
狗端 ROS 节点。订阅 IMU、里程计、超声波、遥控状态、存活状态、
RGB、深度图和相机内参；通过两个 UDP 端口发送。图像限速、深度可压缩；
IMU、里程计使用有界 FIFO，图像和低频状态只保留最新样本。没有速度命令输出
*/
namespace {
const char *status_names[] = {"imu", "odom", "odom2", "joint", "ultrasound", "realsense", "lidar"};
struct Job {
  Envelope env;
  std::function<Bytes()> encode;
};
using ImagePair = std::array<Job, 2>;
struct EncodedImage {
  Envelope env;
  Bytes data;
};
struct RateLimiter {
  double tokens = 2.0, last = steady_seconds();
  bool admit(double rate) {
    const double now = steady_seconds();
    tokens = std::min(2.0, tokens + (now - last) * rate);
    last = now;
    if (tokens < 1.0)
      return false;
    tokens -= 1.0;
    return true;
  }
};
// Motion data uses bounded FIFO queues. Images and low-rate state retain only the latest sample.
class Channel {
  Socket socket_;
  sockaddr_in destination_;
  bool compress_, fec_;
  double bytes_per_second_;
  std::string error_;
  std::mutex mutex_;
  std::condition_variable ready_;
  // Only shutdown interrupts pacing. Queue activity must not acquire this lock.
  std::mutex pacing_mutex_;
  std::condition_variable pacing_ready_;
  std::map<Type, std::deque<Job>> pending_;
  std::array<size_t, kTypeSlots> queue_limits_{};
  std::atomic<bool> running_{true};
  std::thread thread_;
  std::map<Type, uint64_t> sequences_;
  uint64_t stereo_pair_sequence_ = 0;
  FrameTrace *trace_;
  ImageAudit *audit_;
  ImuTrace *imu_trace_;
  std::array<std::atomic<uint64_t>, kTypeSlots> received_by_type_{}, sent_by_type_{},
      overwritten_by_type_{}, dropped_by_type_{}, failed_by_type_{};
  std::array<std::atomic<uint64_t>, kTypeSlots> encoded_bytes_by_type_{},
      fragments_by_type_{}, fec_packets_by_type_{}, udp_packets_by_type_{},
      send_syscall_errors_by_type_{};
  Type last_type_ = Type::Heartbeat;
  using EncodedPair = std::array<EncodedImage, 2>;
  std::optional<ImagePair> pending_pair_;
  std::optional<EncodedPair> encoded_pair_;
  std::thread encoder_;

  EncodedImage encode_job(Job job, ImageAudit::Lane lane) {
        if (audit_)
          audit_->record(lane, ImageStage::EncodeStart, job.env);
        auto data = job.encode();
        if (compress_ && is_depth(job.env.type)) {
          auto compressed = compress_payload(data);
          if (compressed.size() < data.size()) {
            data = std::move(compressed);
            job.env.flags = 1;
          }
        }
        if (trace_ && is_image(job.env.type))
          trace_->record("sender_encoded", job.env.type, job.env.sequence,
                         job.env.source_ns, data.size());
        if (audit_)
          audit_->record(lane, ImageStage::Encoded, job.env, data.size());
        return {job.env, std::move(data)};
  }
  static std::optional<uint64_t> thread_cpu_ns() {
    timespec clock{};
    if (clock_gettime(CLOCK_THREAD_CPUTIME_ID, &clock) != 0)
      return std::nullopt;
    return uint64_t(clock.tv_sec) * 1000000000ULL + uint64_t(clock.tv_nsec);
  }
  bool send_frame(const EncodedImage &job, const std::vector<Bytes> &packets) {
        const auto &data = job.data;
        const auto type_index = static_cast<uint8_t>(job.env.type);
        const auto data_fragments = (data.size() + kChunkSize - 1) / kChunkSize;
        const auto fec_packets = packets.size() - data_fragments;
        encoded_bytes_by_type_[type_index] += data.size();
        fragments_by_type_[type_index] += data_fragments;
        fec_packets_by_type_[type_index] += fec_packets;
        if (trace_ && is_image(job.env.type))
          trace_->record("sender_fragmented", job.env.type, job.env.sequence,
                         job.env.source_ns, data.size(), data_fragments,
                         packets.size(), fec_packets, 0, fec_ ? "xor10" : "none");
        const auto started = std::chrono::steady_clock::now();
        auto deadline = started;
        const bool measure_pacing = audit_ && bytes_per_second_ > 0;
        const auto cpu_started = measure_pacing ? thread_cpu_ns() : std::nullopt;
        auto max_wait_late = std::chrono::nanoseconds::zero();
        const size_t burst_bytes = bytes_per_second_ > 0
                                       ? std::clamp<size_t>(bytes_per_second_ * 0.002,
                                                            kDatagramSize, 64 * 1024)
                                       : 0;
        if (audit_)
          audit_->record(ImageAudit::Send, ImageStage::SendStart, job.env,
                         packets.size(), data_fragments);
        size_t bytes_since_pause = 0;
        size_t submitted = 0;
        uint64_t retries = 0;
        int last_errno = 0;
        int final_error = 0;
        bool complete = true;
        for (const auto &packet : packets) {
          if (!running_) {
            complete = false;
            final_error = ECANCELED;
            break;
          }
          bool delivered = false;
          int send_error = ECANCELED;
          for (int attempt = 0; attempt < 50 && running_; ++attempt) {
            if (socket_.send(packet, destination_)) {
              delivered = true;
              ++submitted;
              ++udp_packets_by_type_[type_index];
              break;
            }
            send_error = errno;
            last_errno = send_error;
            ++retries;
            ++send_syscall_errors_by_type_[type_index];
            if (send_error != EAGAIN && send_error != EWOULDBLOCK)
              break;
            std::this_thread::sleep_for(std::chrono::microseconds(100));
          }
          if (!delivered) {
            final_error = send_error;
            if (audit_)
              audit_->record(ImageAudit::Send, ImageStage::SendFailed, job.env,
                             send_error, wire_fragment_index(packet));
            ++errors;
            ++failed_by_type_[static_cast<uint8_t>(job.env.type)];
            std::lock_guard<std::mutex> lock(mutex_);
            error_ = strerror(send_error);
            complete = false;
            break;
          }
          const auto pacing_interval = bytes_per_second_ > 0
              ? std::chrono::nanoseconds(static_cast<int64_t>(
                    packet.size() * 1e9 / bytes_per_second_))
              : std::chrono::nanoseconds::zero();
          if (audit_ && submitted == packets.size()) {
            const auto finished = std::chrono::steady_clock::now();
            const auto elapsed = std::chrono::duration_cast<std::chrono::nanoseconds>(
                finished - started);
            const auto budget = std::chrono::duration_cast<std::chrono::nanoseconds>(
                deadline - started) + pacing_interval;
            const auto finished_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
                finished.time_since_epoch()).count();
            audit_->record(ImageAudit::Send, ImageStage::Sent, job.env,
                           submitted, packets.size(), finished_ns);
            if (measure_pacing && elapsed - budget > std::chrono::milliseconds(10)) {
              const auto cpu_finished = thread_cpu_ns();
              const auto cpu = cpu_started && cpu_finished
                  ? *cpu_finished - *cpu_started : std::numeric_limits<uint64_t>::max();
              audit_->record(ImageAudit::Send, ImageStage::SendOverBudget, job.env,
                             elapsed.count(), budget.count(), finished_ns);
              audit_->record(ImageAudit::Send, ImageStage::SendOverBudgetTiming, job.env,
                             max_wait_late.count(), cpu, finished_ns);
            }
          }
          if (bytes_per_second_ > 0) {
            deadline += pacing_interval;
            bytes_since_pause += packet.size();
            if (bytes_since_pause >= burst_bytes) {
              std::unique_lock<std::mutex> lock(pacing_mutex_);
              const bool before_deadline =
                  measure_pacing && std::chrono::steady_clock::now() < deadline;
              const bool stopped =
                  pacing_ready_.wait_until(lock, deadline, [this] { return !running_; });
              if (before_deadline && !stopped) {
                const auto late = std::chrono::duration_cast<std::chrono::nanoseconds>(
                    std::chrono::steady_clock::now() - deadline);
                max_wait_late = std::max(max_wait_late, late);
              }
              bytes_since_pause = 0;
            }
          }
        }
        if (audit_ && retries)
          audit_->record(ImageAudit::Send, ImageStage::SendRetries, job.env,
                         retries, last_errno);
        if (imu_trace_ && job.env.type == Type::Imu)
          imu_trace_->record(ImuTrace::Send, complete ? "udp_sent" : "udp_send_failed",
                             job.env, final_error, retries);
        if (complete) {
          if (trace_ && is_image(job.env.type))
            trace_->record("sender_udp_sent", job.env.type, job.env.sequence,
                           job.env.source_ns, data.size(), data_fragments,
                           packets.size(), fec_packets, 0, fec_ ? "xor10" : "none");
          ++sent;
          ++sent_by_type_[static_cast<uint8_t>(job.env.type)];
        } else if (trace_ && is_image(job.env.type)) {
          trace_->record("sender_send_failed", job.env.type, job.env.sequence,
                         job.env.source_ns, data.size());
        }
        return complete;
  }
  void report_failure(const Envelope &env, const std::exception &e,
                      ImageAudit::Lane lane, ImageStage stage) {
    if (audit_)
      audit_->record(lane, stage, env);
    if (imu_trace_ && env.type == Type::Imu)
      imu_trace_->record(ImuTrace::Send, "encode_or_fragment_failed", env);
    ++errors;
    ++failed_by_type_[static_cast<uint8_t>(env.type)];
    if (trace_ && is_image(env.type))
      trace_->record("sender_encode_failed", env.type, env.sequence, env.source_ns, 0);
    std::lock_guard<std::mutex> lock(mutex_);
    error_ = e.what();
  }
  void record_pair_overwrite(const Envelope &env, ImageAudit::Lane lane) {
    if (audit_)
      audit_->record(lane, ImageStage::QueueReplaced, env);
    ++overwritten;
    ++overwritten_by_type_[static_cast<uint8_t>(env.type)];
    if (trace_)
      trace_->record("sender_overwritten", env.type, env.sequence, env.source_ns, 0);
  }
  void encode_pairs() {
    while (running_) {
      ImagePair pair;
      {
        std::unique_lock<std::mutex> lock(mutex_);
        ready_.wait(lock, [this] { return !running_ || pending_pair_.has_value(); });
        if (!running_)
          break;
        pair = std::move(*pending_pair_);
        pending_pair_.reset();
      }
      Envelope active = pair[0].env;
      try {
        auto depth = encode_job(std::move(pair[0]), ImageAudit::Encode);
        active = pair[1].env;
        auto color = encode_job(std::move(pair[1]), ImageAudit::Encode);
        {
          std::lock_guard<std::mutex> lock(mutex_);
          if (encoded_pair_) {
            ++ready_pair_overwritten;
            for (const auto &frame : *encoded_pair_)
              record_pair_overwrite(frame.env, ImageAudit::Encode);
          }
          encoded_pair_ = EncodedPair{std::move(depth), std::move(color)};
        }
        ready_.notify_all();
      } catch (const std::exception &e) {
        ++pair_encode_failed;
        report_failure(active, e, ImageAudit::Encode, ImageStage::EncodeFailed);
      }
    }
  }
  void run() {
    while (running_) {
      Job job;
      std::optional<EncodedPair> pair;
      {
        std::unique_lock<std::mutex> lock(mutex_);
        ready_.wait(lock, [this] { return !running_ || encoded_pair_ || !pending_.empty(); });
        if (!running_)
          break;
        if (encoded_pair_) {
          pair = std::move(encoded_pair_);
          encoded_pair_.reset();
        } else {
          auto it = pending_.upper_bound(last_type_);
          if (it == pending_.end())
            it = pending_.begin();
          last_type_ = it->first;
          job = std::move(it->second.front());
          it->second.pop_front();
          if (it->second.empty())
            pending_.erase(it);
        }
      }
      if (pair) {
        auto &depth = (*pair)[0];
        auto &color = (*pair)[1];
        Envelope active = depth.env;
        try {
          depth.env.sent_ns = color.env.sent_ns = system_ns();
          if (audit_)
            audit_->record(ImageAudit::Send, ImageStage::FragmentStart, depth.env);
          auto depth_packets = fragment(depth.env, depth.data, fec_);
          active = color.env;
          if (audit_)
            audit_->record(ImageAudit::Send, ImageStage::FragmentStart, color.env);
          auto color_packets = fragment(color.env, color.data, fec_);
          if (!send_frame(depth, depth_packets)) {
            ++pair_send_failed;
            if (audit_)
              audit_->record(ImageAudit::Send, ImageStage::PairAborted, color.env);
          } else if (!send_frame(color, color_packets)) {
            ++pair_send_failed;
            ++pair_partially_sent;
          } else {
            ++pair_sent;
          }
        } catch (const std::exception &e) {
          ++pair_send_failed;
          report_failure(active, e, ImageAudit::Send, ImageStage::PairAborted);
        }
      } else {
        const auto env = job.env;
        try {
          auto frame = encode_job(std::move(job), ImageAudit::Send);
          frame.env.sent_ns = system_ns();
          auto packets = fragment(frame.env, frame.data, fec_ && is_image(frame.env.type));
          send_frame(frame, packets);
        } catch (const std::exception &e) {
          report_failure(env, e, ImageAudit::Send, ImageStage::PairAborted);
        }
      }
    }
  }

public:
  std::atomic<uint64_t> overwritten{0}, dropped{0}, sent{0}, errors{0};
  std::atomic<uint64_t> raw_pair_overwritten{0}, ready_pair_overwritten{0},
      pair_encode_failed{0}, pair_send_failed{0}, pair_partially_sent{0}, pair_sent{0};
  Channel(const std::string &bind, const std::string &peer, int port, bool compress, bool fec,
          double mbps,
          FrameTrace *trace = nullptr, size_t imu_fifo_depth = 1, size_t odom_fifo_depth = 1,
          bool pair_pipeline = false, ImageAudit *audit = nullptr, ImuTrace *imu_trace = nullptr)
      : socket_(bind, 0), destination_(address(peer, port)), compress_(compress),
        fec_(fec), bytes_per_second_(mbps * 1e6 / 8), trace_(trace), audit_(audit),
        imu_trace_(imu_trace) {
    queue_limits_.fill(1);
    queue_limits_[static_cast<uint8_t>(Type::Imu)] = imu_fifo_depth;
    queue_limits_[static_cast<uint8_t>(Type::Odom)] = odom_fifo_depth;
    for (auto *counts : {&received_by_type_, &sent_by_type_, &overwritten_by_type_,
                         &dropped_by_type_, &failed_by_type_, &encoded_bytes_by_type_,
                         &fragments_by_type_, &fec_packets_by_type_, &udp_packets_by_type_,
                         &send_syscall_errors_by_type_})
      for (auto &count : *counts)
        count.store(0);
    thread_ = std::thread([this] { run(); });
    if (pair_pipeline) {
      try {
        encoder_ = std::thread([this] { encode_pairs(); });
      } catch (...) {
        stop();
        throw;
      }
    }
  }
  ~Channel() { stop(); }
private:
  void stop() {
    {
      // Synchronize the shared stop predicate with both condition variables.
      std::scoped_lock lock(mutex_, pacing_mutex_);
      running_ = false;
    }
    ready_.notify_all();
    pacing_ready_.notify_one();
    if (encoder_.joinable())
      encoder_.join();
    thread_.join();
  }
public:
  std::string last_error() {
    std::lock_guard<std::mutex> lock(mutex_);
    return error_;
  }
  uint64_t received_for(Type type) const {
    return received_by_type_[static_cast<uint8_t>(type)].load();
  }
  uint64_t sent_for(Type type) const { return sent_by_type_[static_cast<uint8_t>(type)].load(); }
  uint64_t overwritten_for(Type type) const {
    return overwritten_by_type_[static_cast<uint8_t>(type)].load();
  }
  uint64_t dropped_for(Type type) const {
    return dropped_by_type_[static_cast<uint8_t>(type)].load();
  }
  uint64_t failed_for(Type type) const {
    return failed_by_type_[static_cast<uint8_t>(type)].load();
  }
  uint64_t encoded_bytes_for(Type type) const {
    return encoded_bytes_by_type_[static_cast<uint8_t>(type)].load();
  }
  uint64_t fragments_for(Type type) const {
    return fragments_by_type_[static_cast<uint8_t>(type)].load();
  }
  uint64_t fec_packets_for(Type type) const {
    return fec_packets_by_type_[static_cast<uint8_t>(type)].load();
  }
  uint64_t udp_packets_for(Type type) const {
    return udp_packets_by_type_[static_cast<uint8_t>(type)].load();
  }
  uint64_t send_syscall_errors_for(Type type) const {
    return send_syscall_errors_by_type_[static_cast<uint8_t>(type)].load();
  }
  void put_pair(ImagePair pair) {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      const uint64_t stereo_sequence =
          is_stereo_image(pair.front().env.type) ? ++stereo_pair_sequence_ : 0;
      for (auto &job : pair) {
        ++received_by_type_[static_cast<uint8_t>(job.env.type)];
        job.env.sequence = stereo_sequence ? stereo_sequence : ++sequences_[job.env.type];
        if (audit_)
          audit_->record(ImageAudit::Input, ImageStage::Queued, job.env);
      }
      if (pending_pair_) {
        ++raw_pair_overwritten;
        for (const auto &job : *pending_pair_)
          record_pair_overwrite(job.env, ImageAudit::Input);
      }
      pending_pair_ = std::move(pair);
    }
    ready_.notify_all();
  }
  void put(Job job) {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto index = static_cast<uint8_t>(job.env.type);
    ++received_by_type_[index];
    // Assign the input sequence before any queue policy is applied. A FIFO overflow or
    // latest replacement is therefore visible both in Sender counters and as a PC gap.
    job.env.sequence = ++sequences_[job.env.type];
    if (audit_)
      audit_->record(ImageAudit::Input, ImageStage::Queued, job.env);
    auto &queue = pending_[job.env.type];
    const auto limit = queue_limits_[index];
    const bool trace_imu = imu_trace_ && job.env.type == Type::Imu;
    if (trace_imu) {
      imu_trace_->record(ImuTrace::Input, "sender_queued", job.env, queue.size());
      if (queue.size() >= limit)
        imu_trace_->record(ImuTrace::Input, "sender_queue_dropped", queue.front().env, queue.size());
    }
    if (limit == 1 && !queue.empty()) {
      ++overwritten;
      ++overwritten_by_type_[index];
      if (trace_ && is_image(job.env.type)) {
        const auto &old = queue.front();
        trace_->record("sender_overwritten", old.env.type, old.env.sequence,
                       old.env.source_ns, 0);
      }
      queue.clear();
    } else if (queue.size() >= limit) {
      // Preserve bounded latency: if a motion FIFO ever fills, discard its oldest sample.
      // This is a diagnosed FIFO overflow, not the normal latest-only replacement policy.
      ++dropped;
      ++dropped_by_type_[index];
      queue.pop_front();
    }
    queue.push_back(std::move(job));
    ready_.notify_one();
  }
};
class Sender : public rclcpp::Node {
  // Channels are declared last so workers join before the rest of the node is destroyed.
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subscriptions_;
  rclcpp::CallbackGroup::SharedPtr image_callback_group_;
  rclcpp::TimerBase::SharedPtr timer_;
  uint64_t session_;
  double depth_scale_, depth_rate_, color_rate_;
  int image_qos_depth_ = 1;
  int motion_qos_depth_ = 200;
  int imu_fifo_depth_ = 512;
  int odom_fifo_depth_ = 128;
  int color_jpeg_quality_ = 0;
  bool rgbd_pair_pipeline_ = false;
  bool stereo_ir_ = false;
  int infra_jpeg_quality_ = 90;
  std::array<std::atomic<uint64_t>, 2> infra_received_{};
  std::array<sensor_msgs::msg::CameraInfo::ConstSharedPtr, 2> infra_calibration_;
  bool rgbd_frame_rate_limit_ = true;
  struct PartialPair {
    sensor_msgs::msg::Image::ConstSharedPtr first, second;
    double first_arrival;
  };
  // Accessed only by callbacks in the mutually exclusive image group.
  std::map<uint64_t, PartialPair> partial_pairs_;
  uint64_t last_pair_stamp_ = 0;
  std::atomic<uint64_t> pairs_admitted_{0}, pair_unmatched_{0}, pair_late_{0};
  uint64_t camera_max_age_ns_ = 250000000ULL;
  std::atomic<uint64_t> color_received_{0}, aligned_received_{0};
  std::atomic<bool> image_time_ready_{false};
  std::atomic<uint64_t> color_gated_{0}, color_stamp_rejected_{0}, color_rate_limited_{0};
  std::atomic<uint64_t> aligned_gated_{0}, aligned_stamp_rejected_{0}, aligned_rate_limited_{0};
  RateLimiter depth_limiter_, aligned_limiter_, color_limiter_;
  ClockDomain motion_clock_, camera_clock_;
  rclcpp::Clock motion_stamp_clock_{RCL_STEADY_TIME};
  TimeMapper mapper_;
  PeerClock peer_clock_;
  std::mutex peer_clock_mutex_;
  std::unique_ptr<Socket> probe_;
  sockaddr_in probe_peer_{};
  uint64_t probe_sequence_ = 0, pending_probe_ = 0, pending_t1_ = 0;
  std::atomic<uint64_t> probes_sent_{0}, probes_received_{0}, probes_rejected_{0};
  std::atomic<uint64_t> probe_responses_ignored_{0};
  std::atomic<bool> probe_running_{false};
  std::thread probe_thread_;
  uint64_t clock_holdover_ns_ = 5000000000ULL;
  bool require_peer_clock_for_publish_ = true;
  double last_report_ = 0;
  bool clock_step_latched_ = false;
  sensor_msgs::msg::CameraInfo::ConstSharedPtr calibration_, color_calibration_, aligned_calibration_;
  std::map<std::string, geometry_msgs::msg::TransformStamped> camera_transforms_;
  std::unique_ptr<FrameTrace> frame_trace_;
  std::unique_ptr<ImageAudit> image_audit_;
  ImuTrace imu_trace_{"LITE3_SENDER_IMU_TRACE", {ImuTrace::Input, ImuTrace::Send}};
  std::unique_ptr<Channel> telemetry_, images_;
  ClockDomain clock_parameter(const char *name, int value) {
    int v = declare_parameter<int>(name, value);
    if (v < 0 || v > 2)
      throw std::runtime_error("clock domain must be 0 unknown, 1 steady, 2 system");
    return static_cast<ClockDomain>(v);
  }
  void queue(Type type, uint64_t stamp, ClockDomain clock, std::function<Bytes()> fn,
             uint64_t raw_stamp = 0, uint8_t flags = 0) {
    Envelope e;
    e.type = type;
    e.session = session_;
    e.source_ns = stamp;
    e.raw_source_ns = raw_stamp;
    e.clock = clock;
    e.flags = flags;
    (is_image(type) ? images_ : telemetry_)->put(Job{e, std::move(fn)});
  }
  void record_camera(ImageStage stage, Type type, uint64_t stamp,
                     uint64_t value = 0, uint64_t detail = 0) {
    if (image_audit_->enabled()) {
      Envelope env;
      env.session = session_;
      env.type = type;
      env.source_ns = stamp;
      image_audit_->record(ImageAudit::Input, stage, env, value, detail);
    }
  }
  void submit_image_pair(Type type, sensor_msgs::msg::Image::ConstSharedPtr image) {
    // RGB-D keeps depth first on the wire. Stereo sends IR1 first.
    const Type first_type = stereo_ir_ ? Type::InfraLeft : Type::AlignedDepth;
    const Type second_type = stereo_ir_ ? Type::InfraRight : Type::Color;
    const auto stamp = stamp_ns(image->header.stamp);
    if (stamp <= last_pair_stamp_) {
      ++pair_late_;
      record_camera(ImageStage::PairLate, type, stamp);
      return;
    }
    const auto now = steady_seconds();
    for (auto it = partial_pairs_.begin(); it != partial_pairs_.end();) {
      if (now - it->second.first_arrival > 0.1) {
        record_camera(ImageStage::PairUnmatched,
                      it->second.first ? first_type : second_type, it->first);
        it = partial_pairs_.erase(it);
        ++pair_unmatched_;
      } else {
        ++it;
      }
    }
    auto it = partial_pairs_.find(stamp);
    if (it == partial_pairs_.end()) {
      if (partial_pairs_.size() == 4) {
        ++pair_unmatched_;
        if (stamp < partial_pairs_.begin()->first) {
          record_camera(ImageStage::PairUnmatched, type, stamp);
          return;
        }
        const auto &oldest = *partial_pairs_.begin();
        record_camera(ImageStage::PairUnmatched,
                      oldest.second.first ? first_type : second_type, oldest.first);
        partial_pairs_.erase(partial_pairs_.begin());
      }
      it = partial_pairs_.emplace(stamp, PartialPair{nullptr, nullptr, now}).first;
    }
    auto &slot = it->second;
    (type == first_type ? slot.first : slot.second) = std::move(image);
    if (!slot.first || !slot.second)
      return;
    auto first = std::move(slot.first);
    auto second = std::move(slot.second);
    partial_pairs_.erase(it);
    last_pair_stamp_ = stamp;
    const auto older_end = partial_pairs_.lower_bound(stamp);
    pair_unmatched_ += std::distance(partial_pairs_.begin(), older_end);
    if (image_audit_->enabled())
      for (auto older = partial_pairs_.begin(); older != older_end; ++older)
        record_camera(ImageStage::PairUnmatched,
                      older->second.first ? first_type : second_type, older->first);
    partial_pairs_.erase(partial_pairs_.begin(), older_end);
    Envelope first_env;
    first_env.type = first_type;
    first_env.session = session_;
    first_env.source_ns = stamp;
    first_env.clock = camera_clock_;
    Envelope second_env = first_env;
    second_env.type = second_type;
    if (stereo_ir_) {
      const int quality = infra_jpeg_quality_;
      first_env.flags = second_env.flags = 2;
      images_->put_pair({Job{first_env, [first, quality] { return encode_mono_jpeg(*first, quality); }},
                         Job{second_env, [second, quality] { return encode_mono_jpeg(*second, quality); }}});
    } else {
      const auto quality = color_jpeg_quality_;
      const auto scale = depth_scale_;
      second_env.flags = quality ? 2 : 0;
      images_->put_pair({Job{first_env, [first, scale] { return encode_depth(*first, scale); }},
                         Job{second_env, [second, quality] {
                           return quality ? encode_color_jpeg(*second, quality) : encode_color(*second);
                         }}});
    }
    ++pairs_admitted_;
  }
  bool source_time_ready() {
    return !clock_step_latched_ &&
           mapper_.fresh(motion_stamp_clock_.now().nanoseconds());
  }
  bool peer_time_ready() {
    auto t = std::chrono::steady_clock::now().time_since_epoch();
    auto peer_steady = std::chrono::duration_cast<std::chrono::nanoseconds>(t).count();
    bool peer_qualified;
    {
      std::lock_guard<std::mutex> lock(peer_clock_mutex_);
      peer_qualified = peer_clock_.qualified(peer_steady, clock_holdover_ns_);
    }
    return peer_qualified;
  }
  bool time_ready(const char **reason = nullptr) {
    if (!source_time_ready()) {
      if (reason)
        *reason = "sender_source_clock_gate";
      return false;
    }
    if (require_peer_clock_for_publish_ && !peer_time_ready()) {
      if (reason)
        *reason = "sender_peer_clock_gate";
      return false;
    }
    return true;
  }
  bool camera_stamp_valid(uint64_t stamp) const {
    const auto wall = system_ns();
    return stamp && stamp <= wall + 250000000ULL &&
           (stamp >= wall || wall - stamp <= camera_max_age_ns_);
  }
  void poll_probe() {
    for (int i = 0; i < 8; ++i) {
      uint8_t buffer[kDatagramSize + 1];
      sockaddr_in from{};
      socklen_t len = sizeof(from);
      auto n = recvfrom(probe_->fd(), buffer, sizeof(buffer), 0,
                        reinterpret_cast<sockaddr *>(&from), &len);
      if (n < 0)
        break;
      if (from.sin_addr.s_addr != probe_peer_.sin_addr.s_addr ||
          from.sin_port != probe_peer_.sin_port)
        continue;
      const auto t4 = system_ns();
      const auto steady = std::chrono::duration_cast<std::chrono::nanoseconds>(
                              std::chrono::steady_clock::now().time_since_epoch()).count();
      try {
        auto f = parse_fragment(Bytes(buffer, buffer + n));
        if (f.env.type != Type::TimeResponse || checksum(f.data) != f.crc ||
            f.env.session != session_ ||
            f.env.sequence != pending_probe_ || f.count != 1 ||
            f.total != f.data.size()) {
          ++probe_responses_ignored_;
          continue;
        }
        Reader r(f.data);
        auto t1 = r.u64(), t2 = r.u64(), t3 = r.u64();
        r.finish();
        if (t1 != pending_t1_ || t1 != f.env.source_ns) {
          ++probe_responses_ignored_;
          continue;
        }
        pending_probe_ = 0;
        bool accepted;
        {
          std::lock_guard<std::mutex> lock(peer_clock_mutex_);
          accepted = peer_clock_.observe(t1, t2, t3, t4, steady, 5000000,
                                         clock_holdover_ns_);
        }
        if (accepted)
          ++probes_received_;
        else {
          ++probes_rejected_;
          RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 10000,
                               "time probe rejected: t2-t1=%lldus t3-t2=%lldus t4-t3=%lldus",
                               static_cast<long long>((static_cast<int64_t>(t2) - static_cast<int64_t>(t1)) / 1000),
                               static_cast<long long>((static_cast<int64_t>(t3) - static_cast<int64_t>(t2)) / 1000),
                               static_cast<long long>((static_cast<int64_t>(t4) - static_cast<int64_t>(t3)) / 1000));
        }
      } catch (const std::exception &) {
        ++probe_responses_ignored_;
      }
    }
  }
  void send_probe() {
    Envelope e;
    e.type = Type::TimeRequest;
    e.session = session_;
    e.sequence = ++probe_sequence_;
    e.clock = ClockDomain::System;
    e.source_ns = pending_t1_ = system_ns();
    e.sent_ns = pending_t1_;
    pending_probe_ = e.sequence;
    Writer w;
    w.u64(pending_t1_);
    if (probe_->send(fragment(e, w.data).front(), probe_peer_))
      ++probes_sent_;
  }
  void probe_loop() {
    auto next_probe = std::chrono::steady_clock::now();
    while (probe_running_.load(std::memory_order_acquire)) {
      const auto now = std::chrono::steady_clock::now();
      if (now >= next_probe) {
        send_probe();
        do {
          next_probe += std::chrono::milliseconds(500);
        } while (next_probe <= now);
      }

      const auto wait = std::chrono::duration_cast<std::chrono::milliseconds>(
          next_probe - std::chrono::steady_clock::now());
      pollfd descriptor{probe_->fd(), POLLIN, 0};
      const int timeout_ms = std::clamp<int>(static_cast<int>(wait.count()), 0, 100);
      const int result = poll(&descriptor, 1, timeout_ms);
      if (result > 0 && (descriptor.revents & POLLIN))
        poll_probe();
      else if (result < 0 && errno != EINTR)
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
  }
  void clock_tick() {
    const auto before = motion_stamp_clock_.now().nanoseconds();
    const auto wall = system_ns();
    const auto after = motion_stamp_clock_.now().nanoseconds();
    if (mapper_.update(before, wall, after)) {
      clock_step_latched_ = true;
      std::lock_guard<std::mutex> lock(peer_clock_mutex_);
      peer_clock_.reset();
      RCLCPP_ERROR(get_logger(), "System clock stepped; restart camera and gateway after time sync");
    }
    image_time_ready_.store(time_ready(), std::memory_order_release);
    auto t = steady_seconds();
    if (t - last_report_ >= 1.0) {
      queue(Type::Heartbeat, 0, ClockDomain::Unknown, [] {
        Writer w;
        w.string("lite3_sensor_gateway/2");
        return w.data;
      });
      ClockStatusData status;
      status.mapping_uncertainty_ns = mapper_.uncertainty_ns();
      const auto peer_steady = std::chrono::duration_cast<std::chrono::nanoseconds>(
                                   std::chrono::steady_clock::now().time_since_epoch()).count();
      bool peer_qualified;
      {
        std::lock_guard<std::mutex> lock(peer_clock_mutex_);
        peer_qualified = peer_clock_.qualified(peer_steady, clock_holdover_ns_);
        status.source_qualified = source_time_ready();
        status.peer_qualified = peer_qualified;
        status.qualified = status.source_qualified &&
                           (!require_peer_clock_for_publish_ || peer_qualified);
        status.peer_offset_ns = peer_clock_.offset_ns();
        status.peer_bound_ns = peer_clock_.bound_ns();
        status.peer_rtt_ns = peer_clock_.rtt_ns();
        status.probe_age_ns = peer_clock_.age_ns(peer_steady);
        status.good_samples = peer_clock_.good_samples();
      }
      status.clock_jumps = mapper_.jumps();
      status.probes_sent = probes_sent_.load();
      status.probes_received = probes_received_.load();
      status.probes_rejected = probes_rejected_.load();
      status.probe_responses_ignored = probe_responses_ignored_.load();
      queue(Type::ClockStatus, wall, ClockDomain::System,
            [status] { return encode_clock_status(status); });
      if (camera_transforms_.size() == (stereo_ir_ ? kStereoInternalTfCount : kCameraInternalTfCount)) {
        tf2_msgs::msg::TFMessage transforms;
        for (const auto &entry : camera_transforms_)
          transforms.transforms.push_back(entry.second);
        queue(stereo_ir_ ? Type::StereoTf : Type::CameraTf, 0, ClockDomain::Unknown,
              [transforms, stereo = stereo_ir_] { return encode_camera_tf(transforms, stereo); });
      }
      if (status.qualified) {
        for (size_t side = 0; side < infra_calibration_.size(); ++side) {
          if (auto info = infra_calibration_[side])
            queue(side == 0 ? Type::InfraLeftInfo : Type::InfraRightInfo,
                  stamp_ns(info->header.stamp), ClockDomain::System, [info] { return encode(*info); });
        }
        if (calibration_) {
          auto m = calibration_;
          queue(Type::CameraInfo, stamp_ns(m->header.stamp), ClockDomain::System,
                [m] { return encode(*m); });
        }
        if (color_calibration_) {
          auto m = color_calibration_;
          queue(Type::ColorInfo, stamp_ns(m->header.stamp), ClockDomain::System,
                [m] { return encode(*m); });
        }
        if (aligned_calibration_) {
          auto m = aligned_calibration_;
          queue(Type::AlignedInfo, stamp_ns(m->header.stamp), ClockDomain::System,
                [m] { return encode(*m); });
        }
      }
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 10000,
          "source_time_valid=%d peer_time_valid=%d publish_time_valid=%d offset_ms=%.3f bound_ms=%.3f probes=%lu/%lu rejected=%lu jumps=%lu UDP telemetry=%lu images=%lu latest_overwrite=%lu fifo_drop=%lu errors=%lu imu_rx/sent/drop/fail=%lu/%lu/%lu/%lu odom_rx/sent/drop/fail=%lu/%lu/%lu/%lu ultrasound_overwrite=%lu handle_overwrite=%lu rgb_rx/sent/drop/gate/stamp/rate=%lu/%lu/%lu/%lu/%lu/%lu aligned_rx/sent/drop/gate/stamp/rate=%lu/%lu/%lu/%lu/%lu/%lu rgb_bytes/fragments/fec/udp/sys_err=%lu/%lu/%lu/%lu/%lu depth_bytes/fragments/fec/udp/sys_err=%lu/%lu/%lu/%lu/%lu",
          source_time_ready(), peer_qualified, status.qualified,
          status.peer_offset_ns / 1e6, status.peer_bound_ns / 1e6,
          status.probes_received, status.probes_sent, status.probes_rejected,
          status.clock_jumps,
          telemetry_->sent.load(), images_->sent.load(),
          telemetry_->overwritten.load() + images_->overwritten.load(),
          telemetry_->dropped.load() + images_->dropped.load(),
          telemetry_->errors.load() + images_->errors.load(),
          telemetry_->received_for(Type::Imu), telemetry_->sent_for(Type::Imu),
          telemetry_->dropped_for(Type::Imu), telemetry_->failed_for(Type::Imu),
          telemetry_->received_for(Type::Odom), telemetry_->sent_for(Type::Odom),
          telemetry_->dropped_for(Type::Odom), telemetry_->failed_for(Type::Odom),
          telemetry_->overwritten_for(Type::Ultrasound),
          telemetry_->overwritten_for(Type::Handle),
          color_received_.load(), images_->sent_for(Type::Color), images_->overwritten_for(Type::Color),
          color_gated_.load(), color_stamp_rejected_.load(), color_rate_limited_.load(),
          aligned_received_.load(), images_->sent_for(Type::AlignedDepth),
          images_->overwritten_for(Type::AlignedDepth), aligned_gated_.load(),
          aligned_stamp_rejected_.load(), aligned_rate_limited_.load(),
          images_->encoded_bytes_for(Type::Color), images_->fragments_for(Type::Color),
          images_->fec_packets_for(Type::Color),
          images_->udp_packets_for(Type::Color),
          images_->send_syscall_errors_for(Type::Color),
          images_->encoded_bytes_for(Type::AlignedDepth),
          images_->fragments_for(Type::AlignedDepth),
          images_->fec_packets_for(Type::AlignedDepth),
          images_->udp_packets_for(Type::AlignedDepth),
          images_->send_syscall_errors_for(Type::AlignedDepth));
      if (rgbd_pair_pipeline_ || stereo_ir_)
        RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 10000,
            "%s pairs admitted/sent/unmatched/late/raw_overwrite/ready_overwrite/encode_fail/send_fail/partial=%lu/%lu/%lu/%lu/%lu/%lu/%lu/%lu/%lu",
            stereo_ir_ ? "Stereo IR" : "RGB-D", pairs_admitted_.load(),
            images_->pair_sent.load(), pair_unmatched_.load(),
            pair_late_.load(), images_->raw_pair_overwritten.load(),
            images_->ready_pair_overwritten.load(), images_->pair_encode_failed.load(),
            images_->pair_send_failed.load(), images_->pair_partially_sent.load());
      if (stereo_ir_)
        RCLCPP_INFO(get_logger(),
            "Stereo IR left/right rx=%lu/%lu encoded_bytes=%lu/%lu fragments=%lu/%lu",
            infra_received_[0].load(), infra_received_[1].load(),
            images_->encoded_bytes_for(Type::InfraLeft), images_->encoded_bytes_for(Type::InfraRight),
            images_->fragments_for(Type::InfraLeft), images_->fragments_for(Type::InfraRight));
      last_report_ = t;
    }
  }
  template <class M> void queue_motion(Type type, typename M::ConstSharedPtr m) {
    const bool trace = type == Type::Imu && imu_trace_.enabled();
    const char *reason = nullptr;
    if (!time_ready(trace ? &reason : nullptr)) {
      if (trace)
        imu_trace_.record(ImuTrace::Input, reason, session_, 0, stamp_ns(m->header.stamp), 0);
      return;
    }
    const auto raw = stamp_ns(m->header.stamp);
    const auto steady = motion_stamp_clock_.now().nanoseconds();
    uint64_t mapped;
    if (!mapper_.convert(raw, steady, mapped)) {
      if (trace)
        imu_trace_.record(ImuTrace::Input, "sender_stamp_rejected", session_, 0, raw, 0);
      return;
    }
    auto copy = *m;
    copy.header.stamp = rclcpp::Time(mapped, RCL_SYSTEM_TIME);
    queue(type, mapped, ClockDomain::System, [copy] { return encode(copy); }, raw);
  }
  template <class M, class F> void subscribe(const std::string &topic, F fn, bool image = false,
                                              bool reliable = false) {
    rclcpp::SubscriptionOptions options;
    if (image)
      options.callback_group = image_callback_group_;
    rclcpp::QoS qos(rclcpp::KeepLast(image ? image_qos_depth_ :
                                    (reliable ? motion_qos_depth_ : 2)));
    if (reliable)
      qos.reliable();
    else
      qos.best_effort();
    subscriptions_.push_back(
        create_subscription<M>(topic, qos, fn, options));
  }

public:
  Sender() : Node("lite3_gateway_sender") {
    cv::setNumThreads(1);
    image_callback_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    const auto bind = declare_parameter<std::string>("bind_ip", "10.42.0.2"),
               peer = declare_parameter<std::string>("pc_ip", "10.42.0.1");
    const int tp = declare_parameter<int>("telemetry_port", 45001),
              ip = declare_parameter<int>("image_port", 45003);
    const double mbps = declare_parameter<double>("image_max_mbps", 30.0);
    depth_rate_ = declare_parameter<double>("depth_max_hz", 15.0);
    color_rate_ = declare_parameter<double>("color_max_hz", 15.0);
    rgbd_frame_rate_limit_ = declare_parameter<bool>("rgbd_frame_rate_limit", true);
    rgbd_pair_pipeline_ = declare_parameter<bool>("rgbd_pair_pipeline", false);
    const bool enable_depth = declare_parameter<bool>("enable_depth", true);
    const bool enable_color = declare_parameter<bool>("enable_color", false);
    const bool enable_aligned_depth = declare_parameter<bool>("enable_aligned_depth", false);
    if (rgbd_pair_pipeline_ && (enable_depth || !enable_color || !enable_aligned_depth ||
                                rgbd_frame_rate_limit_))
      throw std::runtime_error("RGB-D pair pipeline requires RGB and aligned depth only, without RGB-D frame rate limiting");
    stereo_ir_ = declare_parameter<bool>("stereo_ir", false);
    infra_jpeg_quality_ = declare_parameter<int>("infra_jpeg_quality", 90);
    if (stereo_ir_ && (enable_depth || enable_color || enable_aligned_depth || rgbd_pair_pipeline_))
      throw std::runtime_error("stereo_ir requires RGB-D streams and pairing disabled");
    if (infra_jpeg_quality_ < 1 || infra_jpeg_quality_ > 100)
      throw std::runtime_error("infra_jpeg_quality must be 1..100");
    color_jpeg_quality_ = declare_parameter<int>("color_jpeg_quality", 0);
    const int camera_max_age_ms = declare_parameter<int>("camera_max_age_ms", 250);
    image_qos_depth_ = declare_parameter<int>("image_qos_depth", 1);
    motion_qos_depth_ = declare_parameter<int>("motion_qos_depth", 200);
    imu_fifo_depth_ = declare_parameter<int>("imu_fifo_depth", 512);
    odom_fifo_depth_ = declare_parameter<int>("odom_fifo_depth", 128);
    depth_scale_ = declare_parameter<double>("depth_scale_m", 0.001);
    const double clock_holdover = declare_parameter<double>("clock_holdover_seconds", 5.0);
    require_peer_clock_for_publish_ =
        declare_parameter<bool>("require_peer_clock_for_publish", true);
    if (tp < 1024 || ip < 1024 || tp > 65535 || ip > 65535 || tp == ip || !std::isfinite(mbps) ||
        mbps <= 0 || !std::isfinite(depth_rate_) || depth_rate_ <= 0 ||
        !std::isfinite(color_rate_) || color_rate_ <= 0 ||
        !std::isfinite(depth_scale_) || depth_scale_ <= 0 || color_jpeg_quality_ < 0 ||
        color_jpeg_quality_ > 100 || camera_max_age_ms < 250 || camera_max_age_ms > 10000 ||
        !std::isfinite(clock_holdover) || clock_holdover < 2.5 || clock_holdover > 30.0 ||
        image_qos_depth_ < 1 || image_qos_depth_ > 100 ||
        motion_qos_depth_ < 10 || motion_qos_depth_ > 2000 ||
        imu_fifo_depth_ < 64 || imu_fifo_depth_ > 4096 ||
        odom_fifo_depth_ < 32 || odom_fifo_depth_ > 2048)
      throw std::runtime_error("invalid gateway port/rate/scale");
    camera_max_age_ns_ = uint64_t(camera_max_age_ms) * 1000000ULL;
    clock_holdover_ns_ = static_cast<uint64_t>(clock_holdover * 1e9);
    motion_clock_ = clock_parameter("motion_clock_domain", 1);
    camera_clock_ = clock_parameter("camera_clock_domain", 2);
    if (motion_clock_ != ClockDomain::Steady || camera_clock_ != ClockDomain::System)
      throw std::runtime_error("time sync requires steady motion and system camera stamps");
    std::random_device random;
    session_ = (uint64_t(random()) << 32) ^ random() ^ system_ns();
    if (!session_)
      session_ = 1;
    frame_trace_.reset(new FrameTrace(declare_parameter<std::string>("image_trace_file", "")));
    image_audit_ = std::make_unique<ImageAudit>(
        declare_parameter<std::string>("image_audit_file", ImageAudit::default_path()),
        std::initializer_list<ImageAudit::Lane>{ImageAudit::Input, ImageAudit::Encode, ImageAudit::Send});
    telemetry_.reset(new Channel(bind, peer, tp, false, false, 0, nullptr,
                                 static_cast<size_t>(imu_fifo_depth_),
                                 static_cast<size_t>(odom_fifo_depth_), false, nullptr,
                                 imu_trace_.enabled() ? &imu_trace_ : nullptr));
    probe_.reset(new Socket(bind, 0));
    probe_peer_ = address(peer, tp);
    images_.reset(new Channel(bind, peer, ip,
                              declare_parameter<bool>("compress_depth", true),
                              declare_parameter<bool>("image_fec_enabled", false), mbps,
                              frame_trace_.get(), 1, 1, rgbd_pair_pipeline_ || stereo_ir_,
                              image_audit_->enabled() ? image_audit_.get() : nullptr));
    const auto camera_tf_topic = declare_parameter<std::string>("camera_tf_topic", "/tf_static");
    subscriptions_.push_back(create_subscription<tf2_msgs::msg::TFMessage>(
        camera_tf_topic, rclcpp::QoS(10).reliable().transient_local(),
        [this](tf2_msgs::msg::TFMessage::ConstSharedPtr m) {
          for (const auto &transform : m->transforms) {
            if (is_camera_internal_tf(transform, stereo_ir_))
              camera_transforms_[transform.child_frame_id] = transform;
          }
        }));
    subscribe<sensor_msgs::msg::Imu>(declare_parameter<std::string>("imu_topic", "/imu/data"),
                                     [this](sensor_msgs::msg::Imu::ConstSharedPtr m) {
                                       queue_motion<sensor_msgs::msg::Imu>(Type::Imu, m);
                                     }, false, true);
    subscribe<nav_msgs::msg::Odometry>(declare_parameter<std::string>("odom_topic", "/leg_odom2"),
                                       [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {
                                         queue_motion<nav_msgs::msg::Odometry>(Type::Odom, m);
                                       }, false, true);
    subscribe<std_msgs::msg::Float64>(
        declare_parameter<std::string>("ultrasound_topic", "/us_publisher/ultrasound_distance"),
        [this](std_msgs::msg::Float64::ConstSharedPtr m) {
          queue(Type::Ultrasound, 0, ClockDomain::Unknown, [m] { return encode_scalar(m->data); });
        });
    subscribe<geometry_msgs::msg::Twist>(
        declare_parameter<std::string>("handle_topic", "/handle_state"),
        [this](geometry_msgs::msg::Twist::ConstSharedPtr m) {
          queue(Type::Handle, 0, ClockDomain::Unknown, [m] { return encode(*m); });
        });
    auto prefix = declare_parameter<std::string>("status_prefix", "/sensor_status");
    for (int i = 0; i < 7; ++i) {
      auto type = static_cast<Type>(16 + i);
      subscribe<std_msgs::msg::Bool>(prefix + "/" + status_names[i] + "_isalive",
                                     [this, type](std_msgs::msg::Bool::ConstSharedPtr m) {
                                       queue(type, 0, ClockDomain::Unknown,
                                             [m] { return encode_bool(m->data); });
                                     });
    }
    if (enable_depth) {
      subscribe<sensor_msgs::msg::Image>(
          declare_parameter<std::string>("depth_topic", "/camera/depth/image_rect_raw"),
          [this](sensor_msgs::msg::Image::ConstSharedPtr m) {
            if (!image_time_ready_.load(std::memory_order_acquire) ||
                !camera_stamp_valid(stamp_ns(m->header.stamp)) ||
                !depth_limiter_.admit(depth_rate_))
              return;
            double scale = depth_scale_;
            queue(Type::Depth, stamp_ns(m->header.stamp), camera_clock_,
                  [m, scale] { return encode_depth(*m, scale); });
          }, true);
      subscribe<sensor_msgs::msg::CameraInfo>(
          declare_parameter<std::string>("camera_info_topic", "/camera/depth/camera_info"),
          [this](sensor_msgs::msg::CameraInfo::ConstSharedPtr m) { calibration_ = m; });
    }
    if (enable_color) {
      subscribe<sensor_msgs::msg::Image>(
          declare_parameter<std::string>("color_topic", "/camera/color/image_raw"),
          [this](sensor_msgs::msg::Image::ConstSharedPtr m, const rclcpp::MessageInfo &info) {
            ++color_received_;
            if (image_audit_->enabled()) {
              const auto &rmw = info.get_rmw_message_info();
              record_camera(ImageStage::CameraInput, Type::Color, stamp_ns(m->header.stamp),
                            std::max<int64_t>(0, rmw.source_timestamp),
                            std::max<int64_t>(0, rmw.received_timestamp));
            }
            frame_trace_->record("sender_callback", Type::Color, 0,
                                 stamp_ns(m->header.stamp), m->data.size());
            if (!image_time_ready_.load(std::memory_order_acquire)) {
              ++color_gated_;
              record_camera(ImageStage::GateRejected, Type::Color, stamp_ns(m->header.stamp));
              frame_trace_->record("sender_gate_rejected", Type::Color, 0,
                                   stamp_ns(m->header.stamp), 0);
              return;
            }
            if (!camera_stamp_valid(stamp_ns(m->header.stamp))) {
              ++color_stamp_rejected_;
              record_camera(ImageStage::StampRejected, Type::Color, stamp_ns(m->header.stamp));
              frame_trace_->record("sender_stamp_rejected", Type::Color, 0,
                                   stamp_ns(m->header.stamp), 0);
              return;
            }
            if (rgbd_frame_rate_limit_ && !color_limiter_.admit(color_rate_)) {
              ++color_rate_limited_;
              record_camera(ImageStage::RateRejected, Type::Color, stamp_ns(m->header.stamp));
              frame_trace_->record("sender_rate_rejected", Type::Color, 0,
                                   stamp_ns(m->header.stamp), 0);
              return;
            }
            frame_trace_->record("sender_admitted", Type::Color, 0,
                                 stamp_ns(m->header.stamp), m->data.size());
            if (rgbd_pair_pipeline_) {
              submit_image_pair(Type::Color, std::move(m));
              return;
            }
            const auto quality = color_jpeg_quality_;
            queue(Type::Color, stamp_ns(m->header.stamp), camera_clock_,
                  [m, quality] {
                    return quality ? encode_color_jpeg(*m, quality) : encode_color(*m);
                  }, 0, quality ? 2 : 0);
          }, true);
      subscribe<sensor_msgs::msg::CameraInfo>(
          declare_parameter<std::string>("color_info_topic", "/camera/color/camera_info"),
          [this](sensor_msgs::msg::CameraInfo::ConstSharedPtr m) { color_calibration_ = m; });
    }
    if (enable_aligned_depth) {
      subscribe<sensor_msgs::msg::Image>(
          declare_parameter<std::string>("aligned_depth_topic",
                                         "/camera/aligned_depth_to_color/image_raw"),
          [this](sensor_msgs::msg::Image::ConstSharedPtr m, const rclcpp::MessageInfo &info) {
            ++aligned_received_;
            if (image_audit_->enabled()) {
              const auto &rmw = info.get_rmw_message_info();
              record_camera(ImageStage::CameraInput, Type::AlignedDepth, stamp_ns(m->header.stamp),
                            std::max<int64_t>(0, rmw.source_timestamp),
                            std::max<int64_t>(0, rmw.received_timestamp));
            }
            frame_trace_->record("sender_callback", Type::AlignedDepth, 0,
                                 stamp_ns(m->header.stamp), m->data.size());
            if (!image_time_ready_.load(std::memory_order_acquire)) {
              ++aligned_gated_;
              record_camera(ImageStage::GateRejected, Type::AlignedDepth, stamp_ns(m->header.stamp));
              frame_trace_->record("sender_gate_rejected", Type::AlignedDepth, 0,
                                   stamp_ns(m->header.stamp), 0);
              return;
            }
            if (!camera_stamp_valid(stamp_ns(m->header.stamp))) {
              ++aligned_stamp_rejected_;
              record_camera(ImageStage::StampRejected, Type::AlignedDepth, stamp_ns(m->header.stamp));
              frame_trace_->record("sender_stamp_rejected", Type::AlignedDepth, 0,
                                   stamp_ns(m->header.stamp), 0);
              return;
            }
            if (rgbd_frame_rate_limit_ && !aligned_limiter_.admit(depth_rate_)) {
              ++aligned_rate_limited_;
              record_camera(ImageStage::RateRejected, Type::AlignedDepth, stamp_ns(m->header.stamp));
              frame_trace_->record("sender_rate_rejected", Type::AlignedDepth, 0,
                                   stamp_ns(m->header.stamp), 0);
              return;
            }
            frame_trace_->record("sender_admitted", Type::AlignedDepth, 0,
                                 stamp_ns(m->header.stamp), m->data.size());
            if (rgbd_pair_pipeline_) {
              submit_image_pair(Type::AlignedDepth, std::move(m));
              return;
            }
            double scale = depth_scale_;
            queue(Type::AlignedDepth, stamp_ns(m->header.stamp), camera_clock_,
                  [m, scale] { return encode_depth(*m, scale); });
          }, true);
      subscribe<sensor_msgs::msg::CameraInfo>(
          declare_parameter<std::string>("aligned_depth_info_topic",
                                         "/camera/aligned_depth_to_color/camera_info"),
          [this](sensor_msgs::msg::CameraInfo::ConstSharedPtr m) { aligned_calibration_ = m; });
    }
    if (stereo_ir_) {
      for (size_t side = 0; side < infra_calibration_.size(); ++side) {
        const auto suffix = std::to_string(side + 1);
        const auto prefix = "/camera/infra" + suffix;
        const Type type = side == 0 ? Type::InfraLeft : Type::InfraRight;
        subscribe<sensor_msgs::msg::CameraInfo>(
            declare_parameter<std::string>("infra" + suffix + "_info_topic", prefix + "/camera_info"),
            [this, side](sensor_msgs::msg::CameraInfo::ConstSharedPtr m) { infra_calibration_[side] = m; });
        subscribe<sensor_msgs::msg::Image>(
            declare_parameter<std::string>("infra" + suffix + "_topic", prefix + "/image_rect_raw"),
            [this, side, type](sensor_msgs::msg::Image::ConstSharedPtr m,
                               const rclcpp::MessageInfo &info) {
              ++infra_received_[side];
              const auto stamp = stamp_ns(m->header.stamp);
              if (image_audit_->enabled()) {
                const auto &rmw = info.get_rmw_message_info();
                record_camera(ImageStage::CameraInput, type, stamp,
                              std::max<int64_t>(0, rmw.source_timestamp),
                              std::max<int64_t>(0, rmw.received_timestamp));
              }
              frame_trace_->record("sender_callback", type, 0, stamp, m->data.size());
              if (!image_time_ready_.load(std::memory_order_acquire)) {
                record_camera(ImageStage::GateRejected, type, stamp);
                return;
              }
              if (!camera_stamp_valid(stamp)) {
                record_camera(ImageStage::StampRejected, type, stamp);
                return;
              }
              submit_image_pair(type, std::move(m));
            }, true);
      }
    }
    timer_ = create_wall_timer(std::chrono::milliseconds(100), [this] { clock_tick(); });
    probe_running_.store(true, std::memory_order_release);
    probe_thread_ = std::thread([this] { probe_loop(); });
    if (declare_parameter<bool>("log_udp_socket_buffers", false)) {
      for (int fd = 0; fd < 128; ++fd) {
        int kind = 0, receive_buffer = 0;
        socklen_t kind_size = sizeof(kind), buffer_size = sizeof(receive_buffer);
        sockaddr_in local{};
        socklen_t local_size = sizeof(local);
        if (getsockopt(fd, SOL_SOCKET, SO_TYPE, &kind, &kind_size) != 0 || kind != SOCK_DGRAM ||
            getsockname(fd, reinterpret_cast<sockaddr *>(&local), &local_size) != 0 ||
            local.sin_family != AF_INET ||
            getsockopt(fd, SOL_SOCKET, SO_RCVBUF, &receive_buffer, &buffer_size) != 0)
          continue;
        char path[32], target[64];
        std::snprintf(path, sizeof(path), "/proc/self/fd/%d", fd);
        const auto length = readlink(path, target, sizeof(target) - 1);
        if (length < 0)
          continue;
        target[length] = '\0';
        RCLCPP_INFO(get_logger(), "UDP socket fd=%d %s port=%u SO_RCVBUF=%d", fd, target,
                    ntohs(local.sin_port), receive_buffer);
      }
    }
    RCLCPP_INFO(get_logger(), "Read-only gateway: %s -> %s UDP %d/%d; no control output",
                bind.c_str(), peer.c_str(), tp, ip);
  }
  ~Sender() override {
    probe_running_.store(false, std::memory_order_release);
    if (probe_thread_.joinable())
      probe_thread_.join();
  }
};
} // namespace
int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  try {
    rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 2);
    auto node = std::make_shared<Sender>();
    executor.add_node(node);
    executor.spin();
  } catch (const std::exception &e) {
    fprintf(stderr, "sender: %s\n", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
