#include "lite3_sensor_gateway/codecs.hpp"
#include "lite3_sensor_gateway/frame_trace.hpp"
#include "lite3_sensor_gateway/net.hpp"
#include "lite3_sensor_gateway/time_sync.hpp"
#include <array>
#include <atomic>
#include <cmath>
#include <condition_variable>
#include <deque>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <limits>
#include <mutex>
#include <poll.h>
#include <pthread.h>
#include <rclcpp/rclcpp.hpp>
#include <set>
#include <sstream>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float64.hpp>
#include <sys/resource.h>
#include <sys/syscall.h>
#include <thread>
#include <tf2_ros/static_transform_broadcaster.h>
#include <unistd.h>
using namespace lite3_gateway;
/*
只接收指定 IP 的 UDP，检查数据包并重组图像，发布 /lite3/... ROS 话题。
监测各路数据新鲜度，生成网关诊断。
*/
namespace {
const char *status_names[] = {"imu", "odom", "odom2", "joint", "ultrasound", "realsense", "lidar"};
struct Stream {
  uint64_t sequence = 0, count = 0, gaps = 0, source = 0, raw_source = 0, sent = 0;
  double received = 0;
  ClockDomain clock = ClockDomain::Unknown;
};
class Receiver : public rclcpp::Node {
  std::unique_ptr<Socket> telemetry_, images_;
  std::unique_ptr<FrameTrace> frame_trace_;
  sockaddr_in peer_{};
  Reassembler small_, large_;
  std::atomic<uint64_t> session_{0}, invalid_{0}, foreign_{0}, old_{0};
  std::atomic<uint64_t> probe_replies_{0};
  std::atomic<uint32_t> telemetry_rxq_overflow_{0}, image_rxq_overflow_{0};
  std::array<std::atomic<uint64_t>, 24> expired_by_type_{}, evicted_by_type_{},
      missing_fragments_by_type_{}, completed_by_type_{}, reassembly_ns_by_type_{},
      max_reassembly_ns_by_type_{}, fec_recovered_by_type_{};
  std::atomic<uint64_t> late_fec_parity_{0};
  std::atomic<uint64_t> small_expired_{0}, large_expired_{0}, small_evicted_{0},
      large_evicted_{0}, small_allocated_{0}, large_allocated_{0};
  std::set<uint64_t> retired_;
  std::deque<uint64_t> retired_order_;
  mutable std::mutex state_mutex_;
  std::map<Type, Stream> streams_;
  bool source_time_, camera_source_time_;
  bool require_peer_clock_for_publish_ = true;
  bool clock_step_latched_ = false, have_clock_status_ = false, reply_time_probes_ = true;
  double clock_status_received_ = 0;
  ClockStatusData clock_status_;
  TimeMapper local_clock_;
  double stale_;
  uint64_t clock_holdover_ns_ = 5000000000ULL;
  std::string prefix_;
  std::mutex calibration_mutex_;
  sensor_msgs::msg::CameraInfo info_, color_info_, aligned_info_;
  bool have_info_ = false, have_color_info_ = false, have_aligned_info_ = false;
  std::mutex motion_queue_mutex_, telemetry_queue_mutex_, image_queue_mutex_;
  std::condition_variable motion_ready_, telemetry_ready_, image_ready_;
  std::map<Type, std::deque<Message>> motion_pending_;
  std::map<Type, std::deque<Message>> telemetry_pending_;
  std::map<Type, Message> image_latest_;
  std::array<size_t, 24> telemetry_queue_limits_{};
  std::array<std::atomic<uint64_t>, 24> telemetry_queue_dropped_{},
      image_overwritten_{}, published_by_type_{};
  Type last_telemetry_type_ = Type::Heartbeat;
  Type last_image_type_ = Type::Depth;
  std::atomic<bool> running_{false}, reset_status_requested_{false};
  std::thread telemetry_rx_thread_, image_rx_thread_, imu_publish_thread_,
      odom_publish_thread_, telemetry_publish_thread_, image_publish_thread_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr handle_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr ultrasound_, scale_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr depth_, color_, aligned_depth_;
  rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr calibration_, color_calibration_,
      aligned_calibration_;
  std::vector<rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr> statuses_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostics_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr time_valid_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr source_time_valid_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr clock_mapping_valid_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr link_valid_;
  std::shared_ptr<tf2_ros::StaticTransformBroadcaster> camera_tf_broadcaster_;
  rclcpp::TimerBase::SharedPtr status_timer_;
  template <class M> void timestamp(M &m, bool source) {
    if (!source)
      m.header.stamp = now();
  }
  bool link_ready_locked(double t) const {
    const auto heartbeat = streams_.find(Type::Heartbeat);
    return heartbeat != streams_.end() && t - heartbeat->second.received < stale_;
  }
  bool source_time_ready_locked(double t) const {
    return have_clock_status_ && clock_status_.source_qualified &&
           clock_status_.mapping_uncertainty_ns <= 2000000 &&
           t - clock_status_received_ <= 1.5 && link_ready_locked(t);
  }
  bool peer_clock_ready_locked(double t, int64_t steady_ns) const {
    return !clock_step_latched_ && local_clock_.fresh(steady_ns) &&
           have_clock_status_ && clock_status_.peer_qualified &&
           clock_status_.peer_bound_ns <= 5000000 &&
           clock_status_.probe_age_ns <= clock_holdover_ns_ &&
           t - clock_status_received_ <= 1.5 && link_ready_locked(t);
  }
  bool time_ready() const {
    const auto t = steady_seconds();
    const auto steady_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
                               std::chrono::steady_clock::now().time_since_epoch()).count();
    std::lock_guard<std::mutex> lock(state_mutex_);
    return source_time_ready_locked(t) &&
           (!require_peer_clock_for_publish_ || peer_clock_ready_locked(t, steady_ns));
  }
  void check_source_stamp(const Message &m, const builtin_interfaces::msg::Time &stamp) {
    if (m.env.clock != ClockDomain::System || !m.env.source_ns ||
        m.env.source_ns != stamp_ns(stamp))
      throw std::runtime_error("non-system or mismatched source timestamp");
  }
  void repeat_info(const sensor_msgs::msg::CameraInfo &info, bool have,
                   const rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr &publisher,
                   const sensor_msgs::msg::Image &image) {
    if (have && info.width == image.width && info.height == image.height &&
        info.header.frame_id == image.header.frame_id) {
      auto copy = info;
      copy.header.stamp = image.header.stamp;
      publisher->publish(copy);
    }
  }
  void repeat_info_for_image(
      Type type, const rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr &publisher,
      const sensor_msgs::msg::Image &image) {
    sensor_msgs::msg::CameraInfo info;
    bool have = false;
    {
      std::lock_guard<std::mutex> lock(calibration_mutex_);
      if (type == Type::Depth) {
        info = info_;
        have = have_info_;
      } else if (type == Type::Color) {
        info = color_info_;
        have = have_color_info_;
      } else {
        info = aligned_info_;
        have = have_aligned_info_;
      }
    }
    repeat_info(info, have, publisher, image);
  }
  void false_statuses() {
    std_msgs::msg::Bool b;
    b.data = false;
    for (auto &p : statuses_)
      p->publish(b);
  }
  static void atomic_max(std::atomic<uint64_t> &target, uint64_t value) {
    auto current = target.load(std::memory_order_relaxed);
    while (current < value &&
           !target.compare_exchange_weak(current, value, std::memory_order_relaxed)) {
    }
  }
  void consume_incomplete(Reassembler &assembler) {
    for (const auto &event : assembler.take_incomplete()) {
      const auto index = static_cast<uint8_t>(event.env.type);
      if (event.evicted)
        evicted_by_type_[index].fetch_add(1, std::memory_order_relaxed);
      else
        expired_by_type_[index].fetch_add(1, std::memory_order_relaxed);
      missing_fragments_by_type_[index].fetch_add(event.missing_indices.size(),
                                                   std::memory_order_relaxed);
      if (is_image(event.env.type)) {
        std::ostringstream indices;
        for (size_t i = 0; i < event.missing_indices.size(); ++i) {
          if (i)
            indices << ';';
          indices << event.missing_indices[i];
        }
        frame_trace_->record(event.evicted ? "pc_reassembly_evicted" :
                                             "pc_reassembly_expired",
                             event.env.type, event.env.sequence, event.env.source_ns,
                             event.total_bytes, event.fragment_count,
                             event.received_count, event.missing_indices.size(),
                             event.age_ns, indices.str());
      }
    }
  }
  void publish(const Message &m) {
    if ((m.env.type == Type::Imu || m.env.type == Type::Odom ||
         m.env.type == Type::Depth || m.env.type == Type::Color ||
         m.env.type == Type::AlignedDepth || m.env.type == Type::CameraInfo ||
         m.env.type == Type::ColorInfo || m.env.type == Type::AlignedInfo) && !time_ready()) {
      if (is_image(m.env.type))
        frame_trace_->record("pc_gate_rejected", m.env.type, m.env.sequence,
                             m.env.source_ns, m.payload.size());
      return;
    }
    switch (m.env.type) {
    case Type::Heartbeat: {
      Reader r(m.payload);
      if (r.string() != "lite3_sensor_gateway/2")
        throw std::runtime_error("unknown heartbeat");
      r.finish();
      break;
    }
    case Type::Imu: {
      auto v = decode_imu(m.payload);
      check_source_stamp(m, v.header.stamp);
      if (!m.env.raw_source_ns)
        throw std::runtime_error("missing original motion timestamp");
      timestamp(v, source_time_);
      imu_->publish(v);
      break;
    }
    case Type::Odom: {
      auto v = decode_odom(m.payload);
      check_source_stamp(m, v.header.stamp);
      if (!m.env.raw_source_ns)
        throw std::runtime_error("missing original motion timestamp");
      timestamp(v, source_time_);
      if (v.header.frame_id.empty())
        v.header.frame_id = "odom";
      if (v.child_frame_id.empty())
        v.child_frame_id = "base_link";
      odom_->publish(v);
      break;
    }
    case Type::Handle:
      handle_->publish(decode_twist(m.payload));
      break;
    case Type::Ultrasound: {
      std_msgs::msg::Float64 v;
      v.data = decode_scalar(m.payload);
      ultrasound_->publish(v);
      break;
    }
    case Type::CameraInfo: {
      auto copy = decode_info(m.payload);
      check_source_stamp(m, copy.header.stamp);
      {
        std::lock_guard<std::mutex> lock(calibration_mutex_);
        info_ = copy;
        have_info_ = true;
      }
      timestamp(copy, camera_source_time_);
      calibration_->publish(copy);
      break;
    }
    case Type::ColorInfo: {
      auto copy = decode_info(m.payload);
      check_source_stamp(m, copy.header.stamp);
      {
        std::lock_guard<std::mutex> lock(calibration_mutex_);
        color_info_ = copy;
        have_color_info_ = true;
      }
      timestamp(copy, camera_source_time_);
      color_calibration_->publish(copy);
      break;
    }
    case Type::AlignedInfo: {
      auto copy = decode_info(m.payload);
      check_source_stamp(m, copy.header.stamp);
      {
        std::lock_guard<std::mutex> lock(calibration_mutex_);
        aligned_info_ = copy;
        have_aligned_info_ = true;
      }
      timestamp(copy, camera_source_time_);
      aligned_calibration_->publish(copy);
      break;
    }
    case Type::Depth: {
      double scale;
      auto v = decode_depth(m.env.flags ? decompress_payload(m.payload) : m.payload, scale);
      frame_trace_->record("pc_decoded", m.env.type, m.env.sequence,
                           m.env.source_ns, v.data.size());
      check_source_stamp(m, v.header.stamp);
      timestamp(v, camera_source_time_);
      repeat_info_for_image(Type::Depth, calibration_, v);
      std_msgs::msg::Float64 units;
      units.data = scale;
      scale_->publish(units);
      depth_->publish(v);
      frame_trace_->record("pc_ros_published", m.env.type, m.env.sequence,
                           m.env.source_ns, v.data.size());
      break;
    }
    case Type::Color: {
      auto v = m.env.flags == 2 ? decode_color_jpeg(m.payload) : decode_color(m.payload);
      frame_trace_->record("pc_decoded", m.env.type, m.env.sequence,
                           m.env.source_ns, v.data.size());
      check_source_stamp(m, v.header.stamp);
      timestamp(v, camera_source_time_);
      repeat_info_for_image(Type::Color, color_calibration_, v);
      color_->publish(v);
      frame_trace_->record("pc_ros_published", m.env.type, m.env.sequence,
                           m.env.source_ns, v.data.size());
      break;
    }
    case Type::AlignedDepth: {
      double scale;
      auto v = decode_depth(m.env.flags ? decompress_payload(m.payload) : m.payload, scale);
      frame_trace_->record("pc_decoded", m.env.type, m.env.sequence,
                           m.env.source_ns, v.data.size());
      check_source_stamp(m, v.header.stamp);
      timestamp(v, camera_source_time_);
      repeat_info_for_image(Type::AlignedDepth, aligned_calibration_, v);
      std_msgs::msg::Float64 units;
      units.data = scale;
      scale_->publish(units);
      aligned_depth_->publish(v);
      frame_trace_->record("pc_ros_published", m.env.type, m.env.sequence,
                           m.env.source_ns, v.data.size());
      break;
    }
    case Type::ClockStatus:
      {
        std::lock_guard<std::mutex> lock(state_mutex_);
        clock_status_ = decode_clock_status(m.payload);
        have_clock_status_ = true;
        clock_status_received_ = steady_seconds();
      }
      break;
    case Type::CameraTf: {
      auto transforms = decode_camera_tf(m.payload);
      if (transforms.transforms.size() != kCameraInternalTfCount)
        throw std::runtime_error("incomplete camera internal TF");
      for (auto &transform : transforms.transforms)
        transform.header.stamp = now();
      camera_tf_broadcaster_->sendTransform(transforms.transforms);
      break;
    }
    default: {
      if (static_cast<int>(m.env.type) < 16 || static_cast<int>(m.env.type) > 22)
        throw std::runtime_error("unexpected control message");
      std_msgs::msg::Bool v;
      v.data = decode_bool(m.payload);
      statuses_.at(static_cast<int>(m.env.type) - 16)->publish(v);
      break;
    }
    }
    ++published_by_type_[static_cast<uint8_t>(m.env.type)];
  }
  void respond_time_probe(Socket &socket, const Fragment &f, const sockaddr_in &from,
                          uint64_t receive_system_ns) {
    if (!reply_time_probes_ || f.count != 1 || f.total != f.data.size() ||
        checksum(f.data) != f.crc)
      return;
    Reader r(f.data);
    auto t1 = r.u64();
    r.finish();
    if (t1 != f.env.source_ns || f.env.clock != ClockDomain::System)
      throw std::runtime_error("invalid time probe");
    Envelope e;
    e.type = Type::TimeResponse;
    e.session = f.env.session;
    e.sequence = f.env.sequence;
    e.source_ns = t1;
    e.clock = ClockDomain::System;
    Writer w;
    w.u64(t1);
    w.u64(receive_system_ns);
    const auto t3 = system_ns();
    w.u64(t3);
    e.sent_ns = t3;
    if (socket.send(fragment(e, w.data).front(), from))
      ++probe_replies_;
  }
  void update_assembler_metrics(Reassembler &assembler, bool image) {
    consume_incomplete(assembler);
    if (image) {
      large_expired_.store(assembler.expired, std::memory_order_relaxed);
      large_evicted_.store(assembler.evicted, std::memory_order_relaxed);
      large_allocated_.store(assembler.allocated(), std::memory_order_relaxed);
    } else {
      small_expired_.store(assembler.expired, std::memory_order_relaxed);
      small_evicted_.store(assembler.evicted, std::memory_order_relaxed);
      small_allocated_.store(assembler.allocated(), std::memory_order_relaxed);
    }
  }
  static void name_thread(const char *name) {
#ifdef __linux__
    pthread_setname_np(pthread_self(), name);
#else
    (void)name;
#endif
  }
  static void lower_image_thread_priority() {
#ifdef __linux__
    // Per-thread niceness is sufficient to keep the telemetry receive path ahead
    // of image work and does not require CAP_SYS_NICE.
    (void)setpriority(PRIO_PROCESS, static_cast<id_t>(syscall(SYS_gettid)), 5);
#endif
  }
  void validate_heartbeat(const Message &message) {
    Reader reader(message.payload);
    if (reader.string() != "lite3_sensor_gateway/2")
      throw std::runtime_error("unknown heartbeat");
    reader.finish();
  }
  uint64_t stream_sequence(Type type) const {
    std::lock_guard<std::mutex> lock(state_mutex_);
    const auto it = streams_.find(type);
    return it == streams_.end() ? 0 : it->second.sequence;
  }
  void record_stream(const Message &message) {
    std::lock_guard<std::mutex> lock(state_mutex_);
    auto &stream = streams_[message.env.type];
    if (stream.sequence && message.env.sequence > stream.sequence + 1)
      stream.gaps += message.env.sequence - stream.sequence - 1;
    stream.sequence = message.env.sequence;
    ++stream.count;
    stream.source = message.env.source_ns;
    stream.raw_source = message.env.raw_source_ns;
    stream.sent = message.env.sent_ns;
    stream.clock = message.env.clock;
    stream.received = steady_seconds();
  }
  void reset_for_session(const Message &hello) {
    validate_heartbeat(hello);
    const auto previous = session_.load(std::memory_order_acquire);
    if (previous) {
      retired_.insert(previous);
      retired_order_.push_back(previous);
      if (retired_order_.size() > 128) {
        retired_.erase(retired_order_.front());
        retired_order_.pop_front();
      }
    }
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      streams_.clear();
      have_clock_status_ = false;
      clock_status_received_ = 0;
    }
    {
      std::lock_guard<std::mutex> lock(calibration_mutex_);
      have_info_ = false;
      have_color_info_ = false;
      have_aligned_info_ = false;
    }
    {
      std::lock_guard<std::mutex> lock(motion_queue_mutex_);
      motion_pending_.clear();
    }
    {
      std::lock_guard<std::mutex> lock(telemetry_queue_mutex_);
      telemetry_pending_.clear();
    }
    {
      std::lock_guard<std::mutex> lock(image_queue_mutex_);
      image_latest_.clear();
    }
    session_.store(hello.env.session, std::memory_order_release);
    record_stream(hello);
    reset_status_requested_.store(true, std::memory_order_release);
    motion_ready_.notify_all();
    telemetry_ready_.notify_one();
  }
  void process_clock_status(const Message &message) {
    auto status = decode_clock_status(message.payload);
    std::lock_guard<std::mutex> lock(state_mutex_);
    clock_status_ = status;
    have_clock_status_ = true;
    clock_status_received_ = steady_seconds();
  }
  void enqueue_telemetry(Message message) {
    const auto index = static_cast<uint8_t>(message.env.type);
    if (message.env.type == Type::Imu || message.env.type == Type::Odom) {
      std::lock_guard<std::mutex> lock(motion_queue_mutex_);
      auto &queue = motion_pending_[message.env.type];
      const auto limit = telemetry_queue_limits_[index];
      if (queue.size() >= limit) {
        queue.pop_front();
        telemetry_queue_dropped_[index].fetch_add(1, std::memory_order_relaxed);
      }
      queue.push_back(std::move(message));
      motion_ready_.notify_all();
      return;
    }
    std::lock_guard<std::mutex> lock(telemetry_queue_mutex_);
    auto &queue = telemetry_pending_[message.env.type];
    const auto limit = telemetry_queue_limits_[index];
    if (queue.size() >= limit) {
      queue.pop_front();
      telemetry_queue_dropped_[index].fetch_add(1, std::memory_order_relaxed);
    }
    queue.push_back(std::move(message));
    telemetry_ready_.notify_one();
  }
  void enqueue_image(Message message) {
    const auto type = message.env.type;
    const auto index = static_cast<uint8_t>(type);
    std::lock_guard<std::mutex> lock(image_queue_mutex_);
    if (image_latest_.count(type))
      image_overwritten_[index].fetch_add(1, std::memory_order_relaxed);
    image_latest_[type] = std::move(message);
    image_ready_.notify_one();
  }
  void handle_complete(Message message, bool image) {
    if (image) {
      const auto index = static_cast<uint8_t>(message.env.type);
      completed_by_type_[index].fetch_add(1, std::memory_order_relaxed);
      fec_recovered_by_type_[index].fetch_add(message.fec_recovered_count,
                                               std::memory_order_relaxed);
      reassembly_ns_by_type_[index].fetch_add(message.reassembly_ns,
                                               std::memory_order_relaxed);
      atomic_max(max_reassembly_ns_by_type_[index], message.reassembly_ns);
      frame_trace_->record("pc_reassembled", message.env.type, message.env.sequence,
                           message.env.source_ns, message.payload.size(),
                           message.fragment_count,
                           message.fragment_count - message.fec_recovered_count +
                               message.fec_received_count,
                           0, message.reassembly_ns,
                           "fec_recovered=" +
                               std::to_string(message.fec_recovered_count));
      record_stream(message);
      enqueue_image(std::move(message));
      return;
    }
    if (message.env.type == Type::Heartbeat) {
      validate_heartbeat(message);
      record_stream(message);
      return;
    }
    if (message.env.type == Type::ClockStatus) {
      process_clock_status(message);
      record_stream(message);
      return;
    }
    record_stream(message);
    enqueue_telemetry(std::move(message));
  }
  void receive_available(Socket &socket, bool image, uint32_t &rxq_overflow) {
    for (int i = 0; i < (image ? 4096 : 1024); ++i) {
      uint8_t buffer[kDatagramSize + 1];
      sockaddr_in from{};
      const auto n = socket.receive(buffer, sizeof(buffer), from, rxq_overflow);
      if (n < 0) {
        if (errno != EAGAIN && errno != EWOULDBLOCK)
          invalid_.fetch_add(1, std::memory_order_relaxed);
        break;
      }
      const auto receive_system_ns = system_ns();
      if (from.sin_addr.s_addr != peer_.sin_addr.s_addr) {
        foreign_.fetch_add(1, std::memory_order_relaxed);
        continue;
      }
      try {
        auto fragment_data = parse_fragment(Bytes(buffer, buffer + n));
        if (image && fragment_data.index == 0)
          frame_trace_->record("pc_udp_first", fragment_data.env.type,
                               fragment_data.env.sequence, fragment_data.env.source_ns,
                               fragment_data.total);
        if (!image && fragment_data.env.type == Type::TimeRequest) {
          respond_time_probe(socket, fragment_data, from, receive_system_ns);
          continue;
        }
        if (fragment_data.env.type == Type::TimeResponse)
          throw std::runtime_error("unexpected time response");
        if (image != is_image(fragment_data.env.type))
          throw std::runtime_error("wrong channel");
        if (!image && fragment_data.total > kChunkSize)
          throw std::runtime_error("oversized telemetry");

        const auto current_session = session_.load(std::memory_order_acquire);
        if (!image && fragment_data.env.session != current_session) {
          if (fragment_data.env.type != Type::Heartbeat ||
              retired_.count(fragment_data.env.session)) {
            old_.fetch_add(1, std::memory_order_relaxed);
            continue;
          }
          Message hello;
          if (!small_.accept(fragment_data, steady_seconds(), hello))
            continue;
          update_assembler_metrics(small_, false);
          reset_for_session(hello);
          small_.clear();
          update_assembler_metrics(small_, false);
          continue;
        }
        if (!current_session || fragment_data.env.session != current_session) {
          old_.fetch_add(1, std::memory_order_relaxed);
          continue;
        }
        if (fragment_data.env.sequence <= stream_sequence(fragment_data.env.type)) {
          if (image && fragment_data.parity) {
            late_fec_parity_.fetch_add(1, std::memory_order_relaxed);
            continue;
          }
          old_.fetch_add(1, std::memory_order_relaxed);
          continue;
        }
        Message message;
        auto &assembler = image ? large_ : small_;
        const bool complete = assembler.accept(fragment_data, steady_seconds(), message);
        update_assembler_metrics(assembler, image);
        if (complete)
          handle_complete(std::move(message), image);
      } catch (const std::exception &) {
        invalid_.fetch_add(1, std::memory_order_relaxed);
      }
    }
  }
  void receive_loop(Socket &socket, bool image) {
    name_thread(image ? "lite3-img-rx" : "lite3-tlm-rx");
    if (image)
      lower_image_thread_priority();
    uint32_t overflow = 0;
    uint64_t observed_session = 0;
    pollfd descriptor{socket.fd(), POLLIN, 0};
    while (running_.load(std::memory_order_acquire)) {
      if (image) {
        const auto current = session_.load(std::memory_order_acquire);
        if (current != observed_session) {
          large_.clear();
          observed_session = current;
        }
      }
      const int result = ::poll(&descriptor, 1, 10);
      if (result > 0 && (descriptor.revents & POLLIN))
        receive_available(socket, image, overflow);
      else if (result < 0 && errno != EINTR)
        invalid_.fetch_add(1, std::memory_order_relaxed);
      auto &assembler = image ? large_ : small_;
      assembler.expire(steady_seconds());
      update_assembler_metrics(assembler, image);
      if (image)
        image_rxq_overflow_.store(overflow, std::memory_order_relaxed);
      else
        telemetry_rxq_overflow_.store(overflow, std::memory_order_relaxed);
    }
  }
  void telemetry_publish_loop() {
    name_thread("lite3-tlm-pub");
    while (running_.load(std::memory_order_acquire)) {
      Message message;
      bool have_message = false;
      bool reset_status = false;
      {
        std::unique_lock<std::mutex> lock(telemetry_queue_mutex_);
        telemetry_ready_.wait(lock, [this] {
          return !running_.load(std::memory_order_acquire) ||
                 reset_status_requested_.load(std::memory_order_acquire) ||
                 !telemetry_pending_.empty();
        });
        if (!running_.load(std::memory_order_acquire))
          break;
        reset_status = reset_status_requested_.exchange(false, std::memory_order_acq_rel);
        if (!telemetry_pending_.empty()) {
          auto it = telemetry_pending_.upper_bound(last_telemetry_type_);
          if (it == telemetry_pending_.end())
            it = telemetry_pending_.begin();
          last_telemetry_type_ = it->first;
          message = std::move(it->second.front());
          it->second.pop_front();
          if (it->second.empty())
            telemetry_pending_.erase(it);
          have_message = true;
        }
      }
      try {
        if (reset_status)
          false_statuses();
        if (have_message && message.env.session == session_.load(std::memory_order_acquire))
          publish(message);
      } catch (const std::exception &) {
        invalid_.fetch_add(1, std::memory_order_relaxed);
      }
    }
  }
  void motion_publish_loop(Type type, const char *thread_name) {
    name_thread(thread_name);
    while (running_.load(std::memory_order_acquire)) {
      Message message;
      {
        std::unique_lock<std::mutex> lock(motion_queue_mutex_);
        motion_ready_.wait(lock, [this, type] {
          const auto it = motion_pending_.find(type);
          return !running_.load(std::memory_order_acquire) ||
                 (it != motion_pending_.end() && !it->second.empty());
        });
        if (!running_.load(std::memory_order_acquire))
          break;
        auto it = motion_pending_.find(type);
        message = std::move(it->second.front());
        it->second.pop_front();
        if (it->second.empty())
          motion_pending_.erase(it);
      }
      try {
        if (message.env.session == session_.load(std::memory_order_acquire))
          publish(message);
      } catch (const std::exception &) {
        invalid_.fetch_add(1, std::memory_order_relaxed);
      }
    }
  }
  void image_publish_loop() {
    name_thread("lite3-img-pub");
    lower_image_thread_priority();
    while (running_.load(std::memory_order_acquire)) {
      Message message;
      {
        std::unique_lock<std::mutex> lock(image_queue_mutex_);
        image_ready_.wait(lock, [this] {
          return !running_.load(std::memory_order_acquire) || !image_latest_.empty();
        });
        if (!running_.load(std::memory_order_acquire))
          break;
        auto it = image_latest_.upper_bound(last_image_type_);
        if (it == image_latest_.end())
          it = image_latest_.begin();
        last_image_type_ = it->first;
        message = std::move(it->second);
        image_latest_.erase(it);
      }
      try {
        if (message.env.session == session_.load(std::memory_order_acquire))
          publish(message);
      } catch (const std::exception &) {
        invalid_.fetch_add(1, std::memory_order_relaxed);
      }
    }
  }
  static void value(diagnostic_msgs::msg::DiagnosticStatus &s, const std::string &key,
                    const std::string &v) {
    diagnostic_msgs::msg::KeyValue kv;
    kv.key = key;
    kv.value = v;
    s.values.push_back(kv);
  }
  void report() {
    auto t = steady_seconds();
    const auto before = std::chrono::duration_cast<std::chrono::nanoseconds>(
                            std::chrono::steady_clock::now().time_since_epoch()).count();
    const auto wall = system_ns();
    const auto after = std::chrono::duration_cast<std::chrono::nanoseconds>(
                           std::chrono::steady_clock::now().time_since_epoch()).count();
    std::map<Type, Stream> streams;
    ClockStatusData clock_status;
    bool have_clock_status = false;
    bool clock_step_latched = false;
    double clock_status_received = 0;
    bool local_clock_fresh = false;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      if (local_clock_.update(before, wall, after)) {
        clock_step_latched_ = true;
        RCLCPP_ERROR(get_logger(), "PC system clock stepped; restart receiver after time sync");
      }
      streams = streams_;
      clock_status = clock_status_;
      have_clock_status = have_clock_status_;
      clock_status_received = clock_status_received_;
      clock_step_latched = clock_step_latched_;
      local_clock_fresh = local_clock_.fresh(after);
    }
    diagnostic_msgs::msg::DiagnosticArray array;
    array.header.stamp = now();
    diagnostic_msgs::msg::DiagnosticStatus link;
    link.name = prefix_ + "/gateway";
    link.hardware_id = "lite3_udp";
    const bool have_heartbeat = streams.count(Type::Heartbeat);
    const double heartbeat_age =
        have_heartbeat ? t - streams.at(Type::Heartbeat).received
                       : std::numeric_limits<double>::infinity();
    const double clock_status_age =
        have_clock_status ? t - clock_status_received
                           : std::numeric_limits<double>::infinity();
    const bool online = have_heartbeat && heartbeat_age < stale_;
    const bool clock_status_fresh = have_clock_status && clock_status_age <= 1.5;
    const bool probe_fresh =
        have_clock_status && clock_status.probe_age_ns <= clock_holdover_ns_;
    const bool source_valid =
        have_clock_status && clock_status.source_qualified &&
        clock_status.mapping_uncertainty_ns <= 2000000 && clock_status_fresh && online;
    const bool peer_valid =
        !clock_step_latched && local_clock_fresh && have_clock_status &&
        clock_status.peer_qualified && clock_status.peer_bound_ns <= 5000000 &&
        probe_fresh && clock_status_fresh && online;
    const bool valid_time = source_valid &&
                            (!require_peer_clock_for_publish_ || peer_valid);
    std::string gate_reason = "ok";
    if (clock_step_latched)
      gate_reason = "pc_clock_step_latched";
    else if (!local_clock_fresh)
      gate_reason = "pc_clock_mapping_stale";
    else if (!have_clock_status)
      gate_reason = "no_sender_clock_status";
    else if (!clock_status.source_qualified)
      gate_reason = "sender_source_time_unqualified";
    else if (require_peer_clock_for_publish_ && !clock_status.peer_qualified)
      gate_reason = "sender_peer_clock_unqualified";
    else if (require_peer_clock_for_publish_ && clock_status.peer_bound_ns > 5000000)
      gate_reason = "sender_peer_bound_exceeded";
    else if (clock_status.mapping_uncertainty_ns > 2000000)
      gate_reason = "sender_mapping_uncertainty_exceeded";
    else if (require_peer_clock_for_publish_ && !probe_fresh)
      gate_reason = "sender_probe_holdover_expired";
    else if (!clock_status_fresh)
      gate_reason = "sender_clock_status_stale";
    else if (!online)
      gate_reason = "sender_heartbeat_stale";
    std_msgs::msg::Bool valid;
    valid.data = valid_time;
    time_valid_->publish(valid);
    std_msgs::msg::Bool source_valid_msg;
    source_valid_msg.data = source_valid;
    source_time_valid_->publish(source_valid_msg);
    std_msgs::msg::Bool mapping_valid_msg;
    mapping_valid_msg.data = peer_valid;
    clock_mapping_valid_->publish(mapping_valid_msg);
    std_msgs::msg::Bool link_valid_msg;
    link_valid_msg.data = online;
    link_valid_->publish(link_valid_msg);
    link.level = valid_time ? 0 : (online ? 1 : 2);
    link.message = valid_time ? "Clock qualified; dynamic TF pending" :
                   online ? "Clock unqualified; fusion topics withheld" : "No recent sender heartbeat";
    value(link, "time_valid", valid_time ? "true" : "false");
    value(link, "source_time_valid", source_valid ? "true" : "false");
    value(link, "clock_mapping_valid", peer_valid ? "true" : "false");
    value(link, "link_valid", online ? "true" : "false");
    value(link, "require_peer_clock_for_publish",
          require_peer_clock_for_publish_ ? "true" : "false");
    value(link, "time_gate_reason", gate_reason);
    value(link, "clock_step_latched", clock_step_latched ? "true" : "false");
    value(link, "sender_publish_qualified", clock_status.qualified ? "true" : "false");
    value(link, "sender_source_qualified",
          clock_status.source_qualified ? "true" : "false");
    value(link, "sender_peer_qualified",
          clock_status.peer_qualified ? "true" : "false");
    value(link, "clock_holdover_ns", std::to_string(clock_holdover_ns_));
    value(link, "clock_status_age_ns",
          std::isfinite(clock_status_age)
              ? std::to_string(static_cast<uint64_t>(clock_status_age * 1e9))
              : std::to_string(UINT64_MAX));
    value(link, "heartbeat_age_ns",
          std::isfinite(heartbeat_age)
              ? std::to_string(static_cast<uint64_t>(heartbeat_age * 1e9))
              : std::to_string(UINT64_MAX));
    value(link, "peer_offset_ns", std::to_string(clock_status.peer_offset_ns));
    value(link, "peer_bound_ns", std::to_string(clock_status.peer_bound_ns));
    value(link, "peer_rtt_ns", std::to_string(clock_status.peer_rtt_ns));
    value(link, "mapping_uncertainty_ns", std::to_string(clock_status.mapping_uncertainty_ns));
    value(link, "probe_age_ns", std::to_string(clock_status.probe_age_ns));
    value(link, "sender_clock_jumps", std::to_string(clock_status.clock_jumps));
    value(link, "sender_probes_sent", std::to_string(clock_status.probes_sent));
    value(link, "sender_probes_received", std::to_string(clock_status.probes_received));
    value(link, "sender_probes_rejected", std::to_string(clock_status.probes_rejected));
    value(link, "sender_probe_responses_ignored",
          std::to_string(clock_status.probe_responses_ignored));
    value(link, "sender_good_samples", std::to_string(clock_status.good_samples));
    value(link, "probe_replies", std::to_string(probe_replies_.load()));
    value(link, "timestamp_policy",
          source_time_ ? "source (preserves dog measurement timeline)"
                       : "receive (not measurement time)");
    value(link, "camera_timestamp_policy",
          camera_source_time_ ? "source (preserves RGB-D pairing)" : "receive");
    value(link, "session", std::to_string(session_.load()));
    value(link, "invalid_packets", std::to_string(invalid_.load()));
    value(link, "foreign_packets", std::to_string(foreign_.load()));
    value(link, "old_packets", std::to_string(old_.load()));
    value(link, "late_fec_parity", std::to_string(late_fec_parity_.load()));
    value(link, "incomplete_expired",
          std::to_string(small_expired_.load() + large_expired_.load()));
    value(link, "assembly_evicted",
          std::to_string(small_evicted_.load() + large_evicted_.load()));
    value(link, "assembly_bytes",
          std::to_string(small_allocated_.load() + large_allocated_.load()));
    value(link, "so_rxq_ovfl_supported",
          telemetry_->rx_overflow_enabled() && images_->rx_overflow_enabled() ? "true" : "false");
    value(link, "telemetry_so_rxq_ovfl", std::to_string(telemetry_rxq_overflow_.load()));
    value(link, "image_so_rxq_ovfl", std::to_string(image_rxq_overflow_.load()));
    for (auto type : {Type::Color, Type::AlignedDepth}) {
      const auto index = static_cast<uint8_t>(type);
      const std::string name = type_name(type);
      value(link, name + "_expired", std::to_string(expired_by_type_[index].load()));
      value(link, name + "_evicted", std::to_string(evicted_by_type_[index].load()));
      value(link, name + "_missing_fragments",
            std::to_string(missing_fragments_by_type_[index].load()));
      const auto completed = completed_by_type_[index].load();
      value(link, name + "_reassembled", std::to_string(completed));
      value(link, name + "_fec_recovered_fragments",
            std::to_string(fec_recovered_by_type_[index].load()));
      value(link, name + "_reassembly_mean_ns",
            std::to_string(completed ? reassembly_ns_by_type_[index].load() / completed : 0));
      value(link, name + "_reassembly_max_ns",
            std::to_string(max_reassembly_ns_by_type_[index].load()));
      value(link, name + "_publish_overwritten",
            std::to_string(image_overwritten_[index].load()));
      value(link, name + "_ros_published",
            std::to_string(published_by_type_[index].load()));
    }
    array.status.push_back(link);
    for (int id : {2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 15, 16, 17, 18, 19, 20, 21, 22}) {
      auto type = static_cast<Type>(id);
      auto it = streams.find(type);
      bool fresh = it != streams.end() && t - it->second.received < stale_;
      diagnostic_msgs::msg::DiagnosticStatus s;
      s.name = prefix_ + "/" +
               (id >= 16 ? std::string("status_") + status_names[id - 16] : type_name(type));
      s.hardware_id = "lite3_udp";
      s.level = fresh ? 0 : 1;
      s.message = fresh ? "Received recently" : "No recent sample";
      if (it != streams.end()) {
        auto &v = it->second;
        value(s, "age_seconds", std::to_string(t - v.received));
        value(s, "source_stamp_ns", std::to_string(v.source));
        value(s, "raw_source_stamp_ns", std::to_string(v.raw_source));
        value(s, "source_clock_domain", std::to_string(static_cast<int>(v.clock)));
        value(s, "sender_system_ns", std::to_string(v.sent));
        value(s, "received", std::to_string(v.count));
        value(s, "sequence_gaps", std::to_string(v.gaps));
      }
      value(s, "publish_queue_dropped",
            std::to_string(telemetry_queue_dropped_[static_cast<uint8_t>(type)].load()));
      value(s, "ros_published",
            std::to_string(published_by_type_[static_cast<uint8_t>(type)].load()));
      array.status.push_back(s);
      if (id >= 16 && !fresh) {
        std_msgs::msg::Bool b;
        b.data = false;
        statuses_[id - 16]->publish(b);
      }
    }
    diagnostics_->publish(array);
  }
  void stop_workers() {
    running_.store(false, std::memory_order_release);
    motion_ready_.notify_all();
    telemetry_ready_.notify_all();
    image_ready_.notify_all();
    for (auto *thread : {&telemetry_rx_thread_, &image_rx_thread_, &imu_publish_thread_,
                         &odom_publish_thread_, &telemetry_publish_thread_,
                         &image_publish_thread_})
      if (thread->joinable())
        thread->join();
  }

public:
  Receiver() : Node("lite3_gateway_receiver") {
    const auto bind = declare_parameter<std::string>("bind_ip", "10.42.0.1");
    const auto sender = declare_parameter<std::string>("sender_ip", "10.42.0.2");
    int tp = declare_parameter<int>("telemetry_port", 45001),
        ip = declare_parameter<int>("image_port", 45003);
    stale_ = declare_parameter<double>("stale_timeout", 2.5);
    const double clock_holdover = declare_parameter<double>("clock_holdover_seconds", 5.0);
    if (tp < 1024 || ip < 1024 || tp > 65535 || ip > 65535 || tp == ip || !std::isfinite(stale_) ||
        stale_ < 1.1 || !std::isfinite(clock_holdover) ||
        clock_holdover < 2.5 || clock_holdover > 30.0)
      throw std::runtime_error("invalid port/stale_timeout");
    clock_holdover_ns_ = static_cast<uint64_t>(clock_holdover * 1e9);
    require_peer_clock_for_publish_ =
        declare_parameter<bool>("require_peer_clock_for_publish", true);
    prefix_ = declare_parameter<std::string>("output_prefix", "/lite3");
    if (prefix_.empty() || prefix_[0] != '/' || prefix_.back() == '/')
      throw std::runtime_error("output_prefix must be absolute with no trailing slash");
    auto policy = declare_parameter<std::string>("timestamp_policy", "source");
    if (policy != "receive" && policy != "source")
      throw std::runtime_error("invalid timestamp policy");
    source_time_ = policy == "source";
    auto camera_policy = declare_parameter<std::string>("camera_timestamp_policy", "source");
    if (camera_policy != "receive" && camera_policy != "source")
      throw std::runtime_error("invalid camera timestamp policy");
    camera_source_time_ = camera_policy == "source";
    if (!source_time_ || !camera_source_time_)
      throw std::runtime_error("time sync requires source timestamp policies");
    reply_time_probes_ = declare_parameter<bool>("reply_time_probes", true);
    frame_trace_.reset(new FrameTrace(declare_parameter<std::string>("image_trace_file", "")));
    peer_ = address(sender, 0);
    telemetry_.reset(new Socket(bind, tp));
    images_.reset(new Socket(bind, ip));
    auto sensor = rclcpp::SensorDataQoS().keep_last(5);
    auto reliable = rclcpp::QoS(1).reliable();
    const auto motion_qos_depth = declare_parameter<int>("motion_qos_depth", 200);
    if (motion_qos_depth < 10 || motion_qos_depth > 2000)
      throw std::runtime_error("motion_qos_depth must be 10..2000");
    const auto imu_fifo_depth = declare_parameter<int>("receive_imu_fifo_depth", 512);
    const auto odom_fifo_depth = declare_parameter<int>("receive_odom_fifo_depth", 128);
    if (imu_fifo_depth < 10 || imu_fifo_depth > 4096 ||
        odom_fifo_depth < 10 || odom_fifo_depth > 1024)
      throw std::runtime_error("invalid receiver motion FIFO depth");
    telemetry_queue_limits_.fill(1);
    telemetry_queue_limits_[static_cast<uint8_t>(Type::Imu)] = imu_fifo_depth;
    telemetry_queue_limits_[static_cast<uint8_t>(Type::Odom)] = odom_fifo_depth;
    for (auto *counts : {&expired_by_type_, &evicted_by_type_,
                         &missing_fragments_by_type_, &completed_by_type_,
                         &reassembly_ns_by_type_, &max_reassembly_ns_by_type_,
                         &fec_recovered_by_type_, &telemetry_queue_dropped_,
                         &image_overwritten_, &published_by_type_})
      for (auto &count : *counts)
        count.store(0, std::memory_order_relaxed);
    auto motion_qos =
        rclcpp::QoS(rclcpp::KeepLast(motion_qos_depth)).reliable();
    const auto image_qos_depth = declare_parameter<int>("image_qos_depth", 10);
    if (image_qos_depth < 1 || image_qos_depth > 100)
      throw std::runtime_error("image_qos_depth must be 1..100");
    const auto rgbd_image_qos_depth =
        declare_parameter<int>("rgbd_image_qos_depth", image_qos_depth);
    if (rgbd_image_qos_depth < 1 || rgbd_image_qos_depth > 100)
      throw std::runtime_error("rgbd_image_qos_depth must be 1..100");
    auto image_qos = rclcpp::SensorDataQoS().keep_last(image_qos_depth);
    auto rgbd_image_qos = image_qos;
    rgbd_image_qos.keep_last(rgbd_image_qos_depth);
    if (declare_parameter<bool>("image_qos_reliable", false)) {
      image_qos.reliable();
      rgbd_image_qos.reliable();
    }
    // Motion fusion consumes every sample. Keep these publishers reliable and
    // independently buffered; image/current-state topics remain low-latency
    // Best Effort streams.
    imu_ = create_publisher<sensor_msgs::msg::Imu>(prefix_ + "/imu/data", motion_qos);
    odom_ = create_publisher<nav_msgs::msg::Odometry>(prefix_ + "/leg_odom2", motion_qos);
    handle_ = create_publisher<geometry_msgs::msg::Twist>(prefix_ + "/handle_state", sensor);
    ultrasound_ =
        create_publisher<std_msgs::msg::Float64>(prefix_ + "/ultrasound_distance", sensor);
    depth_ = create_publisher<sensor_msgs::msg::Image>(prefix_ + "/camera/depth/image_rect_raw",
                                                       image_qos);
    calibration_ = create_publisher<sensor_msgs::msg::CameraInfo>(
        prefix_ + "/camera/depth/camera_info", reliable);
    color_ = create_publisher<sensor_msgs::msg::Image>(
        prefix_ + "/camera/color/image_raw", rgbd_image_qos);
    color_calibration_ = create_publisher<sensor_msgs::msg::CameraInfo>(
        prefix_ + "/camera/color/camera_info", reliable);
    aligned_depth_ = create_publisher<sensor_msgs::msg::Image>(
        prefix_ + "/camera/aligned_depth_to_color/image_raw",
        rgbd_image_qos);
    aligned_calibration_ = create_publisher<sensor_msgs::msg::CameraInfo>(
        prefix_ + "/camera/aligned_depth_to_color/camera_info", reliable);
    scale_ = create_publisher<std_msgs::msg::Float64>(prefix_ + "/camera/depth/scale_m", reliable);
    for (auto name : status_names)
      statuses_.push_back(create_publisher<std_msgs::msg::Bool>(
          prefix_ + "/sensor_status/" + name + "_isalive", reliable));
    diagnostics_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
        prefix_ + "/gateway/status", rclcpp::QoS(5));
    time_valid_ = create_publisher<std_msgs::msg::Bool>(
        prefix_ + "/gateway/time_valid", rclcpp::QoS(1).reliable().transient_local());
    source_time_valid_ = create_publisher<std_msgs::msg::Bool>(
        prefix_ + "/gateway/source_time_valid",
        rclcpp::QoS(1).reliable().transient_local());
    clock_mapping_valid_ = create_publisher<std_msgs::msg::Bool>(
        prefix_ + "/gateway/clock_mapping_valid",
        rclcpp::QoS(1).reliable().transient_local());
    link_valid_ = create_publisher<std_msgs::msg::Bool>(
        prefix_ + "/gateway/link_valid", rclcpp::QoS(1).reliable().transient_local());
    camera_tf_broadcaster_ = std::make_shared<tf2_ros::StaticTransformBroadcaster>(this);
    status_timer_ = create_wall_timer(std::chrono::milliseconds(500), [this] { report(); });
    running_.store(true, std::memory_order_release);
    try {
      telemetry_rx_thread_ = std::thread([this] { receive_loop(*telemetry_, false); });
      image_rx_thread_ = std::thread([this] { receive_loop(*images_, true); });
      imu_publish_thread_ =
          std::thread([this] { motion_publish_loop(Type::Imu, "lite3-imu-pub"); });
      odom_publish_thread_ =
          std::thread([this] { motion_publish_loop(Type::Odom, "lite3-odom-pub"); });
      telemetry_publish_thread_ = std::thread([this] { telemetry_publish_loop(); });
      image_publish_thread_ = std::thread([this] { image_publish_loop(); });
    } catch (...) {
      stop_workers();
      throw;
    }
    RCLCPP_WARN(
        get_logger(),
        "Read-only receiver; independent telemetry/image UDP receivers and IMU/odom/state/image ROS publishers; telemetry RX and motion publishers priority above image; motion_fifo=IMU:%d/Odom:%d; image_latest=1/type; timestamp_policy=%s camera_timestamp_policy=%s; motion_qos=Reliable/KeepLast(%d); require_peer_clock_for_publish=%s",
        static_cast<int>(imu_fifo_depth), static_cast<int>(odom_fifo_depth),
        policy.c_str(), camera_policy.c_str(), static_cast<int>(motion_qos_depth),
        require_peer_clock_for_publish_ ? "true" : "false");
  }
  ~Receiver() override { stop_workers(); }
};
} // namespace
int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<Receiver>());
  } catch (const std::exception &e) {
    fprintf(stderr, "receiver: %s\n", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
