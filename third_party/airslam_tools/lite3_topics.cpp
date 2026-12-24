// Lite3 PC gateway input for AirSLAM's MapBuilder. Run with the matching rig YAML.
#include <algorithm>
#include <array>
#include <csignal>
#include <deque>
#include <filesystem>
#include <map>
#include <opencv2/core.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include "map_builder.h"

namespace {
using Image = sensor_msgs::msg::Image;
using Imu = sensor_msgs::msg::Imu;
volatile std::sig_atomic_t stopped = 0;
void stop(int) { stopped = 1; }

class SensorInput {
 public:
  SensorInput(rclcpp::Node &node, MapBuilder &builder) : builder_(builder) {
    auto qos = rclcpp::SensorDataQoS().keep_last(60);
    for (size_t side = 0; side < 2; ++side) {
      auto name = "/lite3/camera/infra" + std::to_string(side + 1) + "/image_rect_raw";
      images_[side] = node.create_subscription<Image>(name, qos, [this, side](Image::ConstSharedPtr m) {
        if (m->encoding != "mono8" || m->width != 640 || m->height != 480 ||
            m->step < m->width || m->data.size() != m->step * size_t(m->height) ||
            m->header.frame_id != "camera_infra" + std::to_string(side+1) + "_optical_frame")
          throw std::runtime_error("Stereo image does not match the Lite3 rectified rig");
        int64_t t = rclcpp::Time(m->header.stamp).nanoseconds();
        ++image_messages[side];
        last_seen_image_[side] = std::max(last_seen_image_[side], t);
        if (t > last_image_) {
          pending_[t][side] = m;
        } else {
          ++late_images;
        }
        flush();
      });
    }
    imu_ = node.create_subscription<Imu>("/lite3/imu/data", rclcpp::SensorDataQoS().keep_last(400),
      [this](Imu::ConstSharedPtr m) {
        int64_t t = rclcpp::Time(m->header.stamp).nanoseconds();
        if (m->header.frame_id != "base_link" || t <= last_imu_)
          throw std::runtime_error("Invalid Lite3 IMU frame or non-monotonic stamp");
        ImuData sample;
        sample.timestamp = t * 1e-9;
        const auto &g = m->angular_velocity;
        const auto &a = m->linear_acceleration;
        sample.gyr = {g.x, g.y, g.z};
        sample.acc = {a.x, a.y, a.z};
        if (!sample.gyr.allFinite() || !sample.acc.allFinite())
          throw std::runtime_error("Nonfinite IMU reading");
        samples_.emplace_back(t, sample);
        if (samples_.size() > 2000) samples_.pop_front();
        last_imu_ = t;
        flush();
      });
  }
  size_t pairs = 0;
  std::array<size_t, 2> image_messages{};
  size_t missing_eye = 0;
  size_t missing_imu = 0;
  size_t late_images = 0;
  int64_t max_pair_gap_ns = 0;
  size_t pending() const { return pending_.size(); }

 private:
  void flush() {
    while (!pending_.empty()) {
      auto it = pending_.begin();
      auto &[t, sides] = *it;
      if (!sides[0] || !sides[1]) {
        const size_t missing_side = sides[0] ? 1 : 0;
        // The two DDS subscriptions may be serviced in separate bursts.
        // An image on the other side only becomes stale after its own stream advances.
        if (last_seen_image_[missing_side] <= t && pending_.size() <= 30) return;
        ++missing_eye;
      } else if (samples_.empty() || samples_.back().first <= t) {
        if (pending_.size() <= 30) return;
        ++missing_imu;
      } else if (samples_.front().first <= t) {
        if (pairs && samples_.front().first > last_image_)
          throw std::runtime_error("IMU history no longer covers preceding stereo pair");
        auto input = std::make_shared<InputData>();
        input->index = pairs;
        input->time = t * 1e-9;
        for (const auto &[stamp,sample] : samples_) {
          input->batch_imu_data.push_back(sample);
          if (stamp > t) break;
        }
        for (int side = 0; side < 2; ++side) {
          const auto &m = *sides[side];
          auto &img = side ? input->image_right : input->image_left;
          img = cv::Mat(m.height, m.width, CV_8UC1, const_cast<uint8_t*>(m.data.data()), m.step).clone();
        }
        while (samples_.size() > 1 && samples_[1].first <= t) samples_.pop_front();
        if (pairs) max_pair_gap_ns = std::max(max_pair_gap_ns, t - last_image_);
        ++pairs;
        last_image_ = t;
        pending_.erase(it);
        builder_.AddInput(input);
        continue;
      } else {
        ++missing_imu;
      }
      pending_.erase(it);
    }
  }
  MapBuilder &builder_;
  int64_t last_image_ = 0, last_imu_ = 0;
  std::array<int64_t, 2> last_seen_image_{};
  std::array<rclcpp::Subscription<Image>::SharedPtr, 2> images_;
  rclcpp::Subscription<Imu>::SharedPtr imu_;
  std::map<int64_t, std::array<Image::ConstSharedPtr, 2>> pending_;
  std::deque<std::pair<int64_t,ImuData>> samples_;
};
}

int main(int argc, char** argv) {
  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  std::signal(SIGINT, stop);
  std::signal(SIGTERM, stop);
  auto node = std::make_shared<rclcpp::Node>("lite3_airslam");
  auto param = [&](const std::string &name) { return node->declare_parameter<std::string>(name, ""); };
  auto cfg_file = param("config_path");
  VisualOdometryConfigs cfg(cfg_file, param("model_dir"));
  cfg.camera_config_path = param("camera_config_path");
  cfg.saving_dir = param("saving_dir");
  const auto out = std::filesystem::path(cfg.saving_dir);
  if (!std::filesystem::is_directory(out) || std::filesystem::exists(out / "AirSLAM_mapv0.bin"))
    throw std::runtime_error("Pass a fresh saving_dir");
  MapBuilder builder(cfg, node);
  SensorInput input(*node, builder);
  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(node);
  RCLCPP_INFO(node->get_logger(), "Ready for Lite3 stereo and IMU");
  int status = 0;
  try {
    while (!stopped && rclcpp::ok()) exec.spin_once(std::chrono::milliseconds(25));
  } catch (const std::exception &error) {
    RCLCPP_ERROR(node->get_logger(), "%s", error.what());
    status = 1;
  }
  builder.Stop();
  RCLCPP_INFO(node->get_logger(),
    "left=%zu right=%zu submitted_pairs=%zu missing_eye=%zu missing_imu=%zu late_images=%zu pending_stamps=%zu max_pair_gap_ms=%.3f",
    input.image_messages[0], input.image_messages[1], input.pairs,
    input.missing_eye, input.missing_imu, input.late_images,
    input.pending(), input.max_pair_gap_ns * 1e-6);
  if (input.pairs) {
    builder.SaveTrajectory((out / "trajectory_v0.txt").string());
    builder.SaveMap(cfg.saving_dir);
    if (!std::filesystem::exists(out / "trajectory_v0.txt") ||
        std::filesystem::file_size(out / "trajectory_v0.txt") == 0) {
      RCLCPP_ERROR(node->get_logger(), "No keyframes were saved");
      status = 1;
    }
  } else {
    RCLCPP_ERROR(node->get_logger(), "No synchronized stereo and IMU reached the estimator");
    status = 1;
  }
  rclcpp::shutdown();
  return status;
}
