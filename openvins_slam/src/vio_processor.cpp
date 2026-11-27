#include "openvins_slam/vio_processor.hpp"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <thread>
#include <unordered_map>
#include <utility>

#if __has_include(<cv_bridge/cv_bridge.hpp>)
#include <cv_bridge/cv_bridge.hpp>
#else
#include <cv_bridge/cv_bridge.h>
#endif
#include <rcl/arguments.h>
#include <rclcpp/serialization.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>

namespace openvins_slam {
namespace {

constexpr int64_t kNanos = 1000000000LL;

template <class T>
void write_message(McapOutput *out, const std::string &topic, const std::string &type, const T &message, int64_t time_ns) {
  if (!out) return;
  rclcpp::SerializedMessage serialized;
  rclcpp::Serialization<T> serializer;
  serializer.serialize_message(&message, &serialized);
  out->write_serialized(topic, type, serialized, static_cast<uint64_t>(time_ns));
}

} // namespace

int64_t VioProcessor::stamp_ns(const builtin_interfaces::msg::Time &t) {
  if (t.sec < 0 || t.nanosec >= kNanos) throw std::runtime_error("invalid sensor header timestamp");
  return static_cast<int64_t>(t.sec) * kNanos + t.nanosec;
}

VioProcessor::VioProcessor(const rclcpp::Node::SharedPtr &node, const Calibration &calibration, bool realtime, bool visualize,
                           bool apply_bias, bool record_debug, bool record_points, std::string imu_source, std::string stereo_source,
                           McapOutput *output, TrajectoryWriter *trajectory, ov_msckf::VioManagerOptions options)
    : node_(node), calibration_(calibration), publish_results_(realtime || visualize), record_debug_(record_debug),
      record_points_(record_points), online_extrinsics_(options.state_options.do_calib_camera_pose), imu_source_(std::move(imu_source)),
      stereo_source_(std::move(stereo_source)), output_(output),
      estimator_(
          calibration, apply_bias, std::move(options), trajectory,
          [this](int64_t ns, double tracking_time) { publish_frame(ns, tracking_time); },
          [this](int64_t ns, const std::shared_ptr<ov_msckf::State> &state, const GyroSample &gyro) { publish_update(ns, state, gyro); }) {
  auto regular = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
  for (int i = 0; i < 3; ++i) {
    pose_publishers_[i] = node_->create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(pose_names_[i], regular);
    path_publishers_[i] = node_->create_publisher<nav_msgs::msg::Path>(path_names_[i], regular);
    paths_[i].header.frame_id = "odom";
  }
  odom_publisher_ = node_->create_publisher<nav_msgs::msg::Odometry>("/openvins/odom", regular);
  tf_publisher_ = node_->create_publisher<tf2_msgs::msg::TFMessage>("/tf", rclcpp::QoS(100).reliable());
  static_tf_publisher_ = node_->create_publisher<tf2_msgs::msg::TFMessage>("/tf_static", regular);
  image_publisher_ = node_->create_publisher<sensor_msgs::msg::Image>("/openvins/tracking_image", regular);
  points_publisher_ = node_->create_publisher<sensor_msgs::msg::PointCloud2>("/openvins/points", regular);
  clock_publisher_ = node_->create_publisher<rosgraph_msgs::msg::Clock>("/clock", rclcpp::QoS(1).reliable());
  if (publish_results_) node_->set_parameter(rclcpp::Parameter("use_sim_time", true));
}

void VioProcessor::pace(uint64_t log_ns) {
  if (!have_pace_start_) {
    first_log_ns_ = log_ns;
    wall_start_ = std::chrono::steady_clock::now();
    have_pace_start_ = true;
  }
  if (log_ns < first_log_ns_) throw std::runtime_error("input log timestamps are not monotonic");
  const auto target = wall_start_ + std::chrono::nanoseconds(log_ns - first_log_ns_);
  while (rclcpp::ok() && std::chrono::steady_clock::now() < target) {
    const auto remaining = target - std::chrono::steady_clock::now();
    std::this_thread::sleep_for(std::min(remaining, std::chrono::steady_clock::duration(std::chrono::milliseconds(20))));
  }
}

void VioProcessor::on_source_message() {
  ++source_messages_;
  if ((source_messages_ % 2000) == 0) rclcpp::spin_some(node_);
}

void VioProcessor::add_imu(int64_t raw_ns, const Eigen::Vector3d &gyro, const Eigen::Vector3d &accel) {
  estimator_.add_imu(raw_ns, gyro, accel);
}

void VioProcessor::add_camera(int64_t ns, std::vector<uint8_t> compressed_bytes) { estimator_.add_camera(ns, std::move(compressed_bytes)); }

void VioProcessor::publish_frame(int64_t ns, double tracking_time) {
  if (publish_results_) {
    last_clock_.clock = ros_time(ns);
    has_clock_ = true;
    clock_publisher_->publish(last_clock_);
  }
  if (!online_extrinsics_ && !has_static_tf_) {
    static_tf_ = make_static_tf(calibration_, ns);
    has_static_tf_ = true;
    write_message(output_, "/tf_static", "tf2_msgs/msg/TFMessage", static_tf_, ns);
    if (publish_results_) static_tf_publisher_->publish(static_tf_);
  }
  if (publish_results_ || (output_ && (record_debug_ || record_points_)))
    publish_debug(ns, tracking_time);
}

void VioProcessor::publish_update(int64_t ns, const std::shared_ptr<ov_msckf::State> &state, const GyroSample &gyro) {
  last_snapshot_ = make_snapshot(state, calibration_, ns, gyro.gyro, gyro.variance);
  has_snapshot_ = true;
  for (int i = 0; i < 3; ++i) {
    geometry_msgs::msg::PoseStamped pose;
    pose.header = last_snapshot_.poses[i].header;
    pose.pose = last_snapshot_.poses[i].pose.pose;
    paths_[i].header = pose.header;
    paths_[i].poses.push_back(pose);
    write_message(output_, pose_names_[i], "geometry_msgs/msg/PoseWithCovarianceStamped", last_snapshot_.poses[i], ns);
  }
  write_message(output_, "/openvins/odom", "nav_msgs/msg/Odometry", last_snapshot_.odom, ns);
  write_message(output_, "/tf", "tf2_msgs/msg/TFMessage", last_snapshot_.tf, ns);
  if (publish_results_) publish_last();
}

void VioProcessor::publish_debug(int64_t ns, double tracking_time) {
  if (publish_results_ || (output_ && record_debug_)) {
    const auto image = estimator_.manager().get_historical_viz_image();
    if (!image.empty()) {
      std_msgs::msg::Header h;
      h.frame_id = "cam0_optical";
      h.stamp = ros_time(ns);
      last_image_ = *cv_bridge::CvImage(h, "bgr8", image).toImageMsg();
      has_image_ = true;
      if (publish_results_) image_publisher_->publish(last_image_);
      if (record_debug_) write_message(output_, "/openvins/tracking_image", "sensor_msgs/msg/Image", last_image_, ns);
    }
  }
  if (!publish_results_ && !(output_ && (record_points_ || record_debug_))) return;
  double current_time = -1;
  std::unordered_map<size_t, Eigen::Vector3d> positions, uvd;
  estimator_.manager().get_active_tracks(current_time, positions, uvd);
  if (std::abs(current_time - tracking_time) > 1e-8)
    return;
  sensor_msgs::msg::PointCloud2 cloud;
  cloud.header.frame_id = "odom";
  cloud.header.stamp = ros_time(ns);
  sensor_msgs::PointCloud2Modifier modifier(cloud);
  modifier.setPointCloud2FieldsByString(1, "xyz");
  size_t n = 0;
  for (const auto &entry : positions) if (entry.second.allFinite()) ++n;
  modifier.resize(n);
  sensor_msgs::PointCloud2Iterator<float> x(cloud, "x"), y(cloud, "y"), z(cloud, "z");
  for (const auto &entry : positions) {
    if (!entry.second.allFinite()) continue;
    *x = static_cast<float>(entry.second.x()); *y = static_cast<float>(entry.second.y()); *z = static_cast<float>(entry.second.z());
    ++x; ++y; ++z;
  }
  last_points_ = std::move(cloud);
  has_points_ = true;
  if (publish_results_) points_publisher_->publish(last_points_);
  if (record_points_ || record_debug_) write_message(output_, "/openvins/points", "sensor_msgs/msg/PointCloud2", last_points_, ns);
}

void VioProcessor::publish_last(bool include_debug) {
  for (int i = 0; i < 3; ++i) {
    pose_publishers_[i]->publish(last_snapshot_.poses[i]);
    path_publishers_[i]->publish(paths_[i]);
  }
  odom_publisher_->publish(last_snapshot_.odom);
  tf_publisher_->publish(last_snapshot_.tf);
  if (include_debug && has_image_) image_publisher_->publish(last_image_);
  if (include_debug && has_points_) points_publisher_->publish(last_points_);
}

void VioProcessor::finish() {
  estimator_.finish(imu_source_, stereo_source_);
  // Record each complete trajectory once, at its last accepted pose time.
  // Live Path publishing remains available during processing.
  for (int i = 0; i < 3; ++i)
    write_message(output_, path_names_[i], "nav_msgs/msg/Path", paths_[i], stamp_ns(paths_[i].header.stamp));
  estimator_.report_summary(source_messages_);
}

void VioProcessor::report_performance(std::chrono::steady_clock::duration total_duration) const {
  estimator_.report_performance(total_duration);
}

void VioProcessor::hold() {
  while (rclcpp::ok()) {
    try {
      if (has_snapshot_) publish_last(true);
      if (has_clock_) clock_publisher_->publish(last_clock_);
      if (has_static_tf_) static_tf_publisher_->publish(static_tf_);
      rclcpp::spin_some(node_);
    } catch (const std::exception &) {
      // Ctrl+C may invalidate the ROS context between ok() and publish().
      if (!rclcpp::ok()) return;
      throw;
    }
    for (int i = 0; i < 10 && rclcpp::ok(); ++i) std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }
}

void reject_legacy_parameters(rclcpp::Node &node) {
  const auto &overrides = node.get_node_parameters_interface()->get_parameter_overrides();
  for (const auto *legacy : {"outbag", "trajectory_file", "save_trajectory", "rviz_enable"})
    if (overrides.count(legacy))
      throw std::runtime_error(std::string("removed parameter ") + legacy + "; use outdir, save_mcap and rviz2");
}

std::string resolve_config_name(rclcpp::Node &node) {
  const auto &overrides = node.get_node_parameters_interface()->get_parameter_overrides();
  std::string inferred_name;
  if (!overrides.count("config_name")) {
    const auto context = node.get_node_base_interface()->get_context()->get_rcl_context();
    const auto allocator = rcl_get_default_allocator();
    char **files = nullptr;
    const int count = rcl_arguments_get_param_files_count(&context->global_arguments);
    if (rcl_arguments_get_param_files(&context->global_arguments, allocator, &files) != RCL_RET_OK)
      throw std::runtime_error("cannot read ROS parameter file names");
    if (count > 0) inferred_name = std::filesystem::path(files[count - 1]).stem().string();
    for (int i = 0; i < count; ++i) allocator.deallocate(files[i], allocator.state);
    if (files) allocator.deallocate(files, allocator.state);
  }
  return node.declare_parameter<std::string>("config_name", inferred_name);
}

std::string resolve_calibration_path(const std::string &cameras,
                                     const std::vector<std::filesystem::path> &candidates,
                                     const rclcpp::Logger &logger, const std::string &missing_hint) {
  if (!cameras.empty()) return cameras;
  std::error_code filesystem_error;
  for (const auto &candidate : candidates) {
    if (std::filesystem::is_regular_file(candidate, filesystem_error)) {
      RCLCPP_INFO(logger, "Parameter cameras not set; using calibration file: %s", candidate.c_str());
      return candidate.string();
    }
  }
  throw std::runtime_error("parameter cameras is empty and " + missing_hint + "; pass -p cameras:=/path/to/calib.yaml");
}

void commit_outputs(TrajectoryWriter *trajectory, McapOutput *output, const std::string &outbag) {
  if (!rclcpp::ok()) throw std::runtime_error("processing interrupted; outputs were not committed");
  if (trajectory) trajectory->prepare();
  if (!rclcpp::ok()) throw std::runtime_error("processing interrupted; outputs were not committed");
  bool output_committed = false;
  if (output) {
    output->commit();
    output_committed = true;
  }
  if (trajectory) {
    try {
      if (!rclcpp::ok()) throw std::runtime_error("processing interrupted before trajectory file commit");
      trajectory->commit();
    } catch (const std::exception &e) {
      if (output_committed)
        throw std::runtime_error("output MCAP already committed at " + outbag + "; trajectory file not committed: " + e.what());
      throw;
    }
  }
}

} // namespace openvins_slam
