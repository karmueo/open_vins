#pragma once

#include <chrono>
#include <cstdint>
#include <deque>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "core/VioManager.h"
#include "openvins_slam/calibration.hpp"
#include "openvins_slam/imu_window.hpp"

namespace openvins_slam {

class TrajectoryWriter;

// Drives one stereo-inertial estimate and writes updated IMU poses in sensor time.
class VioEstimator {
public:
  using FrameCallback = std::function<void(int64_t, double)>;
  using UpdateCallback = std::function<void(int64_t, const std::shared_ptr<ov_msckf::State> &, const GyroSample &)>;

  VioEstimator(const Calibration &calibration, bool apply_bias, ov_msckf::VioManagerOptions options, TrajectoryWriter *trajectory,
               FrameCallback on_frame = {}, UpdateCallback on_update = {});

  void add_imu(int64_t raw_ns, const Eigen::Vector3d &gyro, const Eigen::Vector3d &accel);
  void add_camera(int64_t ns, std::vector<uint8_t> compressed_bytes);
  /// Return whether any poses were produced. A benchmark cutoff can end before initialization.
  bool finish(const std::string &imu_source, const std::string &stereo_source, bool benchmark_cutoff = false);
  void report_summary(uint64_t source_messages);
  void report_performance(std::chrono::steady_clock::duration total_duration) const;

  ov_msckf::VioManager &manager() { return manager_; }

private:
  struct CameraSample {
    int64_t ns;
    std::vector<uint8_t> compressed_bytes;
  };

  template <typename Fn> void measure_slam(Fn &&feed);
  void set_anchor(int64_t sensor_ns);
  void process_ready();
  void process_image(const CameraSample &sample, const GyroSample &gyro);

  const Calibration calibration_;
  const bool apply_bias_;
  const bool online_time_;
  const double init_window_time_;
  const int64_t offset_ns_;
  TrajectoryWriter *trajectory_;
  FrameCallback on_frame_;
  UpdateCallback on_update_;
  ov_msckf::VioManager manager_;
  std::deque<ImuSample> imu_;
  std::deque<CameraSample> pending_;
  bool have_anchor_ = false, have_propagation_ = false;
  int64_t anchor_ns_ = 0, first_imu_ns_ = 0, last_propagation_ns_ = 0, last_imu_raw_ns_ = 0, last_camera_ns_ = 0;
  int64_t initialization_ns_ = 0;
  uint64_t imu_count_ = 0, image_count_ = 0, fed_images_ = 0, pose_count_ = 0, skipped_early_ = 0, skipped_tail_ = 0;
  uint64_t msckf_updates_ = 0, frames_with_msckf_ = 0, max_slam_features_ = 0;
  std::chrono::steady_clock::time_point started_ = std::chrono::steady_clock::now();
  std::chrono::steady_clock::duration slam_compute_duration_{};
};

} // namespace openvins_slam
