#include "openvins_slam/vio_estimator.hpp"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <utility>

#include <opencv2/imgcodecs.hpp>

#include "openvins_slam/trajectory_writer.hpp"
#include "state/State.h"
#include "utils/sensor_data.h"

namespace openvins_slam {
namespace {

constexpr int64_t kNanos = 1000000000LL;

} // namespace

VioEstimator::VioEstimator(const Calibration &calibration, bool apply_bias, ov_msckf::VioManagerOptions options,
                           TrajectoryWriter *trajectory, FrameCallback on_frame, UpdateCallback on_update)
    : calibration_(calibration), apply_bias_(apply_bias), online_time_(options.state_options.do_calib_camera_timeoffset),
      init_window_time_(options.init_options.init_window_time),
      offset_ns_(static_cast<int64_t>(std::llround(calibration_.imu_time_offset * kNanos))), trajectory_(trajectory),
      on_frame_(std::move(on_frame)), on_update_(std::move(on_update)), manager_(options) {}

template <typename Fn> void VioEstimator::measure_slam(Fn &&feed) {
  const auto start = std::chrono::steady_clock::now();
  feed();
  slam_compute_duration_ += std::chrono::steady_clock::now() - start;
}

void VioEstimator::set_anchor(int64_t sensor_ns) {
  if (!have_anchor_) {
    anchor_ns_ = sensor_ns;
    have_anchor_ = true;
  }
}

void VioEstimator::add_imu(int64_t raw_ns, const Eigen::Vector3d &gyro, const Eigen::Vector3d &accel) {
  if (imu_count_ && raw_ns <= last_imu_raw_ns_)
    throw std::runtime_error("IMU header timestamps must increase strictly");
  last_imu_raw_ns_ = raw_ns;
  ++imu_count_;
  set_anchor(raw_ns);
  if ((offset_ns_ > 0 && raw_ns > std::numeric_limits<int64_t>::max() - offset_ns_) || (offset_ns_ < 0 && raw_ns < -offset_ns_))
    throw std::runtime_error("IMU time offset overflows timestamp");
  ImuSample sample;
  sample.ns = raw_ns + offset_ns_;
  if (imu_count_ == 1)
    first_imu_ns_ = sample.ns;
  sample.gyro = gyro;
  sample.accel = accel;
  if (!sample.gyro.allFinite() || !sample.accel.allFinite())
    throw std::runtime_error("non-finite IMU reading");
  if (apply_bias_) {
    sample.gyro -= calibration_.gyro_bias;
    sample.accel -= calibration_.accel_bias;
  }
  ov_core::ImuData data;
  data.timestamp = static_cast<double>(sample.ns - anchor_ns_) / kNanos;
  data.wm = sample.gyro;
  data.am = sample.accel;
  measure_slam([&] { manager_.feed_measurement_imu(data); });
  imu_.push_back(sample);
  process_ready();
}

void VioEstimator::add_camera(int64_t ns, std::vector<uint8_t> compressed_bytes) {
  if (image_count_ && ns <= last_camera_ns_)
    throw std::runtime_error("camera header timestamps must increase strictly");
  last_camera_ns_ = ns;
  ++image_count_;
  set_anchor(ns);
  pending_.push_back({ns, std::move(compressed_bytes)});
  process_ready();
}

void VioEstimator::process_ready() {
  while (!pending_.empty() && !imu_.empty()) {
    const double residual = online_time_ ? manager_.get_state()->_calib_dt_CAMtoIMU->value()(0) : 0.0;
    const auto t = imu_target_ns(pending_.front().ns, residual);
    const auto coverage =
        imu_coverage(t, first_imu_ns_, imu_.front().ns, imu_.back().ns, online_time_ && have_propagation_, last_propagation_ns_);
    if (coverage == ImuCoverage::Early) {
      ++skipped_early_;
      pending_.pop_front();
      continue;
    }
    if (coverage == ImuCoverage::Wait)
      break;
    // Match the core's retained window; a later negative residual can require older readings.
    int64_t retain = t;
    if (online_time_) {
      const auto state = manager_.get_state();
      double oldest = state->margtimestep();
      if (!manager_.initialized() || !std::isfinite(oldest))
        oldest = double(t - anchor_ns_) / kNanos - init_window_time_ - 0.10;
      retain = std::min(t, anchor_ns_ + static_cast<int64_t>(oldest * kNanos));
    }
    retain_imu_window(imu_, retain);
    const auto gyro = interpolate_gyro(imu_, t, calibration_.gyro_noise);
    process_image(pending_.front(), gyro);
    const auto state = manager_.get_state();
    if (manager_.initialized() && std::abs(state->_timestamp - double(pending_.front().ns - anchor_ns_) / kNanos) < 1e-8) {
      last_propagation_ns_ = t;
      have_propagation_ = true;
    }
    pending_.pop_front();
  }
}

void VioEstimator::process_image(const CameraSample &sample, const GyroSample &gyro) {
  const auto &bytes = sample.compressed_bytes;
  if (bytes.empty())
    throw std::runtime_error("empty compressed stereo image");
  cv::Mat compressed(1, static_cast<int>(bytes.size()), CV_8UC1, const_cast<unsigned char *>(bytes.data()));
  cv::Mat stereo = cv::imdecode(compressed, cv::IMREAD_GRAYSCALE);
  if (stereo.empty())
    throw std::runtime_error("cannot decode compressed stereo image");
  const int width = calibration_.camera[0].width;
  const int height = calibration_.camera[0].height;
  if (stereo.cols != width * 2 || stereo.rows != height)
    throw std::runtime_error("stereo image dimensions differ from calibration");
  ov_core::CameraData input;
  input.timestamp = double(sample.ns - anchor_ns_) / kNanos;
  input.sensor_ids = {0, 1};
  input.images = {stereo(cv::Rect(0, 0, width, height)), stereo(cv::Rect(width, 0, width, height))};
  input.masks = {cv::Mat::zeros(height, width, CV_8UC1), cv::Mat::zeros(height, width, CV_8UC1)};
  measure_slam([&] { manager_.feed_measurement_camera(input); });
  ++fed_images_;
  if (on_frame_)
    on_frame_(sample.ns, input.timestamp);
  if (!manager_.initialized())
    return;
  auto state = manager_.get_state();
  imu_target_ns(sample.ns, state->_calib_dt_CAMtoIMU->value()(0));
  if (std::abs(state->_timestamp - input.timestamp) > 1e-8)
    return;
  if (!initialization_ns_)
    initialization_ns_ = sample.ns;
  const auto accepted_features = manager_.get_good_features_MSCKF().size();
  msckf_updates_ += accepted_features;
  frames_with_msckf_ += accepted_features != 0;
  max_slam_features_ = std::max(max_slam_features_, state->_features_SLAM.size());
  if (trajectory_) {
    if (!state->_imu->value().allFinite())
      throw std::runtime_error("estimator produced a non-finite IMU state");
    Eigen::Quaterniond orientation(state->_imu->Rot().transpose());
    orientation.normalize();
    if (!orientation.coeffs().allFinite())
      throw std::runtime_error("estimator produced a non-finite IMU orientation");
    trajectory_->write(sample.ns, state->_imu->pos(), orientation);
  }
  if (on_update_)
    on_update_(sample.ns, state, gyro);
  ++pose_count_;
}

void VioEstimator::finish(const std::string &imu_source, const std::string &stereo_source) {
  process_ready();
  skipped_tail_ += pending_.size();
  pending_.clear();
  if (imu_count_ == 0)
    throw std::runtime_error("input contains no messages for IMU " + imu_source);
  if (image_count_ == 0)
    throw std::runtime_error("input contains no messages for stereo " + stereo_source);
  if (pose_count_ == 0)
    throw std::runtime_error("OpenVINS did not initialize or produce an updated state");
}

void VioEstimator::report_summary(uint64_t source_messages) {
  std::cout << "SUMMARY source_messages=" << source_messages << " imu=" << imu_count_ << " images=" << image_count_
            << " fed_images=" << fed_images_ << " pose_updates=" << pose_count_ << " skipped_no_early_imu=" << skipped_early_
            << " skipped_no_tail_imu=" << skipped_tail_ << " msckf_updates=" << msckf_updates_
            << " frames_with_msckf=" << frames_with_msckf_ << " max_slam_features=" << max_slam_features_
            << " initialized_at_sensor_ns=" << initialization_ns_
            << " elapsed_seconds=" << std::chrono::duration<double>(std::chrono::steady_clock::now() - started_).count() << std::endl;
  const auto state = manager_.get_state();
  const double residual = state->_calib_dt_CAMtoIMU->value()(0);
  std::cout << std::setprecision(12) << "FINAL_CALIBRATION fixed_imu_correction_sec=" << calibration_.imu_time_offset
            << " residual_cam_to_corrected_imu_sec=" << residual
            << " effective_raw_imu_correction_sec=" << calibration_.imu_time_offset - residual << '\n';
  for (int i = 0; i < 2; ++i) {
    const auto camera = state->_cam_intrinsics_cameras.at(i);
    std::cout << "FINAL_CALIBRATION cam" << i << " tracking_resolution=" << camera->w() << 'x' << camera->h()
              << " intrinsics=" << state->_cam_intrinsics.at(i)->value().transpose()
              << " extrinsics_q_ItoC_p_IinC=" << state->_calib_IMUtoCAM.at(i)->value().transpose() << '\n';
  }
}

void VioEstimator::report_performance(std::chrono::steady_clock::duration total_duration) const {
  const double total_seconds = std::chrono::duration<double>(total_duration).count();
  const double slam_seconds = std::chrono::duration<double>(slam_compute_duration_).count();
  const double average_fps = total_seconds > 0 ? static_cast<double>(fed_images_) / total_seconds : 0.0;
  const double slam_average_fps = slam_seconds > 0 ? static_cast<double>(fed_images_) / slam_seconds : 0.0;
  // Keep formatting local so the existing summary and other logs retain their precision.
  std::ostringstream line;
  line << std::fixed << std::setprecision(6) << "PERFORMANCE processed_frames=" << fed_images_ << " total_seconds=" << total_seconds
       << " average_fps=" << average_fps << " slam_compute_seconds=" << slam_seconds << " slam_average_fps=" << slam_average_fps;
  std::cout << line.str() << std::endl;
}

} // namespace openvins_slam
