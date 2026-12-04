#pragma once

#include <array>
#include <string>
#include <Eigen/Core>
#include <Eigen/Geometry>
#include "core/VioManagerOptions.h"

namespace openvins_slam {

struct CameraCalibration {
  Eigen::Matrix4d T_cam_imu = Eigen::Matrix4d::Identity();
  Eigen::Matrix<double, 8, 1> intrinsics;
  int width = 0;
  int height = 0;
};

struct Calibration {
  std::array<CameraCalibration, 2> camera;
  Eigen::Vector3d accel_bias = Eigen::Vector3d::Zero();
  Eigen::Vector3d gyro_bias = Eigen::Vector3d::Zero();
  Eigen::Matrix3d M_acc_inv = Eigen::Matrix3d::Identity();
  Eigen::Matrix3d M_gyro_C_inv = Eigen::Matrix3d::Identity();
  Eigen::Matrix3d A_g_C = Eigen::Matrix3d::Zero();
  std::string imu_model = "calibrated";
  double imu_time_offset = 0;
  double gyro_noise = 0;
  double gyro_walk = 0;
  double accel_noise = 0;
  double accel_walk = 0;

  static Calibration load(const std::string &path);
  ov_msckf::VioManagerOptions make_options(bool half_resolution) const;
  void correct_imu(const Eigen::Vector3d &raw_gyro, const Eigen::Vector3d &raw_accel, bool apply_bias,
                   Eigen::Vector3d &corrected_gyro, Eigen::Vector3d &corrected_accel) const;
};

} // namespace openvins_slam
