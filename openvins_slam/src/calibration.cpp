#include "openvins_slam/calibration.hpp"

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <yaml-cpp/yaml.h>
#include <Eigen/Dense>
#include <cmath>
#include <optional>
#include <stdexcept>
#include "cam/CamEqui.h"
#include "utils/opencv_yaml_parse.h"
#include "utils/quat_ops.h"

namespace openvins_slam {
namespace {

bool has_node(const YAML::Node &parent, const char *name) {
  return parent && parent.IsMap() && parent[name] && !parent[name].IsNull();
}

template <int N>
Eigen::Matrix<double, N, 1> vector(const YAML::Node &node, const std::string &name) {
  if (!node || !node.IsSequence() || node.size() != N) throw std::runtime_error(name + " must have " + std::to_string(N) + " values");
  Eigen::Matrix<double, N, 1> result;
  for (int i = 0; i < N; ++i) result(i) = node[i].as<double>();
  if (!result.allFinite()) throw std::runtime_error(name + " contains non-finite values");
  return result;
}

Eigen::Matrix3d matrix3(const YAML::Node &node, const std::string &name) {
  if (!node || !node.IsSequence() || node.size() != 3) throw std::runtime_error(name + " must be a 3x3 matrix");
  Eigen::Matrix3d result;
  for (int r = 0; r < 3; ++r) result.row(r) = vector<3>(node[r], name).transpose();
  if (!result.allFinite()) throw std::runtime_error(name + " contains non-finite values");
  return result;
}

double positive_imu_or_root(const YAML::Node &imu, const YAML::Node &root, const char *name) {
  const bool in_imu = has_node(imu, name);
  const bool in_root = has_node(root, name);
  if (in_imu && in_root) throw std::runtime_error(std::string("duplicate calibration field ") + name + " in imu and root");
  const YAML::Node node = in_imu ? imu[name] : (in_root ? root[name] : YAML::Node());
  if (!node) throw std::runtime_error(std::string("missing calibration field ") + name);
  const double v = node.as<double>();
  if (!std::isfinite(v) || v <= 0) throw std::runtime_error(std::string("invalid calibration field ") + name);
  return v;
}

} // namespace

Calibration Calibration::load(const std::string &path) {
  const YAML::Node root = YAML::LoadFile(path);
  if (!root || !root.IsMap()) throw std::runtime_error("calibration file must be a YAML map");
  Calibration c;
  std::array<std::optional<double>, 2> cam_timeshift;
  for (int i = 0; i < 2; ++i) {
    const std::string name = "cam" + std::to_string(i);
    const auto n = root[name];
    if (!n || !n["distortion_model"] || n["distortion_model"].as<std::string>() != "fisheye")
      throw std::runtime_error(name + ": only fisheye calibration is supported");
    auto &cam = c.camera[i];
    const auto intrinsic = vector<4>(n["intrinsics"], name + ".intrinsics");
    const auto distortion = vector<4>(n["distortion_coeffs"], name + ".distortion_coeffs");
    cam.intrinsics << intrinsic, distortion;
    if (intrinsic(0) <= 0 || intrinsic(1) <= 0) throw std::runtime_error(name + ": invalid focal length");
    const auto resolution = vector<2>(n["resolution"], name + ".resolution");
    cam.width = static_cast<int>(resolution(0));
    cam.height = static_cast<int>(resolution(1));
    if (cam.width <= 0 || cam.height <= 0 || resolution(0) != cam.width || resolution(1) != cam.height || cam.width % 2 || cam.height % 2)
      throw std::runtime_error(name + ": resolution must contain positive even integers");
    const auto T = n["T_cam_imu"];
    if (!T || !T.IsSequence() || T.size() != 4) throw std::runtime_error(name + ": invalid T_cam_imu");
    for (int r = 0; r < 4; ++r) cam.T_cam_imu.row(r) = vector<4>(T[r], name + ".T_cam_imu").transpose();
    cam.T_cam_imu.block<3, 1>(0, 3) *= 0.001;
    const Eigen::Matrix3d R = cam.T_cam_imu.block<3, 3>(0, 0);
    if ((R.transpose() * R - Eigen::Matrix3d::Identity()).norm() > 1e-5 || std::abs(R.determinant() - 1) > 1e-5 ||
        (cam.T_cam_imu.row(3) - Eigen::RowVector4d(0, 0, 0, 1)).norm() > 1e-10)
      throw std::runtime_error(name + ": T_cam_imu is not a rigid transform");
    if (has_node(n, "timeshift_cam_imu")) {
      const double ts = n["timeshift_cam_imu"].as<double>();
      if (!std::isfinite(ts) || std::abs(ts) > 10.0) throw std::runtime_error(name + ": invalid timeshift_cam_imu");
      cam_timeshift[i] = ts;
    }
  }
  if (c.camera[0].width != c.camera[1].width || c.camera[0].height != c.camera[1].height)
    throw std::runtime_error("the two cameras must have the same dimensions");

  const bool has_ros_offset = has_node(root, "ROS.ImuTimeOffsetSec");
  const bool has_cam_timeshift = cam_timeshift[0].has_value() || cam_timeshift[1].has_value();
  if (has_ros_offset && has_cam_timeshift)
    throw std::runtime_error("calibration cannot specify both ROS.ImuTimeOffsetSec and timeshift_cam_imu");
  if (has_cam_timeshift) {
    if (cam_timeshift[0].has_value() && cam_timeshift[1].has_value() && std::abs(*cam_timeshift[0] - *cam_timeshift[1]) > 1e-6)
      throw std::runtime_error("cam0 and cam1 timeshift_cam_imu must match");
    // timeshift_cam_imu 表示 t_imu - t_cam，取反后加到 IMU 原始时间戳。
    c.imu_time_offset = -(cam_timeshift[0] ? *cam_timeshift[0] : *cam_timeshift[1]);
  } else if (has_ros_offset) {
    c.imu_time_offset = root["ROS.ImuTimeOffsetSec"].as<double>();
    if (!std::isfinite(c.imu_time_offset) || std::abs(c.imu_time_offset) > 10.0)
      throw std::runtime_error("invalid IMU time offset");
  }

  const YAML::Node imu = root["imu"];
  if (!imu || !imu.IsMap()) throw std::runtime_error("missing imu calibration section");
  c.gyro_noise = positive_imu_or_root(imu, root, "gyroscope_noise_density");
  c.gyro_walk = positive_imu_or_root(imu, root, "gyroscope_random_walk");
  c.accel_noise = positive_imu_or_root(imu, root, "accelerometer_noise_density");
  c.accel_walk = positive_imu_or_root(imu, root, "accelerometer_random_walk");

  if (has_node(imu, "imu_model")) {
    const std::string model = imu["imu_model"].as<std::string>();
    if (model != "calibrated" && model != "scale-misalignment" && model != "scale-misalignment-no-gsens")
      throw std::runtime_error("unsupported imu.imu_model: " + model);
    c.imu_model = model;
  }
  // 显式内参模型要求提供三组校正矩阵，并规定陀螺偏置别名的单位为 rad/s。
  const bool scale_model =
      (c.imu_model == "scale-misalignment" || c.imu_model == "scale-misalignment-no-gsens");
  auto load_matrix = [&](const char *name, const Eigen::Matrix3d &fallback, bool required) {
    if (has_node(imu, name)) return matrix3(imu[name], std::string("imu.") + name);
    if (required) throw std::runtime_error(std::string("missing imu.") + name + " for imu_model " + c.imu_model);
    return fallback;
  };
  const Eigen::Matrix3d M_acc = load_matrix("M_acc", Eigen::Matrix3d::Identity(), scale_model);
  const Eigen::Matrix3d M_gyro = load_matrix("M_gyro", Eigen::Matrix3d::Identity(), scale_model);
  const Eigen::Matrix3d C_gyro_i = load_matrix("C_gyro_i", Eigen::Matrix3d::Identity(), scale_model);
  const Eigen::Matrix3d A_g_sensitivity = load_matrix("A_g_sensitivity", Eigen::Matrix3d::Zero(), false);

  if ((C_gyro_i.transpose() * C_gyro_i - Eigen::Matrix3d::Identity()).norm() > 1e-5 ||
      std::abs(C_gyro_i.determinant() - 1.0) > 1e-5)
    throw std::runtime_error("imu.C_gyro_i is not an orthogonal rotation matrix");
  if (std::abs(M_acc.determinant()) <= 1e-6) throw std::runtime_error("imu.M_acc is singular");
  c.M_acc_inv = M_acc.inverse();
  if (!c.M_acc_inv.allFinite() || (M_acc * c.M_acc_inv - Eigen::Matrix3d::Identity()).norm() > 1e-6)
    throw std::runtime_error("imu.M_acc inversion failed");
  if (std::abs(M_gyro.determinant()) <= 1e-6) throw std::runtime_error("imu.M_gyro is singular");
  const Eigen::Matrix3d M_gyro_C = M_gyro * C_gyro_i;
  c.M_gyro_C_inv = M_gyro_C.inverse();
  if (!c.M_gyro_C_inv.allFinite() || (M_gyro_C * c.M_gyro_C_inv - Eigen::Matrix3d::Identity()).norm() > 1e-6)
    throw std::runtime_error("imu.M_gyro * C_gyro_i inversion failed");
  c.A_g_C = A_g_sensitivity * C_gyro_i;

  const bool has_accel_bias = has_node(imu, "accel_bias");
  const bool has_accelerometer_bias = has_node(imu, "accelerometer_bias");
  if (has_accel_bias && has_accelerometer_bias)
    throw std::runtime_error("calibration cannot specify both imu.accel_bias and imu.accelerometer_bias");
  if (has_accel_bias)
    c.accel_bias = vector<3>(imu["accel_bias"], "imu.accel_bias");
  else if (has_accelerometer_bias)
    c.accel_bias = vector<3>(imu["accelerometer_bias"], "imu.accelerometer_bias");
  else
    throw std::runtime_error("missing imu.accel_bias or imu.accelerometer_bias");

  const bool has_gyro_bias = has_node(imu, "gyro_bias");
  const bool has_gyroscope_bias = has_node(imu, "gyroscope_bias");
  if (has_gyro_bias && has_gyroscope_bias)
    throw std::runtime_error("calibration cannot specify both imu.gyro_bias and imu.gyroscope_bias");
  if (has_gyro_bias) {
    c.gyro_bias = vector<3>(imu["gyro_bias"], "imu.gyro_bias");
  } else if (has_gyroscope_bias) {
    if (!scale_model && (has_node(imu, "M_acc") || has_node(imu, "M_gyro") || has_node(imu, "C_gyro_i") ||
                         has_node(imu, "A_g_sensitivity")))
      throw std::runtime_error("imu.gyroscope_bias with intrinsic matrices requires an explicit scale-misalignment "
                               "model or imu.gyro_bias in rad/s");
    c.gyro_bias = vector<3>(imu["gyroscope_bias"], "imu.gyroscope_bias") * (scale_model ? 1.0 : (M_PI / 180.0));
  } else {
    throw std::runtime_error("missing imu.gyro_bias or imu.gyroscope_bias");
  }

  return c;
}

void Calibration::correct_imu(const Eigen::Vector3d &raw_gyro, const Eigen::Vector3d &raw_accel, bool apply_bias,
                              Eigen::Vector3d &corrected_gyro, Eigen::Vector3d &corrected_accel) const {
  const Eigen::Vector3d ba = apply_bias ? accel_bias : Eigen::Vector3d::Zero();
  const Eigen::Vector3d bg = apply_bias ? gyro_bias : Eigen::Vector3d::Zero();
  corrected_accel = M_acc_inv * (raw_accel - ba);
  corrected_gyro = M_gyro_C_inv * (raw_gyro - A_g_C * corrected_accel - bg);
}

ov_msckf::VioManagerOptions Calibration::make_options(bool half_resolution) const {
  ov_msckf::VioManagerOptions p;
  const auto path = ament_index_cpp::get_package_share_directory("ov_msckf") + "/config/euroc_mav/estimator_config.yaml";
  auto parser = std::make_shared<ov_core::YamlParser>(path);
  p.print_and_load(parser);
  if (!parser->successful()) throw std::runtime_error("cannot load baseline OpenVINS estimator configuration: " + path);

  p.state_options.num_cameras = 2;
  p.state_options.do_calib_imu_intrinsics = false;
  p.state_options.do_calib_imu_g_sensitivity = false;
  p.state_options.imu_model = ov_msckf::StateOptions::ImuModel::KALIBR;
  p.vec_dw << 1, 0, 0, 1, 0, 1;
  p.vec_da << 1, 0, 0, 1, 0, 1;
  p.vec_tg.setZero();
  const Eigen::Matrix<double, 4, 1> q_identity = ov_core::rot_2_quat(Eigen::Matrix3d::Identity());
  p.q_GYROtoIMU = q_identity;
  p.q_ACCtoIMU = q_identity;
  p.calib_camimu_dt = 0;
  p.downsample_cameras = half_resolution;
  p.use_stereo = true;
  p.use_aruco = false;
  p.use_multi_threading_subs = false;
  p.use_multi_threading_pubs = false;
  p.num_opencv_threads = 1;
  p.use_mask = false;
  p.imu_noises.sigma_w = gyro_noise;
  p.imu_noises.sigma_wb = gyro_walk;
  p.imu_noises.sigma_a = accel_noise;
  p.imu_noises.sigma_ab = accel_walk;
  auto &init = p.init_options;
  init.num_cameras = 2;
  init.use_stereo = true;
  init.downsample_cameras = half_resolution;
  init.calib_camimu_dt = 0;
  init.sigma_w = gyro_noise;
  init.sigma_wb = gyro_walk;
  init.sigma_a = accel_noise;
  init.sigma_ab = accel_walk;
  init.init_dyn_use = true;
  init.init_dyn_mle_opt_calib = false;
  init.init_dyn_mle_max_threads = 1;
  init.init_dyn_mle_max_iter = 50;
  init.init_dyn_mle_max_time = 1e6;
  init.init_dyn_bias_g.setZero();
  init.init_dyn_bias_a.setZero();
  for (int i = 0; i < 2; ++i) {
    Eigen::VectorXd intrinsics = camera[i].intrinsics;
    if (half_resolution) intrinsics.head<4>() *= 0.5;
    const int scale = half_resolution ? 2 : 1;
    auto model = std::make_shared<ov_core::CamEqui>(camera[i].width / scale, camera[i].height / scale);
    model->set_value(intrinsics);
    Eigen::VectorXd extrinsic(7);
    extrinsic.head<4>() = ov_core::rot_2_quat(camera[i].T_cam_imu.block<3, 3>(0, 0));
    extrinsic.tail<3>() = camera[i].T_cam_imu.block<3, 1>(0, 3);
    p.camera_intrinsics[i] = model;
    p.camera_extrinsics[i] = extrinsic;
    init.camera_intrinsics[i] = model;
    init.camera_extrinsics[i] = extrinsic;
  }
  return p;
}

} // namespace openvins_slam
