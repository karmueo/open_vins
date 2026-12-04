#include <gtest/gtest.h>
#include <Eigen/Dense>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <limits>
#include <sstream>
#include <string>
#include <unistd.h>
#include "openvins_slam/calibration.hpp"
#include "utils/quat_ops.h"
#include "openvins_slam/runtime_options.hpp"
#include "openvins_slam/imu_window.hpp"
#include "cam/CamEqui.h"

namespace {

class CalibrationTest : public ::testing::Test {
protected:
  void SetUp() override {
    char name[] = "/tmp/openvins_calibration_XXXXXX";
    const int fd = mkstemp(name);
    ASSERT_GE(fd, 0);
    close(fd);
    path_ = name;
    std::ofstream out(path_);
    out << R"(
cam0:
  T_cam_imu: [[1, 0, 0, 45], [0, 1, 0, 2], [0, 0, 1, -19], [0, 0, 0, 1]]
  intrinsics: [600, 601, 960, 540]
  distortion_model: fisheye
  distortion_coeffs: [0.1, 0.2, 0.3, 0.4]
  resolution: [1920, 1080]
cam1:
  T_cam_imu: [[1, 0, 0, -55], [0, 1, 0, 2], [0, 0, 1, -19], [0, 0, 0, 1]]
  intrinsics: [602, 603, 961, 541]
  distortion_model: fisheye
  distortion_coeffs: [0.2, 0.3, 0.4, 0.5]
  resolution: [1920, 1080]
imu:
  accelerometer_bias: [1, 2, 3]
  gyroscope_bias: [180, 90, 0]
accelerometer_noise_density: 0.006
accelerometer_random_walk: 0.003
gyroscope_noise_density: 0.001
gyroscope_random_walk: 0.0002
ROS.ImuTimeOffsetSec: -0.005
)";
  }
  void TearDown() override { if (!path_.empty()) unlink(path_.c_str()); }
  std::string path_;
};

TEST_F(CalibrationTest, ConvertsUnitsAndBothOptionSets) {
  const auto c = openvins_slam::Calibration::load(path_);
  EXPECT_NEAR(c.camera[0].T_cam_imu(0, 3), 0.045, 1e-12);
  EXPECT_NEAR(c.camera[1].T_cam_imu(0, 3), -0.055, 1e-12);
  EXPECT_NEAR(c.gyro_bias.x(), M_PI, 1e-12);
  EXPECT_NEAR(c.gyro_bias.y(), M_PI / 2, 1e-12);
  EXPECT_DOUBLE_EQ(c.accel_bias.y(), 2);
  EXPECT_DOUBLE_EQ(c.imu_time_offset, -0.005);
  const auto p = c.make_options(true);
  EXPECT_DOUBLE_EQ(p.calib_camimu_dt, 0);
  EXPECT_DOUBLE_EQ(p.init_options.calib_camimu_dt, 0);
  EXPECT_TRUE(p.downsample_cameras);
  EXPECT_TRUE(p.init_options.downsample_cameras);
  EXPECT_EQ(p.camera_intrinsics.at(0)->w(), 960);
  EXPECT_EQ(p.init_options.camera_intrinsics.at(0)->h(), 540);
  EXPECT_DOUBLE_EQ(p.camera_intrinsics.at(0)->get_value()(0), 300);
  EXPECT_DOUBLE_EQ(p.init_options.camera_intrinsics.at(1)->get_value()(2), 480.5);
  EXPECT_NEAR(p.camera_extrinsics.at(0)(4), 0.045, 1e-12);
  EXPECT_TRUE((ov_core::quat_2_Rot(p.camera_extrinsics.at(0).head(4)) - Eigen::Matrix3d::Identity()).norm() < 1e-12);
  EXPECT_DOUBLE_EQ(p.imu_noises.sigma_w, 0.001);
  EXPECT_DOUBLE_EQ(p.init_options.sigma_a, 0.006);
  EXPECT_TRUE(p.state_options.do_calib_camera_pose);
  EXPECT_TRUE(p.state_options.do_calib_camera_intrinsics);
  EXPECT_TRUE(p.state_options.do_calib_camera_timeoffset);
  EXPECT_FALSE(p.use_multi_threading_subs);
  EXPECT_EQ(p.num_opencv_threads, 1);
  EXPECT_TRUE(p.init_options.init_dyn_use);
  const auto full = c.make_options(false);
  EXPECT_EQ(full.camera_intrinsics.at(0)->w(), 1920);
  EXPECT_DOUBLE_EQ(full.camera_intrinsics.at(0)->get_value()(0), 600);
}

TEST_F(CalibrationTest, MissingTimeOffsetDefaultsToZero) {
  std::ifstream in(path_);
  std::string s((std::istreambuf_iterator<char>(in)), {});
  const auto pos = s.find("ROS.ImuTimeOffsetSec:");
  ASSERT_NE(pos, std::string::npos);
  const auto end = s.find('\n', pos);
  ASSERT_NE(end, std::string::npos);
  s.erase(pos, end - pos + 1);
  std::ofstream(path_) << s;
  const auto c = openvins_slam::Calibration::load(path_);
  EXPECT_DOUBLE_EQ(c.imu_time_offset, 0);
}

/** @brief 验证单目时差可独立生效，空的旧字段不参与冲突判断。 */
TEST_F(CalibrationTest, LoadsTimeshiftFromEitherCamera) {
  std::ifstream in(path_); // 基础双目标定。
  std::string baseline((std::istreambuf_iterator<char>(in)), {}); // 保留相机和 IMU 的必需字段。
  const std::string legacy = "ROS.ImuTimeOffsetSec: -0.005"; // 替换为未设置的旧时差。
  baseline.replace(baseline.find(legacy), legacy.size(), "ROS.ImuTimeOffsetSec: null");
  for (const std::string camera : {"cam0:\n", "cam1:\n"}) {
    SCOPED_TRACE(camera);
    std::string yaml = baseline; // 仅在本轮对应的相机下设置时差。
    yaml.insert(yaml.find(camera) + camera.size(), "  timeshift_cam_imu: 0.007\n");
    std::ofstream(path_) << yaml;
    EXPECT_DOUBLE_EQ(openvins_slam::Calibration::load(path_).imu_time_offset, -0.007);
  }
}

/** @brief 验证新字段为空时仍可使用旧时差。 */
TEST_F(CalibrationTest, LoadsLegacyOffsetWithNullCameraTimeshift) {
  std::ifstream in(path_); // 使用含有效旧时差的基础标定。
  std::string yaml((std::istreambuf_iterator<char>(in)), {}); // 添加空的新时差字段。
  yaml.insert(yaml.find("cam0:\n") + std::string("cam0:\n").size(), "  timeshift_cam_imu: null\n");
  std::ofstream(path_) << yaml;
  EXPECT_DOUBLE_EQ(openvins_slam::Calibration::load(path_).imu_time_offset, -0.005);
}

/** @brief 验证默认模型保留旧偏置单位，显式内参模型可用旧偏置别名。 */
TEST_F(CalibrationTest, UsesExplicitModelToResolveLegacyGyroBiasUnits) {
  std::ifstream in(path_); // 基础标定使用 deg/s 的 gyroscope_bias。
  const std::string baseline((std::istreambuf_iterator<char>(in)), {}); // 保留未修改的测试输入。
  const auto imu_fields = baseline.find("\nimu:\n") + std::string("\nimu:\n").size(); // IMU 字段插入点。
  const std::string identity_matrices = // 显式内参模型所需的三组矩阵。
      "  M_acc: [[1, 0, 0], [0, 1, 0], [0, 0, 1]]\n"
      "  M_gyro: [[1, 0, 0], [0, 1, 0], [0, 0, 1]]\n"
      "  C_gyro_i: [[1, 0, 0], [0, 1, 0], [0, 0, 1]]\n";
  auto yaml = baseline; // 为三种配置依次生成测试输入。
  yaml.insert(imu_fields, "  imu_model: calibrated\n");
  std::ofstream(path_) << yaml;
  EXPECT_NEAR(openvins_slam::Calibration::load(path_).gyro_bias.x(), M_PI, 1e-12);

  yaml = baseline;
  yaml.insert(imu_fields, identity_matrices);
  std::ofstream(path_) << yaml;
  EXPECT_THROW(openvins_slam::Calibration::load(path_), std::runtime_error);

  yaml.insert(imu_fields, "  imu_model: scale-misalignment-no-gsens\n");
  std::ofstream(path_) << yaml;
  EXPECT_DOUBLE_EQ(openvins_slam::Calibration::load(path_).gyro_bias.x(), 180.0);
}

TEST_F(CalibrationTest, RejectsInvalidTimeOffset) {
  std::ifstream in(path_);
  std::string s((std::istreambuf_iterator<char>(in)), {});
  const std::string field = "ROS.ImuTimeOffsetSec: -0.005";
  const auto pos = s.find(field);
  ASSERT_NE(pos, std::string::npos);
  s.replace(pos, field.size(), "ROS.ImuTimeOffsetSec: 11.0");
  std::ofstream(path_) << s;
  EXPECT_THROW(openvins_slam::Calibration::load(path_), std::runtime_error);
}

TEST_F(CalibrationTest, RejectsUnsupportedModel) {
  std::ifstream in(path_);
  std::string s((std::istreambuf_iterator<char>(in)), {});
  const auto pos = s.find("distortion_model: fisheye");
  ASSERT_NE(pos, std::string::npos);
  s.replace(pos, std::string("distortion_model: fisheye").size(), "distortion_model: unsupported");
  std::ofstream(path_) << s;
  EXPECT_THROW(openvins_slam::Calibration::load(path_), std::runtime_error);
}

TEST_F(CalibrationTest, LoadsNewFormatAndCorrectsImuIntrinsics) {
  const Eigen::Matrix3d C_gyro_i =
      (Eigen::AngleAxisd(0.015, Eigen::Vector3d(0.2, -0.3, 0.9).normalized())).toRotationMatrix();
  Eigen::Matrix3d M_acc;
  M_acc << 0.995, 0.0, 0.0, -0.001, 0.998, 0.0, -0.002, -0.003, 1.001;
  Eigen::Matrix3d M_gyro;
  M_gyro << 0.988, 0.0, 0.0, -0.0015, 1.014, 0.0, 0.003, 0.0005, 0.999;
  Eigen::Matrix3d A_g_sens;
  A_g_sens << 0.001, -0.002, 0.003, 0.002, 0.001, -0.001, -0.001, 0.002, 0.004;

  auto mat_yaml = [](const Eigen::Matrix3d &m) {
    std::ostringstream ss;
    ss << std::setprecision(16) << "[[" << m(0, 0) << ", " << m(0, 1) << ", " << m(0, 2) << "], ["
       << m(1, 0) << ", " << m(1, 1) << ", " << m(1, 2) << "], ["
       << m(2, 0) << ", " << m(2, 1) << ", " << m(2, 2) << "]]";
    return ss.str();
  };

  std::ofstream(path_) << "cam0:\n"
                       << "  T_cam_imu: [[1, 0, 0, 44.3], [0, -1, 0, 1.9], [0, 0, -1, -9.1], [0, 0, 0, 1]]\n"
                       << "  timeshift_cam_imu: 0.0071688532182790322\n"
                       << "  intrinsics: [679.4, 679.5, 975.6, 549.1]\n"
                       << "  distortion_model: fisheye\n"
                       << "  distortion_coeffs: [0.4, 0.1, -0.1, 0.07]\n"
                       << "  resolution: [1920, 1080]\n"
                       << "cam1:\n"
                       << "  T_cam_imu: [[1, 0, 0, -54.9], [0, -1, 0, 1.9], [0, 0, -1, -8.4], [0, 0, 0, 1]]\n"
                       << "  T_cam1_cam0: [[1, 0, 0, -99.2], [0, 1, 0, 0], [0, 0, 1, 0.7], [0, 0, 0, 1]]\n"
                       << "  timeshift_cam_imu: 0.0071688532182790322\n"
                       << "  intrinsics: [676.5, 676.7, 988.0, 511.8]\n"
                       << "  distortion_model: fisheye\n"
                       << "  distortion_coeffs: [0.4, 0.1, -0.1, 0.07]\n"
                       << "  resolution: [1920, 1080]\n"
                       << "imu:\n"
                       << "  imu_model: scale-misalignment-no-gsens\n"
                       << "  accelerometer_noise_density: 0.0038\n"
                       << "  accelerometer_random_walk: 0.0051\n"
                       << "  gyroscope_noise_density: 0.00042\n"
                       << "  gyroscope_random_walk: 0.00056\n"
                       << "  gyro_bias: [0.0025, 0.0071, -0.0046]\n"
                       << "  accel_bias: [0.0185, -0.1006, -0.6251]\n"
                       << "  M_acc: " << mat_yaml(M_acc) << "\n"
                       << "  M_gyro: " << mat_yaml(M_gyro) << "\n"
                       << "  A_g_sensitivity: " << mat_yaml(A_g_sens) << "\n"
                       << "  C_gyro_i: " << mat_yaml(C_gyro_i) << "\n";

  const auto c = openvins_slam::Calibration::load(path_);
  EXPECT_NEAR(c.imu_time_offset, -0.0071688532182790322, 1e-12);
  EXPECT_EQ(c.imu_model, "scale-misalignment-no-gsens");
  EXPECT_NEAR(c.gyro_bias.x(), 0.0025, 1e-12);
  EXPECT_NEAR(c.gyro_bias.y(), 0.0071, 1e-12);
  EXPECT_NEAR(c.gyro_bias.z(), -0.0046, 1e-12);
  EXPECT_NEAR(c.accel_bias.z(), -0.6251, 1e-12);
  EXPECT_DOUBLE_EQ(c.accel_noise, 0.0038);
  EXPECT_DOUBLE_EQ(c.accel_walk, 0.0051);
  EXPECT_DOUBLE_EQ(c.gyro_noise, 0.00042);
  EXPECT_DOUBLE_EQ(c.gyro_walk, 0.00056);

  const auto opts = c.make_options(false);
  EXPECT_DOUBLE_EQ(opts.imu_noises.sigma_w, 0.00042);
  EXPECT_DOUBLE_EQ(opts.imu_noises.sigma_wb, 0.00056);
  EXPECT_DOUBLE_EQ(opts.imu_noises.sigma_a, 0.0038);
  EXPECT_DOUBLE_EQ(opts.imu_noises.sigma_ab, 0.0051);
  EXPECT_DOUBLE_EQ(opts.init_options.sigma_w, 0.00042);
  EXPECT_DOUBLE_EQ(opts.init_options.sigma_a, 0.0038);
  EXPECT_FALSE(opts.state_options.do_calib_imu_intrinsics);
  EXPECT_FALSE(opts.state_options.do_calib_imu_g_sensitivity);

  const Eigen::Vector3d raw_gyro(0.41, -0.22, 0.15);
  const Eigen::Vector3d raw_accel(0.35, 9.72, -0.81);
  Eigen::Vector3d corr_gyro, corr_accel;
  c.correct_imu(raw_gyro, raw_accel, true, corr_gyro, corr_accel);
  const Eigen::Vector3d expected_accel = M_acc.inverse() * (raw_accel - c.accel_bias);
  const Eigen::Vector3d expected_gyro =
      (M_gyro * C_gyro_i).inverse() * (raw_gyro - A_g_sens * C_gyro_i * expected_accel - c.gyro_bias);
  EXPECT_LT((corr_accel - expected_accel).norm(), 1e-12);
  EXPECT_LT((corr_gyro - expected_gyro).norm(), 1e-12);

  c.correct_imu(raw_gyro, raw_accel, false, corr_gyro, corr_accel);
  const Eigen::Vector3d expected_accel_nobias = M_acc.inverse() * raw_accel;
  const Eigen::Vector3d expected_gyro_nobias =
      (M_gyro * C_gyro_i).inverse() * (raw_gyro - A_g_sens * C_gyro_i * expected_accel_nobias);
  EXPECT_LT((corr_accel - expected_accel_nobias).norm(), 1e-12);
  EXPECT_LT((corr_gyro - expected_gyro_nobias).norm(), 1e-12);
}

TEST_F(CalibrationTest, RejectsConflictingOrInvalidNewFormatFields) {
  auto write_and_expect_throw = [&](const std::string &yaml_text, const char *label) {
    SCOPED_TRACE(label);
    std::ofstream(path_) << yaml_text;
    EXPECT_THROW(openvins_slam::Calibration::load(path_), std::runtime_error);
  };

  const std::string valid_new = R"(
cam0:
  T_cam_imu: [[1, 0, 0, 44], [0, 1, 0, 2], [0, 0, 1, -9], [0, 0, 0, 1]]
  timeshift_cam_imu: 0.007
  intrinsics: [600, 601, 960, 540]
  distortion_model: fisheye
  distortion_coeffs: [0.1, 0.2, 0.3, 0.4]
  resolution: [1920, 1080]
cam1:
  T_cam_imu: [[1, 0, 0, -55], [0, 1, 0, 2], [0, 0, 1, -9], [0, 0, 0, 1]]
  timeshift_cam_imu: 0.007
  intrinsics: [602, 603, 961, 541]
  distortion_model: fisheye
  distortion_coeffs: [0.2, 0.3, 0.4, 0.5]
  resolution: [1920, 1080]
imu:
  imu_model: scale-misalignment-no-gsens
  accelerometer_noise_density: 0.004
  accelerometer_random_walk: 0.005
  gyroscope_noise_density: 0.0004
  gyroscope_random_walk: 0.0005
  gyro_bias: [0.001, 0.002, -0.003]
  accel_bias: [0.01, -0.02, -0.03]
  M_acc: [[1, 0, 0], [0, 1, 0], [0, 0, 1]]
  M_gyro: [[1, 0, 0], [0, 1, 0], [0, 0, 1]]
  C_gyro_i: [[1, 0, 0], [0, 1, 0], [0, 0, 1]]
)";

  write_and_expect_throw(valid_new + "ROS.ImuTimeOffsetSec: -0.007\n", "both_time_offsets");

  {
    std::string s = valid_new;
    const auto pos = s.rfind("timeshift_cam_imu: 0.007");
    s.replace(pos, std::string("timeshift_cam_imu: 0.007").size(), "timeshift_cam_imu: 0.009");
    write_and_expect_throw(s, "mismatched_timeshift");
  }
  {
    std::string s = valid_new;
    s.replace(s.find("timeshift_cam_imu: 0.007"), std::string("timeshift_cam_imu: 0.007").size(),
              "timeshift_cam_imu: 11.0");
    write_and_expect_throw(s, "out_of_range_timeshift");
  }
  {
    std::string s = valid_new;
    s.replace(s.find("imu_model: scale-misalignment-no-gsens"),
              std::string("imu_model: scale-misalignment-no-gsens").size(), "imu_model: unknown-model");
    write_and_expect_throw(s, "unsupported_imu_model");
  }
  {
    std::string s = valid_new;
    const auto pos = s.find("  M_acc:");
    s.erase(pos, s.find('\n', pos) - pos + 1);
    write_and_expect_throw(s, "missing_M_acc");
  }
  {
    std::string s = valid_new;
    s.replace(s.find("M_gyro: [[1, 0, 0], [0, 1, 0], [0, 0, 1]]"),
              std::string("M_gyro: [[1, 0, 0], [0, 1, 0], [0, 0, 1]]").size(),
              "M_gyro: [[1, 0, 0], [0, 0, 0], [0, 0, 1]]");
    write_and_expect_throw(s, "singular_M_gyro");
  }
  {
    std::string s = valid_new;
    s.replace(s.find("C_gyro_i: [[1, 0, 0], [0, 1, 0], [0, 0, 1]]"),
              std::string("C_gyro_i: [[1, 0, 0], [0, 1, 0], [0, 0, 1]]").size(),
              "C_gyro_i: [[2, 0, 0], [0, 1, 0], [0, 0, 1]]");
    write_and_expect_throw(s, "non_orthogonal_C_gyro_i");
  }
  write_and_expect_throw(valid_new + "  gyroscope_bias: [0, 0, 0]\n", "duplicate_gyro_bias");
  write_and_expect_throw(valid_new + "gyroscope_noise_density: 0.001\n", "duplicate_noise_in_root");
}

class RuntimeOptionsTest : public ::testing::Test {
protected:
  void SetUp() override { if (!rclcpp::ok()) rclcpp::init(0, nullptr); }
  void TearDown() override { rclcpp::shutdown(); }
};

TEST_F(RuntimeOptionsTest, InheritsBaselineAndAppliesOverridesBeforeStateCreation) {
  ov_msckf::VioManagerOptions p;
  p.num_pts = 200;
  p.state_options.do_calib_camera_pose = true;
  auto node = std::make_shared<rclcpp::Node>("inherited_options");
  openvins_slam::configure_options(*node, p);
  EXPECT_EQ(p.num_pts, 200);
  EXPECT_TRUE(p.state_options.do_calib_camera_pose);
  rclcpp::NodeOptions options;
  options.parameter_overrides({rclcpp::Parameter("num_pts", 401), rclcpp::Parameter("init_max_features", 101),
      rclcpp::Parameter("max_clones", 15), rclcpp::Parameter("max_slam", 0),
      rclcpp::Parameter("max_slam_in_update", 30), rclcpp::Parameter("max_msckf_in_update", 80),
      rclcpp::Parameter("fast_threshold", 12), rclcpp::Parameter("grid_x", 6), rclcpp::Parameter("grid_y", 4),
      rclcpp::Parameter("min_px_dist", 7.2), rclcpp::Parameter("calib_cam_extrinsics", false),
      rclcpp::Parameter("calib_cam_intrinsics", false), rclcpp::Parameter("calib_cam_timeoffset", true)});
  auto override_node = std::make_shared<rclcpp::Node>("overridden_options", options);
  openvins_slam::configure_options(*override_node, p);
  EXPECT_EQ(p.num_pts / 2, 200);
  EXPECT_EQ(p.init_options.init_max_features, 101);
  EXPECT_EQ(p.state_options.max_clone_size, 15);
  EXPECT_EQ(p.state_options.max_slam_features, 0);
  EXPECT_EQ(p.state_options.max_slam_in_update, 30);
  EXPECT_EQ(p.state_options.max_msckf_in_update, 80);
  EXPECT_EQ(p.fast_threshold, 12);
  EXPECT_EQ(p.grid_x, 6);
  EXPECT_EQ(p.grid_y, 4);
  EXPECT_EQ(p.min_px_dist, 8);
  EXPECT_FALSE(p.state_options.do_calib_camera_pose);
  EXPECT_FALSE(p.state_options.do_calib_camera_intrinsics);
  EXPECT_TRUE(p.state_options.do_calib_camera_timeoffset);
}

TEST_F(RuntimeOptionsTest, RejectsInvalidCountsDistancesAndTypes) {
  const std::vector<rclcpp::Parameter> cases = {
      {"num_pts", 1}, {"init_max_features", 1}, {"max_clones", 1}, {"max_slam", -1},
      {"max_slam_in_update", 0}, {"max_msckf_in_update", 0}, {"fast_threshold", 0},
      {"grid_x", 0}, {"grid_y", -1}, {"min_px_dist", 0.0}, {"min_px_dist", -1.0},
      {"min_px_dist", std::numeric_limits<double>::infinity()},
      {"min_px_dist", std::numeric_limits<double>::quiet_NaN()},
      {"num_pts", int64_t{2147483648}}, {"num_pts", 2.5}, {"calib_cam_extrinsics", "yes"}};
  for (const auto &parameter : cases) {
    rclcpp::NodeOptions options;
    options.parameter_overrides({parameter});
    rclcpp::Node node("invalid_options", options);
    ov_msckf::VioManagerOptions p;
    EXPECT_THROW(openvins_slam::configure_options(node, p), std::exception) << parameter.get_name();
  }
}

TEST_F(RuntimeOptionsTest, RejectsInitializationFeatureCountsBelowCoreMinimum) {
  for (int count = 2; count < 15; ++count) {
    SCOPED_TRACE(count);
    rclcpp::NodeOptions overrides;
    overrides.parameter_overrides({rclcpp::Parameter("init_max_features", count)});
    rclcpp::Node node("invalid_initialization_features", overrides);
    ov_msckf::VioManagerOptions p;
    try {
      openvins_slam::configure_options(node, p);
      FAIL() << "Expected initialization feature count to be rejected";
    } catch (const std::runtime_error &error) {
      EXPECT_NE(std::string(error.what()).find("init_max_features must be an integer in [15, INT_MAX]"),
                std::string::npos);
    }
  }
}

TEST_F(RuntimeOptionsTest, AcceptsInitializationFeatureCountAtCoreMinimum) {
  rclcpp::NodeOptions overrides;
  overrides.parameter_overrides({rclcpp::Parameter("init_max_features", 15)});
  rclcpp::Node node("minimum_initialization_features", overrides);
  ov_msckf::VioManagerOptions p;
  ASSERT_NO_THROW(openvins_slam::configure_options(node, p));
  EXPECT_EQ(p.init_options.init_max_features, 15);
  // Verify that the accepted boundary also passes the core initializer's validation.
  p.init_options.print_and_load_initializer();
}

TEST_F(RuntimeOptionsTest, RejectsTrackerGeometryThatWouldProduceEmptyGrids) {
  for (const auto &parameter : std::vector<rclcpp::Parameter>{{"grid_x", 65}, {"grid_y", 49}, {"min_px_dist", 48.1}}) {
    rclcpp::NodeOptions overrides;
    overrides.parameter_overrides({parameter});
    rclcpp::Node node("invalid_tracker_geometry", overrides);
    ov_msckf::VioManagerOptions p;
    p.camera_intrinsics[0] = std::make_shared<ov_core::CamEqui>(64, 48);
    EXPECT_THROW(openvins_slam::configure_options(node, p), std::runtime_error);
  }
}

TEST(ImuWindow, HandlesResidualSignCoverageAndInvalidHistory) {
  using namespace openvins_slam;
  constexpr int64_t camera = 1000000000;
  EXPECT_EQ(imu_target_ns(camera, 0.025), 1025000000);
  EXPECT_EQ(imu_target_ns(camera, -0.025), 975000000);
  // Fixed correction applies to readings only; the target contains just the residual.
  EXPECT_EQ(imu_coverage(imu_target_ns(camera, 0.025), 900000000, 950000000, 1010000000, false, 0), ImuCoverage::Wait);
  EXPECT_EQ(imu_coverage(imu_target_ns(camera, -0.025), 900000000, 950000000, 1010000000, false, 0), ImuCoverage::Ready);
  EXPECT_EQ(imu_coverage(800000000, 900000000, 950000000, 1010000000, false, 0), ImuCoverage::Early);
  EXPECT_THROW(imu_coverage(940000000, 900000000, 950000000, 1010000000, false, 0), std::runtime_error);
  EXPECT_THROW(imu_coverage(990000000, 900000000, 950000000, 1010000000, true, 995000000), std::runtime_error);
  EXPECT_THROW(imu_target_ns(camera, std::numeric_limits<double>::quiet_NaN()), std::runtime_error);
  EXPECT_THROW(imu_target_ns(camera, std::numeric_limits<double>::max()), std::runtime_error);
}

TEST(ImuWindow, KeepsSlidingHistoryAndInterpolatesBothResidualSigns) {
  using namespace openvins_slam;
  std::deque<ImuSample> samples;
  for (int i = 0; i <= 10; ++i)
    samples.push_back({1000000000 + i * 10000000, Eigen::Vector3d(i, 2 * i, -i), Eigen::Vector3d::Zero()});
  retain_imu_window(samples, 1020000000);
  EXPECT_EQ(samples.front().ns, 1020000000);
  const auto positive = interpolate_gyro(samples, imu_target_ns(1050000000, 0.015), 0.01);
  const auto negative = interpolate_gyro(samples, imu_target_ns(1050000000, -0.015), 0.01);
  EXPECT_DOUBLE_EQ(positive.gyro.x(), 6.5);
  EXPECT_DOUBLE_EQ(negative.gyro.x(), 3.5);
  EXPECT_DOUBLE_EQ(positive.gyro.y(), 13);
  EXPECT_NEAR(positive.variance, 0.005, 1e-15);
  EXPECT_THROW(interpolate_gyro(samples, 1010000000, 0.01), std::runtime_error);
  EXPECT_THROW(interpolate_gyro(samples, 1110000000, 0.01), std::runtime_error);
}

} // namespace
