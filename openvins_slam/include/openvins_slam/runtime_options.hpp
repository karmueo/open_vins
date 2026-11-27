#pragma once

#include <cstdint>
#include <functional>
#include <string>

#include "core/VioManagerOptions.h"

namespace rclcpp {
class Node;
}

namespace openvins_slam {

struct Calibration;

struct EstimatorParameters {
  std::function<int64_t(const char *, int)> integer;
  std::function<double(const char *, int)> number;
  std::function<bool(const char *, bool)> boolean;
};

// Load overrides and validate before creating the estimator or output files.
void configure_options(const EstimatorParameters &parameters, ov_msckf::VioManagerOptions &options,
                       const std::function<void(const std::string &)> &log);
void configure_options(rclcpp::Node &node, ov_msckf::VioManagerOptions &options);
std::string ros_estimator_baseline();
void resolve_imu_time_offset(rclcpp::Node &node, Calibration &calibration);

} // namespace openvins_slam
