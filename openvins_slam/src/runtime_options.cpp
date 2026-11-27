#include "openvins_slam/runtime_options.hpp"

#include "openvins_slam/calibration.hpp"
#include <stdexcept>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <rclcpp/rclcpp.hpp>

namespace openvins_slam {

std::string ros_estimator_baseline() {
  return ament_index_cpp::get_package_share_directory("ov_msckf") + "/config/euroc_mav/estimator_config.yaml";
}

void configure_options(rclcpp::Node &node, ov_msckf::VioManagerOptions &p) {
  const EstimatorParameters parameters{[&](const char *name, int fallback) { return node.declare_parameter<int64_t>(name, fallback); },
                                       [&](const char *name, int fallback) -> double {
                                         rcl_interfaces::msg::ParameterDescriptor descriptor;
                                         descriptor.dynamic_typing = true;
                                         const auto distance = node.declare_parameter(name, rclcpp::ParameterValue(fallback), descriptor);
                                         if (distance.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER)
                                           return distance.get<int64_t>();
                                         if (distance.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE)
                                           return distance.get<double>();
                                         throw std::runtime_error(std::string(name) + " must be a finite positive number");
                                       },
                                       [&](const char *name, bool fallback) { return node.declare_parameter<bool>(name, fallback); }};
  configure_options(parameters, p, [&](const std::string &message) { RCLCPP_INFO(node.get_logger(), "%s", message.c_str()); });
}

void resolve_imu_time_offset(rclcpp::Node &node, Calibration &calibration) {
  constexpr auto name = "imu_time_offset_sec";
  const double file_offset = calibration.imu_time_offset;
  const auto &overrides = node.get_node_parameters_interface()->get_parameter_overrides();
  const auto offset = overrides.find(name);
  const bool offset_overridden = offset != overrides.end();
  const bool integer_offset = offset_overridden && offset->second.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER;
  const double default_offset = integer_offset ? static_cast<double>(offset->second.get<int64_t>()) : file_offset;
  // Keep the declared ROS parameter a double when YAML supplies integer seconds.
  calibration.set_imu_time_offset(
      node.declare_parameter<double>(name, default_offset, rcl_interfaces::msg::ParameterDescriptor{}, integer_offset));
  if (offset_overridden) {
    RCLCPP_WARN(node.get_logger(), "Explicit IMU time correction: %.9f s (calibration file: %.9f s)", calibration.imu_time_offset,
                file_offset);
  } else if (file_offset != 0.0) {
    RCLCPP_INFO(node.get_logger(), "Using IMU time correction from calibration: %.9f s", calibration.imu_time_offset);
  } else {
    RCLCPP_INFO(node.get_logger(), "Using IMU time correction: %.9f s (calibration value or 0.0 if absent)", calibration.imu_time_offset);
  }
}
} // namespace openvins_slam
