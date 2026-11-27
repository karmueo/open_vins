#pragma once

#include <chrono>
#include <optional>

namespace openvins_slam {

template <typename Now>
bool benchmark_deadline_reached(std::chrono::steady_clock::time_point start, std::optional<std::chrono::seconds> duration,
                                Now now) {
  return duration && now() >= start + *duration;
}

} // namespace openvins_slam
