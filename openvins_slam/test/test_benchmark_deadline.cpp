#include "benchmark_deadline.hpp"

#include <chrono>
#include <iostream>
#include <optional>

int main() {
  using namespace std::chrono;
  using openvins_slam::benchmark_deadline_reached;

  const auto start = steady_clock::time_point{} + seconds(42);
  const auto tick = steady_clock::duration(1);
  for (const auto duration : {seconds(1), seconds(5)}) {
    const auto stops_at = [&](steady_clock::duration elapsed) {
      return benchmark_deadline_reached(start, duration, [&] { return start + elapsed; });
    };
    if (stops_at(duration - tick) || !stops_at(duration) || !stops_at(duration + tick)) {
      std::cerr << "Expected the benchmark to stop at " << duration.count() << " seconds\n";
      return 1;
    }
  }

  if (benchmark_deadline_reached(start, std::nullopt, [&] { return start + hours(1); })) {
    std::cerr << "Expected processing without a benchmark duration to continue\n";
    return 1;
  }
}
