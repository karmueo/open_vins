#include <algorithm>
#include <charconv>
#include <chrono>
#include <csignal>
#include <cstdint>
#include <ctime>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <map>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include <yaml-cpp/yaml.h>

#include "benchmark_deadline.hpp"
#include "openvins_slam/calibration.hpp"
#include "openvins_slam/output_paths.hpp"
#include "openvins_slam/raw_io.hpp"
#include "openvins_slam/runtime_options.hpp"
#include "openvins_slam/trajectory_writer.hpp"
#include "openvins_slam/vio_estimator.hpp"

namespace {

namespace fs = std::filesystem;
using namespace openvins_slam;

constexpr char kProgram[] = "slam_from_raw_standalone";
constexpr char kUsage[] = "Usage: slam_from_raw_standalone --in-raw <directory> [--config <file>]\n"
                          "       [--cameras <calib.yaml>] [--outdir <directory>] [--cache true|false]\n"
                          "       [--benchmark-seconds <seconds>]\n"
                          "Load RAW stereo images and IMU samples and export a TUM trajectory.\n"
                          "The default config is openvins_slam/config/slam_from_bag.yaml in the source tree.\n"
                          "Omit --cameras to look for calib.yaml in the RAW directory and its parent.\n"
                          "The benchmark duration starts at RAW processing and includes estimator initialization.\n";

volatile std::sig_atomic_t interrupted = 0;

void handle_signal(int signal) { interrupted = signal; }

void check_interrupted() {
  if (interrupted)
    throw std::runtime_error("processing interrupted before committing the trajectory");
}

struct Arguments {
  fs::path raw;
  fs::path config;
  fs::path cameras;
  fs::path outdir;
  std::optional<bool> cache;
  std::optional<std::chrono::seconds> benchmark_duration;
};

Arguments parse_arguments(int argc, char **argv) {
  std::map<std::string, std::string> values{{"--in-raw", ""}, {"--config", ""}, {"--cameras", ""},
                                            {"--outdir", ""}, {"--cache", ""},  {"--benchmark-seconds", ""}};
  for (int index = 1; index < argc; ++index) {
    const auto option = values.find(argv[index]);
    if (option == values.end())
      throw std::invalid_argument(std::string("unknown argument ") + argv[index]);
    if (++index == argc || !*argv[index] || std::string_view(argv[index]).substr(0, 2) == "--")
      throw std::invalid_argument("missing value for " + option->first);
    option->second = argv[index];
  }
  Arguments args{values.at("--in-raw"), values.at("--config"), values.at("--cameras"), values.at("--outdir"), std::nullopt, std::nullopt};
  if (args.raw.empty())
    throw std::invalid_argument("--in-raw is required");
  if (args.config.empty())
    args.config = fs::path(OPENVINS_SOURCE_DIR) / "openvins_slam/config/slam_from_bag.yaml";
  const auto &cache = values.at("--cache");
  if (!cache.empty()) {
    if (cache != "true" && cache != "false")
      throw std::invalid_argument("--cache must be true or false");
    args.cache = cache == "true";
  }
  const auto &benchmark_seconds = values.at("--benchmark-seconds");
  if (!benchmark_seconds.empty()) {
    int seconds = 0;
    const auto end = benchmark_seconds.data() + benchmark_seconds.size();
    const auto result = std::from_chars(benchmark_seconds.data(), end, seconds);
    if (result.ec != std::errc{} || result.ptr != end || seconds <= 0)
      throw std::invalid_argument("--benchmark-seconds must be a positive integer");
    args.benchmark_duration = std::chrono::seconds(seconds);
  }
  return args;
}

using ParameterMap = std::map<std::string, YAML::Node>;
using ParameterSections = std::vector<std::pair<std::string, YAML::Node>>;

void append_parameters(const YAML::Node &source, ParameterMap &target, std::vector<YAML::Node> &parents) {
  if (!source.IsMap())
    throw std::runtime_error("expected a YAML mapping in merged parameters");
  if (std::any_of(parents.begin(), parents.end(), [&](const YAML::Node &parent) { return source.is(parent); }))
    throw std::runtime_error("cyclic YAML parameter merge");
  parents.push_back(source);
  if (const auto merged = source["<<"]) {
    if (merged.IsSequence()) {
      // YAML gives the first mapping in a merge sequence precedence.
      for (size_t index = merged.size(); index > 0; --index)
        append_parameters(merged[index - 1], target, parents);
    } else {
      append_parameters(merged, target, parents);
    }
  }
  for (const auto &parameter : source) {
    const auto name = parameter.first.as<std::string>();
    if (name != "<<")
      target[name].reset(parameter.second);
  }
  parents.pop_back();
}

void collect_parameter_sections(const YAML::Node &mapping, const std::string &selector, ParameterSections &sections,
                                std::vector<YAML::Node> &parents) {
  if (std::any_of(parents.begin(), parents.end(), [&](const YAML::Node &parent) { return mapping.is(parent); }))
    throw std::runtime_error("cyclic YAML parameter namespace");
  parents.push_back(mapping);
  for (const auto &entry : mapping) {
    auto name = entry.first.as<std::string>();
    if (name == "ros__parameters") {
      const auto existing = std::find_if(sections.begin(), sections.end(), [&](const auto &section) { return section.first == selector; });
      if (existing == sections.end())
        sections.emplace_back(selector, entry.second);
      else
        existing->second.reset(entry.second);
      break;
    }
    if (entry.second.IsMap()) {
      name.erase(0, name.find_first_not_of('/'));
      collect_parameter_sections(entry.second, selector + '/' + name, sections, parents);
    }
  }
  parents.pop_back();
}

bool matches_root_node(std::string_view selector, std::string_view node) {
  // A root node has one name token. A ** can consume zero or more tokens.
  bool has_single_token = false;
  while (!selector.empty()) {
    selector.remove_prefix(1);
    const auto separator = selector.find('/');
    const auto token = selector.substr(0, separator);
    if (token != "**") {
      if (has_single_token || (token != "*" && token != node))
        return false;
      has_single_token = true;
    }
    if (separator == std::string_view::npos)
      return true;
    selector.remove_prefix(separator);
  }
  return false;
}

ParameterMap select_parameters(const ParameterSections &sections, std::string_view node, bool &found) {
  ParameterMap selected;
  std::vector<YAML::Node> parents;
  const YAML::Node *exact = nullptr;
  for (const auto &[selector, parameters] : sections) {
    if (!matches_root_node(selector, node))
      continue;
    found = true;
    if (!parameters.IsMap())
      throw std::runtime_error("expected a ros__parameters mapping under " + selector);
    if (std::string_view(selector).substr(1) == node)
      exact = &parameters;
    else
      append_parameters(parameters, selected, parents);
  }
  // Later wildcard sections override earlier ones. An exact node section takes precedence over all wildcards.
  if (exact)
    append_parameters(*exact, selected, parents);
  for (const std::string key : {"in_raw", "in_bag", "cameras", "outdir"}) {
    if (selected.count(key))
      throw std::runtime_error("pass " + key + " as a command-line argument and remove it from the config YAML");
  }
  return selected;
}

ParameterMap load_parameters(const fs::path &config) {
  const auto root = YAML::LoadFile(config.string());
  if (!root.IsMap())
    throw std::runtime_error("expected a ROS parameter mapping in " + config.string());
  ParameterSections sections;
  std::vector<YAML::Node> parents;
  collect_parameter_sections(root, "", sections, parents);
  bool found = false;
  auto raw = select_parameters(sections, "slam_from_raw", found);
  auto bag = select_parameters(sections, "slam_from_bag", found);
  if (!found)
    throw std::runtime_error("no slam_from_raw or slam_from_bag parameters in " + config.string());
  if (raw.empty())
    return bag;
  return raw;
}

template <typename T> T config_value(const ParameterMap &parameters, const char *name, T fallback) {
  const auto entry = parameters.find(name);
  if (entry == parameters.end())
    return fallback;
  const auto &value = entry->second;
  if (!value.IsScalar() || value.Tag() == "!" || value.Tag() == "tag:yaml.org,2002:str")
    throw std::runtime_error(std::string("invalid config parameter ") + name);
  try {
    return value.as<T>();
  } catch (const YAML::Exception &error) {
    throw std::runtime_error(std::string("invalid config parameter ") + name + ": " + error.what());
  }
}

fs::path find_calibration(const fs::path &raw, const fs::path &requested) {
  if (!requested.empty()) {
    if (!fs::is_regular_file(requested))
      throw std::runtime_error("--cameras is not a regular file: " + requested.string());
    return requested;
  }
  for (const auto &directory : {raw, raw.parent_path()}) {
    const auto candidate = directory / "calib.yaml";
    if (fs::is_regular_file(candidate))
      return candidate;
  }
  throw std::runtime_error("calib.yaml was not found in the RAW directory or its parent. Pass --cameras <calib.yaml>");
}

fs::path output_directory(const fs::path &requested, const std::string &raw_name, std::time_t run_time) {
  if (!requested.empty())
    return fs::absolute(requested);

  std::tm local_time{};
  if (!::localtime_r(&run_time, &local_time))
    throw std::runtime_error("cannot determine the local time for the output directory");
  std::ostringstream name;
  name << raw_name << '_' << std::put_time(&local_time, "%Y%m%d%H%M%S");
  const auto parent = fs::current_path() / "output";
  fs::create_directories(parent);
  const auto directory = parent / name.str();
  if (!fs::create_directory(directory))
    throw std::runtime_error("output directory already exists: " + directory.string());
  return directory;
}

void process_raw(const Arguments &args) {
  const auto run_time = std::time(nullptr);
  auto raw = fs::absolute(args.raw);
  if (!raw.has_filename())
    raw = raw.parent_path();
  if (raw.filename() == "." || raw.filename() == "..")
    raw = fs::canonical(raw);
  if (raw.filename().empty() || !fs::is_directory(raw))
    throw std::runtime_error("--in-raw is not a RAW directory: " + raw.string());
  const auto parameters = load_parameters(args.config);
  const bool cache = args.cache ? *args.cache : config_value(parameters, "cache", true);
  const bool half_resolution = config_value(parameters, "half_resolution", true);
  const bool apply_bias = config_value(parameters, "apply_imu_bias", true);
  const auto calibration_file = find_calibration(raw, args.cameras);
  std::cout << "Calibration: " << calibration_file.string() << '\n';
  auto calibration = Calibration::load(calibration_file.string());
  calibration.set_imu_time_offset(config_value(parameters, "imu_time_offset_sec", calibration.imu_time_offset));
  std::cout << "IMU time correction: " << calibration.imu_time_offset << " s\n";

  auto options = calibration.make_options(half_resolution, OPENVINS_SOURCE_DIR "/config/euroc_mav/estimator_config.yaml");
  const EstimatorParameters overrides{[&](const char *name, int fallback) { return config_value<int64_t>(parameters, name, fallback); },
                                      [&](const char *name, int fallback) { return config_value<double>(parameters, name, fallback); },
                                      [&](const char *name, bool fallback) { return config_value(parameters, name, fallback); }};
  configure_options(overrides, options, [](const std::string &message) { std::cout << message << '\n'; });
  options.enable_active_track_visualization = false;

  if (cache)
    std::cout << "Loading RAW images into memory: " << raw.string() << '\n';
  const RawDataset input(raw.string(), cache, [] { return interrupted != 0; });
  check_interrupted();
  std::cout << "Raw input: images=" << input.image_count() << " (" << input.image_timestamps_path() << ")"
            << ", imu=" << input.imu_count() << " (" << input.imu_csv_path() << ")\n";

  const auto directory = output_directory(args.outdir, raw.filename().string(), run_time);
  const auto paths = raw_output_paths(directory.string(), raw.string(), args.config.stem().string(), false);
  TrajectoryWriter trajectory(paths.trajectory, raw.string(), "");
  VioEstimator estimator(calibration, apply_bias, std::move(options), &trajectory);
  const auto processing_start = std::chrono::steady_clock::now();
  bool benchmark_cutoff = false;
  uint64_t source_messages = 0;
  const auto finish_event = [&] {
    ++source_messages;
    benchmark_cutoff = benchmark_deadline_reached(processing_start, args.benchmark_duration, std::chrono::steady_clock::now);
    return !interrupted && !benchmark_cutoff;
  };
  input.for_each(
      [&](const RawImuSample &sample) {
        if (interrupted)
          return false;
        estimator.add_imu(sample.time_ns, sample.gyro, sample.accel);
        return finish_event();
      },
      [&](const RawImageEntry &entry, std::vector<uint8_t> &&image, const std::string &) {
        if (interrupted)
          return false;
        estimator.add_camera(entry.cam_time_ns, std::move(image));
        return finish_event();
      });
  check_interrupted();
  const bool have_poses =
      estimator.finish("raw CSV " + input.imu_csv_path(), "raw images " + input.image_timestamps_path(), benchmark_cutoff);
  estimator.report_summary(source_messages);
  check_interrupted();
  if (have_poses) {
    trajectory.prepare();
    check_interrupted();
    trajectory.commit();
  }
  estimator.report_performance(std::chrono::steady_clock::now() - processing_start);
  if (have_poses)
    std::cout << "TUM trajectory: " << trajectory.path() << std::endl;
}

} // namespace

int main(int argc, char **argv) {
  if (argc == 2 && (std::string_view(argv[1]) == "--help" || std::string_view(argv[1]) == "-h")) {
    std::cout << kUsage;
    return 0;
  }

  Arguments args;
  try {
    args = parse_arguments(argc, argv);
  } catch (const std::invalid_argument &error) {
    std::cerr << kProgram << ": " << error.what() << '\n' << kUsage;
    return 2;
  }

  std::signal(SIGINT, handle_signal);
  std::signal(SIGTERM, handle_signal);
  try {
    process_raw(args);
  } catch (const std::exception &error) {
    std::cerr << kProgram << ": " << error.what() << '\n';
    return interrupted ? 128 + interrupted : 1;
  }
  return 0;
}
