cmake_minimum_required(VERSION 3.16)
project(openvins_slam_standalone LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

get_filename_component(openvins_source_dir "${CMAKE_CURRENT_SOURCE_DIR}/../.." ABSOLUTE)
set(slam_source_dir "${openvins_source_dir}/openvins_slam")

find_package(Eigen3 REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs calib3d features2d)
find_package(yaml-cpp REQUIRED)

set(ENABLE_ROS OFF CACHE BOOL "Enable ROS in the OpenVINS estimator" FORCE)
add_subdirectory("${openvins_source_dir}/ov_msckf" ov_msckf EXCLUDE_FROM_ALL)

add_executable(slam_from_raw_standalone
  "${slam_source_dir}/src/slam_from_raw_standalone.cpp"
  "${slam_source_dir}/src/raw_io.cpp"
  "${slam_source_dir}/src/calibration.cpp"
  "${slam_source_dir}/src/estimator_options.cpp"
  "${slam_source_dir}/src/vio_estimator.cpp"
  "${slam_source_dir}/src/trajectory_writer.cpp")

target_compile_definitions(slam_from_raw_standalone PRIVATE
  ROS_AVAILABLE=0
  ENABLE_ARUCO_TAGS=$<BOOL:${ENABLE_ARUCO_TAGS}>
  OPENVINS_SOURCE_DIR="${openvins_source_dir}")
target_include_directories(slam_from_raw_standalone PRIVATE
  "${slam_source_dir}/include"
  "${openvins_source_dir}/ov_core/src"
  "${openvins_source_dir}/ov_init/src")
target_link_libraries(slam_from_raw_standalone PRIVATE ov_msckf_lib Eigen3::Eigen ${OpenCV_LIBRARIES} yaml-cpp)

include(CTest)
if(BUILD_TESTING)
  add_executable(test_benchmark_deadline "${slam_source_dir}/test/test_benchmark_deadline.cpp")
  target_include_directories(test_benchmark_deadline PRIVATE "${slam_source_dir}/src")
  add_test(NAME benchmark_deadline COMMAND test_benchmark_deadline)

  add_test(NAME standalone_raw
    COMMAND "${CMAKE_COMMAND}"
      "-DSTANDALONE=$<TARGET_FILE:slam_from_raw_standalone>"
      "-DSOURCE_CONFIG=${slam_source_dir}/config/slam_from_bag.yaml"
      "-DTEST_DIR=${CMAKE_CURRENT_BINARY_DIR}/test-raw"
      -P "${slam_source_dir}/test/test_standalone_raw.cmake")
endif()
