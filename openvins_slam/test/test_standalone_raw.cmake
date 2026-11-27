cmake_minimum_required(VERSION 3.16)

execute_process(COMMAND "${STANDALONE}" --help RESULT_VARIABLE status OUTPUT_VARIABLE help)
if(NOT status STREQUAL "0" OR NOT help MATCHES "--in-raw.*--config")
  message(FATAL_ERROR "Standalone help failed (${status}): ${help}")
endif()

foreach(seconds IN ITEMS 0 -1 1.5 2147483648)
  execute_process(
    COMMAND "${STANDALONE}" --in-raw unused --benchmark-seconds "${seconds}"
    RESULT_VARIABLE status ERROR_VARIABLE error OUTPUT_QUIET)
  if(NOT status STREQUAL "2" OR NOT error MATCHES "--benchmark-seconds must be a positive integer")
    message(FATAL_ERROR "Expected invalid benchmark duration ${seconds} to be rejected (${status}): ${error}")
  endif()
endforeach()

file(MAKE_DIRECTORY "${TEST_DIR}")
string(RANDOM LENGTH 12 test_id)
set(test_root "${TEST_DIR}/${test_id}")
set(raw_dir "${test_root}/recording.v1")
set(out_dir "${test_root}/results")
file(MAKE_DIRECTORY "${raw_dir}/aligned" "${raw_dir}/images" "${out_dir}")
file(WRITE "${test_root}/calib.yaml" [=[
cam0:
  T_cam_imu: [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]]
  intrinsics: [100, 100, 80, 60]
  distortion_model: fisheye
  distortion_coeffs: [0, 0, 0, 0]
  resolution: [160, 120]
cam1:
  T_cam_imu: [[1, 0, 0, -50], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]]
  intrinsics: [100, 100, 80, 60]
  distortion_model: fisheye
  distortion_coeffs: [0, 0, 0, 0]
  resolution: [160, 120]
imu:
  accelerometer_bias: [0, 0, 0]
  gyroscope_bias: [0, 0, 0]
accelerometer_noise_density: 0.006
accelerometer_random_walk: 0.003
gyroscope_noise_density: 0.001
gyroscope_random_walk: 0.0002
ROS.ImuTimeOffsetSec: 0.001
]=])
file(WRITE "${raw_dir}/aligned/image_timestamps.txt" "image_file,cam_time_ns\nframe.pgm,1000000001\n")
file(WRITE "${raw_dir}/aligned/imu.csv"
  "time_ns,gyro_x_rad_s,gyro_y_rad_s,gyro_z_rad_s,acc_x_m_s2,acc_y_m_s2,acc_z_m_s2\n"
  "990000000,0,0,0,0,0,9.81\n1020000000,0,0,0,0,0,9.81\n")
string(REPEAT "0 " 38400 pixels)
file(WRITE "${raw_dir}/images/frame.pgm" "P2\n320 120\n255\n${pixels}\n")

# A single stereo frame reaches the estimator but cannot initialize it.
set(trajectory "${out_dir}/openvins_recording.v1_slam_from_bag_trajectory.txt")
file(WRITE "${trajectory}" "previous trajectory\n")
execute_process(
  COMMAND "${STANDALONE}" --in-raw "${raw_dir}/" --config "${SOURCE_CONFIG}" --outdir "${out_dir}" --cache false
  WORKING_DIRECTORY "${test_root}"
  RESULT_VARIABLE status OUTPUT_VARIABLE output ERROR_VARIABLE error)
if(NOT status STREQUAL "1" OR NOT error MATCHES "did not initialize" OR NOT output MATCHES "Effective num_pts=400")
  message(FATAL_ERROR "Expected the existing profile to reach the estimator (${status}): ${output}\n${error}")
endif()
file(READ "${trajectory}" previous)
file(GLOB outputs "${out_dir}/*")
if(NOT previous STREQUAL "previous trajectory\n" OR NOT outputs STREQUAL trajectory)
  message(FATAL_ERROR "Failed processing modified the previous trajectory or left extra files: ${outputs}")
endif()

file(WRITE "${test_root}/invalid.yaml" [=[
defaults: &defaults
  num_pts: 1
slam_from_bag:
  ros__parameters:
    num_pts: 400
/slam_from_raw:
  ros__parameters:
    <<: *defaults
]=])
execute_process(
  COMMAND "${STANDALONE}" --in-raw "${raw_dir}" --config "${test_root}/invalid.yaml"
  WORKING_DIRECTORY "${test_root}"
  RESULT_VARIABLE status ERROR_VARIABLE error OUTPUT_QUIET)
if(NOT status STREQUAL "1" OR NOT error MATCHES "num_pts must be an integer in \\[2, INT_MAX\\]")
  message(FATAL_ERROR "Expected inherited RAW parameters to be validated (${status}): ${error}")
endif()

foreach(raw_selector IN ITEMS [=[/**/slam_from_raw:
  ros__parameters:
    num_pts: 140
]=] [=[/**:
  slam_from_raw:
    ros__parameters:
      num_pts: 140
]=])
  file(WRITE "${test_root}/wildcard.yaml" [=[
slam_from_bag:
  ros__parameters:
    num_pts: 400
slam_from_raw:
  ros__parameters:
    grid_x: 4
    imu_time_offset_sec: 0
/*:
  ros__parameters:
    grid_x: 6
    num_pts: 200
]=] "${raw_selector}" [=[
/*/slam_from_raw:
  ros__parameters:
    num_pts: 180
]=])
  execute_process(
    COMMAND "${STANDALONE}" --in-raw "${raw_dir}" --config "${test_root}/wildcard.yaml" --outdir "${out_dir}"
    WORKING_DIRECTORY "${test_root}"
    RESULT_VARIABLE status OUTPUT_VARIABLE output ERROR_VARIABLE error)
  if(NOT status STREQUAL "1" OR NOT error MATCHES "did not initialize"
     OR NOT output MATCHES "Effective num_pts=140\n" OR NOT output MATCHES "Effective grid_x=4\n"
     OR NOT output MATCHES "IMU time correction: 0 s\n")
    message(FATAL_ERROR "Expected RAW wildcard and exact parameters to match launch precedence (${status}): ${output}\n${error}")
  endif()
endforeach()

file(WRITE "${test_root}/bag_wildcard.yaml" [=[
/**/slam_from_bag:
  ros__parameters:
    num_pts: 160
]=])
execute_process(
  COMMAND "${STANDALONE}" --in-raw "${raw_dir}" --config "${test_root}/bag_wildcard.yaml" --outdir "${out_dir}"
  WORKING_DIRECTORY "${test_root}"
  RESULT_VARIABLE status OUTPUT_VARIABLE output ERROR_VARIABLE error)
if(NOT status STREQUAL "1" OR NOT error MATCHES "did not initialize" OR NOT output MATCHES "Effective num_pts=160\n")
  message(FATAL_ERROR "Expected RAW to fall back to matching BAG wildcards (${status}): ${output}\n${error}")
endif()

file(WRITE "${test_root}/motion.yaml" [=[
defaults: &defaults
  num_pts: 1
  save_mcap: true
  realtime: true
  rviz2: true
slam_from_raw:
  ros__parameters:
    <<: *defaults
    half_resolution: false
    num_pts: 160
    init_max_features: 100
    min_px_dist: 8
    max_slam: 0
    try_zupt: true
    imu_time_offset_sec: 0.002
    calib_cam_intrinsics: false
    calib_cam_extrinsics: false
    calib_cam_timeoffset: false
]=])

# Repeat a textured stereo pair for initialization, then move the scene and IMU.
set(seed 9453)
set(stereo "P2\n320 120\n255\n")
set(shifted_stereo "${stereo}")
foreach(row RANGE 1 120)
  set(left)
  foreach(column RANGE 1 160)
    math(EXPR seed "(1103515245 * ${seed} + 12345) & 0x7fffffff")
    math(EXPR pixel "(${seed} >> 16) & 255")
    list(APPEND left "${pixel}")
  endforeach()
  list(SUBLIST left 157 3 border)
  list(SUBLIST left 3 -1 right)
  list(APPEND right ${border})
  list(SUBLIST right 3 -1 moved_right)
  list(APPEND moved_right ${border})
  list(JOIN left " " left_pixels)
  list(JOIN right " " right_pixels)
  list(JOIN moved_right " " moved_right_pixels)
  string(APPEND stereo "${left_pixels} ${right_pixels}\n")
  string(APPEND shifted_stereo "${right_pixels} ${moved_right_pixels}\n")
endforeach()
file(WRITE "${raw_dir}/images/frame.pgm" "${stereo}")
file(WRITE "${raw_dir}/images/shifted.pgm" "${shifted_stereo}")

set(camera_index "image_file,cam_time_ns\n")
set(camera_times)
foreach(frame RANGE 0 39)
  math(EXPR time_ns "1793850304000000001 + ${frame} * 100000000")
  math(EXPR seconds "${time_ns} / 1000000000")
  math(EXPR tenths "${frame} % 10")
  math(EXPR shifted "${frame} % 2")
  set(image "frame.pgm")
  if(frame GREATER_EQUAL 25 AND shifted)
    set(image "shifted.pgm")
  endif()
  list(APPEND camera_times "${seconds}.${tenths}00000001")
  string(APPEND camera_index "${image},${time_ns}\n")
endforeach()
file(WRITE "${raw_dir}/aligned/image_timestamps.txt" "${camera_index}")
set(imu "time_ns,gyro_x_rad_s,gyro_y_rad_s,gyro_z_rad_s,acc_x_m_s2,acc_y_m_s2,acc_z_m_s2\n")
foreach(sample RANGE 0 394)
  math(EXPR time_ns "1793850303980000000 + ${sample} * 10000000")
  set(gyro_z 0)
  if(sample GREATER_EQUAL 250)
    set(gyro_z 0.02)
  endif()
  string(APPEND imu "${time_ns},0,0,${gyro_z},0,0,9.81\n")
endforeach()
file(WRITE "${raw_dir}/aligned/imu.csv" "${imu}")

execute_process(
  COMMAND "${STANDALONE}" --in-raw "${raw_dir}" --config "${test_root}/motion.yaml" --cameras "${test_root}/calib.yaml"
  WORKING_DIRECTORY "${test_root}"
  TIMEOUT 30
  RESULT_VARIABLE status OUTPUT_VARIABLE output ERROR_VARIABLE error)
file(GLOB outputs "${test_root}/output/recording.v1_*/*")
if(NOT status STREQUAL "0" OR NOT outputs MATCHES "^[^;]+/openvins_recording\\.v1_motion_trajectory\\.txt$")
  message(FATAL_ERROR "Expected one trajectory in the default result directory (${status}): ${outputs}\n${output}\n${error}")
endif()
if(NOT output MATCHES "PERFORMANCE processed_frames=40 total_seconds=([0-9]+)\\.[0-9]+ ")
  message(FATAL_ERROR "Expected performance data for the full 40-frame fixture")
endif()
math(EXPR benchmark_seconds "2 * ${CMAKE_MATCH_1} + 3")
math(EXPR benchmark_timeout "${benchmark_seconds} + 30")
file(STRINGS "${outputs}" rows)
if(NOT rows)
  message(FATAL_ERROR "The trajectory contains no poses")
endif()
set(previous_frame -1)
foreach(row IN LISTS rows)
  string(REPLACE " " ";" fields "${row}")
  list(LENGTH fields field_count)
  list(GET fields 0 timestamp)
  list(FIND camera_times "${timestamp}" frame)
  if(NOT field_count EQUAL 8 OR NOT frame GREATER previous_frame)
    message(FATAL_ERROR "Expected an ordered TUM pose at an original camera timestamp: ${row}")
  endif()
  set(previous_frame ${frame})
endforeach()

# Repeat the same image on disk so playback outlasts the deadline without a large memory cache.
foreach(frame RANGE 40 10039)
  math(EXPR camera_ns "1793850304000000001 + ${frame} * 100000000")
  math(EXPR imu_ns "${camera_ns} + 20000000")
  string(APPEND camera_index "frame.pgm,${camera_ns}\n")
  string(APPEND imu "${imu_ns},0,0,0,0,0,9.81\n")
endforeach()
file(WRITE "${raw_dir}/aligned/image_timestamps.txt" "${camera_index}")
file(WRITE "${raw_dir}/aligned/imu.csv" "${imu}")

set(benchmark_out "${test_root}/benchmark")
execute_process(
  COMMAND "${STANDALONE}" --in-raw "${raw_dir}" --config "${test_root}/motion.yaml"
          --cache false --benchmark-seconds "${benchmark_seconds}" --outdir "${benchmark_out}"
  WORKING_DIRECTORY "${test_root}"
  TIMEOUT "${benchmark_timeout}"
  RESULT_VARIABLE status OUTPUT_VARIABLE output ERROR_VARIABLE error)
if(NOT status STREQUAL "0" OR NOT output MATCHES "PERFORMANCE processed_frames=([0-9]+) ")
  message(FATAL_ERROR "Expected a performance summary after the deadline (${status}): ${output}\n${error}")
endif()
if(CMAKE_MATCH_1 LESS 40 OR CMAKE_MATCH_1 GREATER_EQUAL 10040)
  message(FATAL_ERROR "Expected the deadline to stop after processing a prefix of the frames: ${CMAKE_MATCH_1}")
endif()
if(NOT output MATCHES "SUMMARY source_messages=([0-9]+) imu=([0-9]+) images=([0-9]+) ")
  message(FATAL_ERROR "Expected message counts from the benchmark")
endif()
math(EXPR delivered "${CMAKE_MATCH_2} + ${CMAKE_MATCH_3}")
if(NOT CMAKE_MATCH_1 EQUAL delivered)
  message(FATAL_ERROR "Expected ${delivered} received messages, got ${CMAKE_MATCH_1}")
endif()

set(benchmark_trajectory "${benchmark_out}/openvins_recording.v1_motion_trajectory.txt")
file(STRINGS "${benchmark_trajectory}" benchmark_rows)
list(LENGTH rows pose_count)
list(SUBLIST benchmark_rows 0 ${pose_count} benchmark_prefix)
if(NOT benchmark_prefix STREQUAL rows)
  message(FATAL_ERROR "Expected the cutoff trajectory to contain the original poses")
endif()

# No texture means the estimator cannot initialize before the deadline.
foreach(image IN ITEMS frame.pgm shifted.pgm)
  file(WRITE "${raw_dir}/images/${image}" "P2\n320 120\n255\n${pixels}\n")
endforeach()
execute_process(
  COMMAND "${STANDALONE}" --in-raw "${raw_dir}" --config "${test_root}/motion.yaml"
          --cache false --benchmark-seconds 1 --outdir "${benchmark_out}"
  WORKING_DIRECTORY "${test_root}"
  TIMEOUT 30
  RESULT_VARIABLE status OUTPUT_VARIABLE output ERROR_VARIABLE error)
if(NOT status STREQUAL "0" OR NOT output MATCHES " pose_updates=0 " OR NOT output MATCHES "PERFORMANCE processed_frames=[0-9]+ ")
  message(FATAL_ERROR "Expected a performance summary when the deadline came before initialization (${status}): ${output}\n${error}")
endif()
file(STRINGS "${benchmark_trajectory}" previous_rows)
file(GLOB outputs "${benchmark_out}/*")
if(NOT previous_rows STREQUAL benchmark_rows OR NOT outputs STREQUAL benchmark_trajectory)
  message(FATAL_ERROR "A benchmark without poses should preserve the previous trajectory")
endif()

file(REMOVE_RECURSE "${test_root}")
