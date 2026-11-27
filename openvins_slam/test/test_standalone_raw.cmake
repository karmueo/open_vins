cmake_minimum_required(VERSION 3.16)

execute_process(COMMAND "${STANDALONE}" --help RESULT_VARIABLE status OUTPUT_VARIABLE help)
if(NOT status STREQUAL "0" OR NOT help MATCHES "--in-raw.*--config")
  message(FATAL_ERROR "Standalone help failed (${status}): ${help}")
endif()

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
file(REMOVE_RECURSE "${test_root}")
