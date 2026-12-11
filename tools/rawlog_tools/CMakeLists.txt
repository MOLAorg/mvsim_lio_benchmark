cmake_minimum_required(VERSION 3.16)
project(rawlog_tools CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(mrpt_maps REQUIRED)
find_package(mrpt_obs REQUIRED)

add_executable(compare-rawlogs compare_rawlogs.cpp)
target_link_libraries(compare-rawlogs mrpt::mrpt_maps mrpt::mrpt_obs)

add_executable(set-imu-pose set_imu_pose.cpp)
target_link_libraries(set-imu-pose mrpt::mrpt_maps mrpt::mrpt_obs)

add_executable(rawlog-to-text rawlog_to_text.cpp)
target_link_libraries(rawlog-to-text mrpt::mrpt_maps mrpt::mrpt_obs)

add_executable(rawlog-to-euroc rawlog_to_euroc.cpp)
target_link_libraries(rawlog-to-euroc mrpt::mrpt_maps mrpt::mrpt_obs)

add_executable(replace-streams replace_streams.cpp)
target_link_libraries(replace-streams mrpt::mrpt_maps mrpt::mrpt_obs)

add_executable(splice-streams splice_streams.cpp)
target_link_libraries(splice-streams mrpt::mrpt_maps mrpt::mrpt_obs)

add_executable(drop-streams drop_streams.cpp)
target_link_libraries(drop-streams mrpt::mrpt_maps mrpt::mrpt_obs)

add_executable(rawlog-summary rawlog_summary.cpp)
target_link_libraries(rawlog-summary mrpt::mrpt_maps mrpt::mrpt_obs)
