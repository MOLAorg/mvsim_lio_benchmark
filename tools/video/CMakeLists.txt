cmake_minimum_required(VERSION 3.16)
project(bench_video CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(mrpt_maps REQUIRED)
find_package(mrpt_obs REQUIRED)
find_package(mrpt_opengl REQUIRED)
find_package(mrpt_viz REQUIRED)
find_package(mvsim-simulator REQUIRED)

add_executable(bench-video-panels bench_video_panels.cpp)
target_link_libraries(
  bench-video-panels mrpt::mrpt_maps mrpt::mrpt_obs mrpt::mrpt_opengl mrpt::mrpt_viz
  mvsim::mvsim-simulator)
