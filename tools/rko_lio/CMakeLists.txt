cmake_minimum_required(VERSION 3.22...3.31)
project(lidar_studio_rko_lio LANGUAGES CXX)

include("${CMAKE_CURRENT_LIST_DIR}/../../cmake/third_party/Odometry.cmake")

add_executable(lidar_studio_rko_lio main.cpp)
target_link_libraries(lidar_studio_rko_lio PRIVATE rko_lio::core)
if(MINGW)
  target_link_options(lidar_studio_rko_lio PRIVATE -municode)
endif()
