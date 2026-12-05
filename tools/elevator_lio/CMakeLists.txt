# Separate GPL process. Never link this target into LiDAR Studio.
cmake_minimum_required(VERSION 3.20...3.31)
project(lidar_studio_elevator_lio LANGUAGES CXX)

find_package(PCL 1.12 REQUIRED COMPONENTS common filters)
find_package(Threads REQUIRED)
find_package(OpenMP QUIET COMPONENTS CXX)
include("${CMAKE_CURRENT_LIST_DIR}/../../cmake/third_party/ElevatorLio.cmake")

add_executable(lidar_studio_lio main.cpp
  "${elevator_overlay}/src/estimator/ESEKF.cpp"
  "${elevator_overlay}/src/estimator/IMUProcess.cpp"
  "${elevator_upstream}/src/elevator/ElevatorProcess.cpp"
  "${elevator_upstream}/src/elevator/ElevatorSelfExit.cpp"
  "${elevator_upstream}/src/node/LidarPipeline.cpp"
  "${elevator_overlay}/src/node/map.cpp"
  "${elevator_upstream}/src/support/common_lib.cpp"
  "${elevator_upstream}/include/ikd_tree/ikd_Tree.cpp"
  "${elevator_overlay}/include/support/YamlReader.cpp")
target_compile_features(lidar_studio_lio PRIVATE cxx_std_17)
target_include_directories(lidar_studio_lio PRIVATE compat "${elevator_overlay}/include" "${elevator_upstream}/include")
target_include_directories(lidar_studio_lio SYSTEM PRIVATE ${PCL_INCLUDE_DIRS})
target_compile_definitions(lidar_studio_lio PRIVATE PACKAGE_ROOT_DIR="." $<$<CXX_COMPILER_ID:MSVC>:_USE_MATH_DEFINES>)
if(MSVC)
  target_include_directories(lidar_studio_lio PRIVATE compat/windows)
elseif(MINGW)
  target_link_options(lidar_studio_lio PRIVATE -municode)
endif()
target_link_libraries(lidar_studio_lio PRIVATE ${PCL_LIBRARIES} yaml-cpp::yaml-cpp Threads::Threads)
if(OpenMP_CXX_FOUND)
  target_link_libraries(lidar_studio_lio PRIVATE OpenMP::OpenMP_CXX)
else()
  target_include_directories(lidar_studio_lio PRIVATE compat/serial)
endif()
add_custom_command(TARGET lidar_studio_lio POST_BUILD
  COMMAND ${CMAKE_COMMAND} -E copy_directory "${elevator_upstream}/yaml" "$<TARGET_FILE_DIR:lidar_studio_lio>/lio-config/yaml"
  COMMAND ${CMAKE_COMMAND} -E copy "${elevator_upstream}/LICENSE" "$<TARGET_FILE_DIR:lidar_studio_lio>/lio-config/LICENSE"
  COMMAND ${CMAKE_COMMAND} -E copy "${CMAKE_CURRENT_SOURCE_DIR}/README.md" "$<TARGET_FILE_DIR:lidar_studio_lio>/lio-config/README.md"
  VERBATIM)
