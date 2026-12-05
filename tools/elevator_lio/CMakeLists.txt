# Separate GPL process. Never link this target into LiDAR Studio.
cmake_minimum_required(VERSION 3.20...3.31)
project(lidar_studio_elevator_lio LANGUAGES CXX)

include(FetchContent)
find_package(PCL 1.12 REQUIRED COMPONENTS common filters)
find_package(Threads REQUIRED)
find_package(OpenMP QUIET COMPONENTS CXX)
find_package(yaml-cpp CONFIG QUIET)
if(NOT TARGET yaml-cpp::yaml-cpp)
  set(YAML_CPP_BUILD_TESTS OFF CACHE BOOL "" FORCE)
  set(YAML_CPP_BUILD_TOOLS OFF CACHE BOOL "" FORCE)
  set(YAML_CPP_INSTALL OFF CACHE BOOL "" FORCE)
  # yaml-cpp 0.8 has a legacy policy floor that CMake 4 no longer accepts.
  set(CMAKE_POLICY_VERSION_MINIMUM 3.5)
  FetchContent_Declare(yaml_cpp
    URL https://codeload.github.com/jbeder/yaml-cpp/tar.gz/refs/tags/0.8.0
    URL_HASH SHA256=fbe74bbdcee21d656715688706da3c8becfd946d92cd44705cc6098bb23b3a16)
  FetchContent_MakeAvailable(yaml_cpp)
endif()
FetchContent_Declare(elevator_lio
  URL https://codeload.github.com/xiaofan4122/Elevator-LIO/tar.gz/48687967aaf20d5fa5f66195dd4e4e9b85849bc1
  URL_HASH SHA256=de57e2dafae070c3ecb1eb9d08b41d1921d095917e10c647ae0026f34125ccbe
  SOURCE_SUBDIR offline-unused)
FetchContent_MakeAvailable(elevator_lio)
set(upstream "${elevator_lio_SOURCE_DIR}")
# Eigen 5 exports Eigen::array. Qualify the three standard arrays in the pinned header.
file(READ "${upstream}/include/estimator/IMUProcess.h" imu_header)
string(REGEX REPLACE "([ ]+)array<" "\\1std::array<" imu_header "${imu_header}")
file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/compat/estimator/IMUProcess.h" "${imu_header}")
# Compile the pinned estimator without its standalone OpenCV debugging windows.
function(omit_block source first last)
  string(FIND "${source}" "${first}" start)
  string(FIND "${source}" "${last}" finish)
  if(start LESS 0 OR finish LESS start)
    message(FATAL_ERROR "The pinned Elevator-LIO source markers changed")
  endif()
  string(SUBSTRING "${source}" 0 ${start} before)
  string(SUBSTRING "${source}" ${finish} -1 after)
  set(offline "${before}${after}" PARENT_SCOPE)
endfunction()
file(READ "${upstream}/src/estimator/ESEKF.cpp" eskf)
omit_block("${eskf}" "#include <opencv2/opencv.hpp>" "void EskfEstimator::UpdateByLidarIESKF")
string(REPLACE "    if (CovMatrix_vis) visualizeCovarianceMatrix(state_.P, createStateLabels());" "" offline "${offline}")
# Upstream diagnostic branches can dump PCD files. This worker only emits poses.
string(REPLACE "pcl::io::savePCDFileBinary(pcd_filename, *cloud_ikdtree) == 0" "false" offline "${offline}")
file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/ESEKF.cpp" "${offline}")
file(READ "${upstream}/src/estimator/IMUProcess.cpp" imu)
omit_block("${imu}" "class StatePlotter" "void IMUProcess::integration")
omit_block("${offline}" "        if (EleState_vis)" "        if (!elevator_enable)")
string(REPLACE "#include <opencv2/opencv.hpp>" "" offline "${offline}")
file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/IMUProcess.cpp" "${offline}")
file(READ "${upstream}/src/node/map.cpp" map)
string(FIND "${map}" "void LIONode::lasermap_fov_segment()" map_begin)
string(FIND "${map}" "void build_kdtree_from_file()" map_end)
math(EXPR map_length "${map_end} - ${map_begin}")
string(SUBSTRING "${map}" ${map_begin} ${map_length} map_body)
file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/map.cpp"
  "// Copyright (c) 2026 xiaofan\n// SPDX-License-Identifier: GPL-2.0-or-later\n#include \"support/LIONode.h\"\nextern std::shared_ptr<EskfEstimator> p_eskf_estimator;\n${map_body}")
file(READ "${upstream}/include/support/YamlReader.cpp" yaml_reader)
string(REPLACE "const YAML::Node file_node = YAML::LoadFile(file_path);"
  "std::ifstream input(std::filesystem::u8path(file_path));
            if (!input) throw YAML::BadFile(file_path);
            const YAML::Node file_node = YAML::Load(input);"
  yaml_reader "${yaml_reader}")
file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/YamlReader.cpp" "#include <filesystem>
#include <fstream>
${yaml_reader}")
add_executable(lidar_studio_lio main.cpp
  "${CMAKE_CURRENT_BINARY_DIR}/ESEKF.cpp"
  "${CMAKE_CURRENT_BINARY_DIR}/IMUProcess.cpp"
  "${upstream}/src/elevator/ElevatorProcess.cpp"
  "${upstream}/src/elevator/ElevatorSelfExit.cpp"
  "${upstream}/src/node/LidarPipeline.cpp"
  "${CMAKE_CURRENT_BINARY_DIR}/map.cpp"
  "${upstream}/src/support/common_lib.cpp"
  "${upstream}/include/ikd_tree/ikd_Tree.cpp"
  "${CMAKE_CURRENT_BINARY_DIR}/YamlReader.cpp")
target_compile_features(lidar_studio_lio PRIVATE cxx_std_17)
target_include_directories(lidar_studio_lio PRIVATE compat "${CMAKE_CURRENT_BINARY_DIR}/compat" "${upstream}/include")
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
  COMMAND ${CMAKE_COMMAND} -E copy_directory "${upstream}/yaml" "$<TARGET_FILE_DIR:lidar_studio_lio>/lio-config/yaml"
  COMMAND ${CMAKE_COMMAND} -E copy "${upstream}/LICENSE" "$<TARGET_FILE_DIR:lidar_studio_lio>/lio-config/LICENSE"
  COMMAND ${CMAKE_COMMAND} -E copy "${CMAKE_CURRENT_SOURCE_DIR}/README.md" "$<TARGET_FILE_DIR:lidar_studio_lio>/lio-config/README.md"
  VERBATIM)
