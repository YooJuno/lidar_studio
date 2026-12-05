cmake_minimum_required(VERSION 3.22...3.31)
project(lidar_studio_rko_lio LANGUAGES CXX)

include(FetchContent)
find_package(Eigen3 REQUIRED CONFIG)
find_package(TBB REQUIRED CONFIG)
find_package(spdlog 1.12 QUIET CONFIG)
if(NOT TARGET spdlog::spdlog)
  set(SPDLOG_INSTALL OFF)
  FetchContent_Declare(spdlog
    URL https://codeload.github.com/gabime/spdlog/tar.gz/refs/tags/v1.17.0
    URL_HASH SHA256=d8862955c6d74e5846b3f580b1605d2428b11d97a410d86e2fb13e857cd3a744)
  FetchContent_MakeAvailable(spdlog)
endif()
if(NOT TARGET Sophus::Sophus)
  FetchContent_Declare(Sophus
    URL https://codeload.github.com/strasdat/Sophus/tar.gz/refs/tags/1.24.6
    URL_HASH SHA256=3f3098bdac2c74d42a921dbfb0e5e4b23601739e35a1c1236c2807c399da960c
    SOURCE_SUBDIR lidar-studio-unused)
  FetchContent_MakeAvailable(Sophus)
  add_library(lidar_studio_sophus INTERFACE)
  add_library(Sophus::Sophus ALIAS lidar_studio_sophus)
  target_include_directories(lidar_studio_sophus SYSTEM INTERFACE "${sophus_SOURCE_DIR}")
  target_compile_definitions(lidar_studio_sophus INTERFACE SOPHUS_USE_BASIC_LOGGING)
  target_link_libraries(lidar_studio_sophus INTERFACE Eigen3::Eigen)
endif()
find_package(tsl-robin-map QUIET CONFIG)
if(NOT TARGET tsl::robin_map)
  set(TSL_ROBIN_MAP_INSTALL OFF)
  FetchContent_Declare(tsl-robin-map
    URL https://codeload.github.com/Tessil/robin-map/tar.gz/refs/tags/v1.4.1
    URL_HASH SHA256=0e3f53a377fdcdc5f9fed7a4c0d4f99e82bbb64175233bd13427fef9a771f4a1)
  FetchContent_MakeAvailable(tsl-robin-map)
endif()

set(RKO_LIO_SCALAR double)
FetchContent_Declare(rko_lio
  URL https://codeload.github.com/PRBonn/rko_lio/tar.gz/500d61627a72e6a40fd18574a6d45fe836afc623
  URL_HASH SHA256=58cd97dd22fbe4c8a4bba2d5e5a7067711e1840b2e1768829eb06303a2c1baf2
  SOURCE_SUBDIR lidar-studio-unused)
FetchContent_MakeAvailable(rko_lio)
include("${rko_lio_SOURCE_DIR}/cmake/compat_target_sources.cmake")
add_subdirectory("${rko_lio_SOURCE_DIR}/rko_lio/core" rko-core)

FetchContent_Declare(kiss_icp
  URL https://codeload.github.com/PRBonn/kiss-icp/tar.gz/1ffa7d7512f10bfc8b1185095011fa31184019e3
  URL_HASH SHA256=24148cc4370a8dfe378da8a3875fcd6d291005910dd7b3f364d7a79059559582
  SOURCE_SUBDIR lidar-studio-unused)
FetchContent_MakeAvailable(kiss_icp)
set(kiss_source "${kiss_icp_SOURCE_DIR}/cpp/kiss_icp")
add_library(lidar_studio_kiss_core STATIC
  "${kiss_source}/core/Registration.cpp" "${kiss_source}/core/VoxelHashMap.cpp"
  "${kiss_source}/core/VoxelUtils.cpp" "${kiss_source}/core/Preprocessing.cpp"
  "${kiss_source}/core/Threshold.cpp" "${kiss_source}/pipeline/KissICP.cpp")
target_compile_features(lidar_studio_kiss_core PUBLIC cxx_std_17)
target_compile_definitions(lidar_studio_kiss_core PRIVATE $<$<CXX_COMPILER_ID:MSVC>:_USE_MATH_DEFINES>)
target_include_directories(lidar_studio_kiss_core SYSTEM PUBLIC "${kiss_icp_SOURCE_DIR}/cpp")
target_link_libraries(lidar_studio_kiss_core PUBLIC Eigen3::Eigen tsl::robin_map TBB::tbb Sophus::Sophus)

add_executable(lidar_studio_rko_lio main.cpp)
target_link_libraries(lidar_studio_rko_lio PRIVATE rko_lio::core)
if(MINGW)
  target_link_options(lidar_studio_rko_lio PRIVATE -municode)
endif()
configure_file("${rko_lio_SOURCE_DIR}/LICENSE" "${CMAKE_CURRENT_BINARY_DIR}/licenses/RKO-LIO-MIT.txt" COPYONLY)
configure_file("${kiss_icp_SOURCE_DIR}/LICENSE" "${CMAKE_CURRENT_BINARY_DIR}/licenses/KISS-ICP-MIT.txt" COPYONLY)
if(sophus_SOURCE_DIR)
  configure_file("${sophus_SOURCE_DIR}/LICENSE.txt" "${CMAKE_CURRENT_BINARY_DIR}/licenses/Sophus-MIT.txt" COPYONLY)
endif()
if(tsl-robin-map_SOURCE_DIR)
  configure_file("${tsl-robin-map_SOURCE_DIR}/LICENSE" "${CMAKE_CURRENT_BINARY_DIR}/licenses/RobinMap-MIT.txt" COPYONLY)
endif()
if(spdlog_SOURCE_DIR)
  configure_file("${spdlog_SOURCE_DIR}/LICENSE" "${CMAKE_CURRENT_BINARY_DIR}/licenses/Spdlog-MIT.txt" COPYONLY)
endif()
if(APPLE)
  # BundleUtilities copies the Homebrew libraries into the app.
  foreach(dependency TBB spdlog fmt)
    if(DEFINED ${dependency}_DIR AND IS_DIRECTORY "${${dependency}_DIR}")
      file(REAL_PATH "${${dependency}_DIR}" dependency_dir)
      foreach(notice LICENSE LICENSE.txt NOTICE)
        set(source "${dependency_dir}/../../../${notice}")
        if(EXISTS "${source}")
          configure_file("${source}" "${CMAKE_CURRENT_BINARY_DIR}/licenses/${dependency}-${notice}" COPYONLY)
        endif()
      endforeach()
    endif()
  endforeach()
endif()

if(TARGET lidar_viewer_mapping)
  FetchContent_Declare(kinematic_icp
    URL https://codeload.github.com/PRBonn/kinematic-icp/tar.gz/d5b513e7a4822362e8307fbed5ff52f0b502a9eb
    URL_HASH SHA256=c4d292d7ffa1b5b5fe01346d59d65661b7a378a27cbedc8da458d59610248258
    SOURCE_SUBDIR lidar-studio-unused)
  FetchContent_MakeAvailable(kinematic_icp)
  set(kinematic_source "${kinematic_icp_SOURCE_DIR}/cpp/kinematic_icp")
  add_library(lidar_studio_kinematic_core STATIC
    "${kinematic_source}/pipeline/KinematicICP.cpp"
    "${kinematic_source}/registration/Registration.cpp"
    "${kinematic_source}/correspondence_threshold/CorrespondenceThreshold.cpp")
  target_include_directories(lidar_studio_kinematic_core SYSTEM PUBLIC "${kinematic_icp_SOURCE_DIR}/cpp")
  target_link_libraries(lidar_studio_kinematic_core PUBLIC lidar_studio_kiss_core)
  configure_file("${kinematic_icp_SOURCE_DIR}/LICENSE" "${CMAKE_CURRENT_BINARY_DIR}/licenses/Kinematic-ICP-MIT.txt" COPYONLY)

  find_package(Ceres 2.0 QUIET CONFIG)
  if(TARGET Ceres::ceres)
    find_package(nanoflann 1.5.5 QUIET CONFIG)
    if(NOT TARGET nanoflann::nanoflann)
      FetchContent_Declare(nanoflann
        URL https://codeload.github.com/jlblancoc/nanoflann/tar.gz/refs/tags/v1.5.5
        URL_HASH SHA256=fd28045eabaf0e7f12236092f80905a1750e0e6b580bb40eadd64dc4f75d641d
        SOURCE_SUBDIR lidar-studio-unused)
      FetchContent_MakeAvailable(nanoflann)
      add_library(lidar_studio_nanoflann INTERFACE)
      add_library(nanoflann::nanoflann ALIAS lidar_studio_nanoflann)
      target_include_directories(lidar_studio_nanoflann SYSTEM INTERFACE "${nanoflann_SOURCE_DIR}/include")
      configure_file("${nanoflann_SOURCE_DIR}/COPYING" "${CMAKE_CURRENT_BINARY_DIR}/licenses/Nanoflann-BSD.txt" COPYONLY)
    endif()
    if(APPLE AND IS_DIRECTORY "${Ceres_DIR}")
      file(REAL_PATH "${Ceres_DIR}" ceres_dir)
      foreach(notice LICENSE LICENSE.txt COPYING)
        if(EXISTS "${ceres_dir}/../../../${notice}")
          configure_file("${ceres_dir}/../../../${notice}"
            "${CMAKE_CURRENT_BINARY_DIR}/licenses/Ceres-${notice}" COPYONLY)
        endif()
      endforeach()
    endif()
    FetchContent_Declare(studio_loam
      URL https://codeload.github.com/DanMcGann/loam/tar.gz/48fc3a8c05ec3ea19c57f9565f453292c36b9bdf
      URL_HASH SHA256=0c3dbdd45ffbc1cff4306cefd5d43520c8a96b2e35e8bceb077e762099e5587e
      SOURCE_SUBDIR lidar-studio-unused)
    FetchContent_MakeAvailable(studio_loam)
    set(loam_source "${studio_loam_SOURCE_DIR}/loam")
    file(READ "${loam_source}/src/geometry.cpp" studio_loam_geometry)
    string(REPLACE "points.rows >= 2 && points.cols == 3" "points.rows() >= 2 && points.cols() == 3"
      studio_loam_geometry "${studio_loam_geometry}")
    string(REPLACE "if (pca.eigenvalues()(2) > 1e-12) pca.eigenvalues()(2) / pca.eigenvalues()(0);"
      "if (pca.eigenvalues()(1) > 1e-12) condition_number = pca.eigenvalues()(2) / pca.eigenvalues()(1);"
      studio_loam_geometry "${studio_loam_geometry}")
    file(CONFIGURE OUTPUT "${CMAKE_CURRENT_BINARY_DIR}/loam_geometry.cpp"
      CONTENT "#include <cassert>
${studio_loam_geometry}" @ONLY)
    # LOAM stores quaternions in Eigen's XYZW order. Ceres 2.0 (Ubuntu 22.04)
    # provides the matching local parameterization under the older API.
    if(Ceres_VERSION VERSION_LESS 2.1)
      set(loam_quaternion_constraint EigenQuaternionParameterization)
    else()
      set(loam_quaternion_constraint EigenQuaternionManifold)
    endif()
    file(READ "${loam_source}/include/loam/registration-inl.h" studio_loam_registration)
    string(REPLACE "ceres::QuaternionManifold()" "ceres::${loam_quaternion_constraint}()"
      studio_loam_registration "${studio_loam_registration}")
    string(REPLACE ", new ceres::EuclideanManifold<3>()" "" studio_loam_registration "${studio_loam_registration}")
    file(CONFIGURE OUTPUT "${CMAKE_CURRENT_BINARY_DIR}/loam_include/loam/registration-inl.h"
      CONTENT "${studio_loam_registration}" @ONLY)
    add_library(lidar_studio_loam_core STATIC
      "${loam_source}/src/features.cpp" "${CMAKE_CURRENT_BINARY_DIR}/loam_geometry.cpp"
      "${loam_source}/src/kdtree.cpp" "${loam_source}/src/registration.cpp")
    target_include_directories(lidar_studio_loam_core SYSTEM PUBLIC
      "${CMAKE_CURRENT_BINARY_DIR}/loam_include" "${loam_source}/include")
    target_link_libraries(lidar_studio_loam_core PUBLIC Eigen3::Eigen Ceres::ceres nanoflann::nanoflann)
    configure_file("${studio_loam_SOURCE_DIR}/LICENSE" "${CMAKE_CURRENT_BINARY_DIR}/licenses/LOAM-MIT.txt" COPYONLY)
  endif()
endif()
