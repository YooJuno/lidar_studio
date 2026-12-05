# Upstream estimator and its build-only offline compatibility patch.
include(FetchContent)
find_package(yaml-cpp CONFIG QUIET)
if(TARGET yaml-cpp AND NOT TARGET yaml-cpp::yaml-cpp)
  add_library(yaml-cpp::yaml-cpp ALIAS yaml-cpp)
endif()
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

include("${CMAKE_CURRENT_LIST_DIR}/ApplyVendorPatch.cmake")
set(elevator_upstream "${elevator_lio_SOURCE_DIR}")
set(elevator_overlay "${CMAKE_CURRENT_BINARY_DIR}/elevator_lio_overlay")
lidar_apply_vendor_patch("${elevator_upstream}" "${elevator_overlay}"
  "${CMAKE_CURRENT_LIST_DIR}/patches/elevator-lio-offline.patch"
  include/estimator/IMUProcess.h include/support/YamlReader.cpp
  src/estimator/ESEKF.cpp src/estimator/IMUProcess.cpp src/node/map.cpp)
