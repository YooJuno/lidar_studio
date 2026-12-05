# Compile the pinned feature extractor and registration core.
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
  include("${CMAKE_CURRENT_LIST_DIR}/ApplyVendorPatch.cmake")
  set(loam_overlay "${CMAKE_CURRENT_BINARY_DIR}/loam_overlay")
  lidar_apply_vendor_patch("${loam_source}" "${loam_overlay}"
    "${CMAKE_CURRENT_LIST_DIR}/patches/loam-build-and-quaternion.patch"
    src/geometry.cpp include/loam/registration-inl.h)
  add_library(lidar_studio_loam_core STATIC
    "${loam_source}/src/features.cpp" "${loam_overlay}/src/geometry.cpp"
    "${loam_source}/src/kdtree.cpp" "${loam_source}/src/registration.cpp")
  target_include_directories(lidar_studio_loam_core SYSTEM PUBLIC
    "${loam_overlay}/include" "${loam_source}/include")
  target_link_libraries(lidar_studio_loam_core PUBLIC Eigen3::Eigen Ceres::ceres nanoflann::nanoflann)
  configure_file("${studio_loam_SOURCE_DIR}/LICENSE" "${CMAKE_CURRENT_BINARY_DIR}/licenses/LOAM-MIT.txt" COPYONLY)
endif()
