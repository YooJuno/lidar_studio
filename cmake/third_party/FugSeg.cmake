# Original FugSeg core, pinned in the submodule. ROS/dataset/Boost I/O is not
# needed. Inject a small sensor configuration API into a generated header;
# the upstream segmentation source itself remains unchanged.
set(fugseg_root "${CMAKE_CURRENT_SOURCE_DIR}/third_party/fugseg/src/fugseg")
if(NOT EXISTS "${fugseg_root}/include/fugseg/fugseg.h")
  message(FATAL_ERROR "Missing FugSeg submodule. Run: git submodule update --init --recursive")
endif()
set(fugseg_generated "${CMAKE_CURRENT_BINARY_DIR}/fugseg_adapter")
lidar_apply_vendor_patch("${fugseg_root}/include" "${fugseg_generated}"
  "${CMAKE_CURRENT_LIST_DIR}/patches/fugseg-sensor-config.patch" fugseg/fugseg.h)
add_library(lidar_viewer_fugseg STATIC "${fugseg_root}/src/fugseg.cpp" "${fugseg_root}/src/cloud.cpp")
target_include_directories(lidar_viewer_fugseg SYSTEM PUBLIC
  "${fugseg_generated}" "${fugseg_root}/include")
target_link_libraries(lidar_viewer_fugseg PUBLIC Eigen3::Eigen)
