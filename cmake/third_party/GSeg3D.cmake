# Keep the pinned upstream checkout untouched. Initialize its cell state in a
# generated header: sparse cells have no estimated normal, and the virtual
# seed must have a defined centroid before neighbor/floating-cell checks.
find_package(nanoflann REQUIRED)
set(gseg_root "${CMAKE_CURRENT_SOURCE_DIR}/third_party/ground_segmentation/include")
if(NOT EXISTS "${gseg_root}/ground_detection.hpp")
  message(FATAL_ERROR "Missing GSeg3D submodule. Run: git submodule update --init --recursive")
endif()
set(gseg_generated "${CMAKE_CURRENT_BINARY_DIR}/gseg3d_adapter")
lidar_apply_vendor_patch("${gseg_root}" "${gseg_generated}"
  "${CMAKE_CURRENT_LIST_DIR}/patches/gseg3d-cell-init.patch"
  ground_detection_types.hpp ground_detection.hpp)
add_library(lidar_viewer_gseg3d INTERFACE)
target_include_directories(lidar_viewer_gseg3d INTERFACE "${gseg_generated}" "${gseg_root}" ${PCL_INCLUDE_DIRS})
target_link_libraries(lidar_viewer_gseg3d INTERFACE ${PCL_LIBRARIES} nanoflann::nanoflann)
