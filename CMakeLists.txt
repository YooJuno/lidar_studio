cmake_minimum_required(VERSION 3.16)
# PCL's VTK package exposes an MPI C target, so enable C as well as C++.
project(lidar_studio VERSION 0.2.0 LANGUAGES C CXX)

include(CheckLanguage)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(MSVC)
  add_compile_options($<$<COMPILE_LANGUAGE:CXX>:/utf-8>)
  add_compile_definitions(NOMINMAX _USE_MATH_DEFINES)
endif()
function(lidar_warnings target)
  if(MSVC)
    target_compile_options(${target} PRIVATE $<$<COMPILE_LANGUAGE:CXX>:/W3>)
  else()
    target_compile_options(${target} PRIVATE $<$<COMPILE_LANGUAGE:CXX>:-Wall -Wextra -Wpedantic>)
  endif()
endfunction()
option(LIDAR_VIEWER_USER_SETTINGS "Save profiles in the user's settings directory (packaged builds)" OFF)

option(LIDAR_VIEWER_ENABLE_CUDA "Build optional CUDA acceleration backend" ON)
set(LIDAR_VIEWER_CUDA_ARCHITECTURES "89" CACHE STRING
  "Semicolon-separated CUDA architectures (89 is native for the RTX 4060)")

set(LIDAR_VIEWER_CUDA_SOURCES
  src/algorithms/cuda/clustering_cuda_stub.cpp
  src/algorithms/cuda/ground_removal_cuda_stub.cpp
)
if(LIDAR_VIEWER_ENABLE_CUDA)
  check_language(CUDA)
  if(CMAKE_CUDA_COMPILER)
    enable_language(CUDA)
    set(CMAKE_CUDA_STANDARD 17)
    set(CMAKE_CUDA_STANDARD_REQUIRED ON)
    set(CMAKE_CUDA_ARCHITECTURES ${LIDAR_VIEWER_CUDA_ARCHITECTURES})
    set(LIDAR_VIEWER_CUDA_SOURCES
      src/algorithms/cuda/clustering_cuda.cu
      src/algorithms/cuda/ground_removal_cuda.cu
    )
    add_compile_definitions(LIDAR_VIEWER_HAS_CUDA=1)
    # Older nvcc frontends cannot parse glibc's fortified level-3 builtins.
    # Keep host C++ hardening untouched; use supported level 2 for CUDA only.
    if(CMAKE_CUDA_COMPILER_VERSION VERSION_LESS 12.4)
      add_compile_options(
        $<$<COMPILE_LANGUAGE:CUDA>:-U_FORTIFY_SOURCE>
        $<$<COMPILE_LANGUAGE:CUDA>:-D_FORTIFY_SOURCE=2>)
    endif()
    message(STATUS "CUDA backend enabled: ${CMAKE_CUDA_COMPILER}")
  else()
    message(STATUS "CUDA compiler not found; using CPU fallback backend")
  endif()
endif()

find_package(glfw3 CONFIG REQUIRED)
find_package(GLEW REQUIRED)
find_package(OpenGL REQUIRED)
include(cmake/third_party/ImGui.cmake)
add_library(lidar_viewer_rendering STATIC
  src/viewer/render/gl_programs.cpp
  src/viewer/render/scene_renderer.cpp)
target_include_directories(lidar_viewer_rendering PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(lidar_viewer_rendering PRIVATE glfw GLEW::GLEW OpenGL::GL lidar_viewer_imgui)
lidar_warnings(lidar_viewer_rendering)
find_package(PCL REQUIRED COMPONENTS common filters kdtree segmentation registration)
find_package(Boost REQUIRED)

# Optional offline bag reader; no ROS node, DDS connection or sensor driver.
# Source /opt/ros/jazzy/setup.bash before configuring to enable this backend.
option(LIDAR_VIEWER_ENABLE_ROSBAG "Read ROS 2 PointCloud2 bags directly" ON)
if(LIDAR_VIEWER_ENABLE_ROSBAG)
  find_package(rosbag2_cpp QUIET)
  find_package(sensor_msgs QUIET)
  find_package(tf2_msgs QUIET)
  find_package(rclcpp QUIET)
endif()
find_package(Threads REQUIRED)
add_library(lidar_viewer_packets STATIC
  src/io/ethernet/lidar_packets.cpp
  src/io/ethernet/ouster_packets.cpp
  src/io/ethernet/pcap_io.cpp)
target_include_directories(lidar_viewer_packets PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(lidar_viewer_packets PRIVATE Boost::headers)
lidar_warnings(lidar_viewer_packets)

add_library(lidar_viewer_bag STATIC
  src/io/bag/bag_alignment.cpp
  src/io/bag/bag_io.cpp
  src/io/bag/bag_catalog.cpp
  src/alignment/imu_alignment.cpp)
target_include_directories(lidar_viewer_bag PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(lidar_viewer_bag PUBLIC lidar_viewer_packets)
lidar_warnings(lidar_viewer_bag)
if(LIDAR_VIEWER_ENABLE_ROSBAG AND rosbag2_cpp_FOUND AND sensor_msgs_FOUND)
  target_compile_definitions(lidar_viewer_bag PUBLIC LIDAR_VIEWER_HAS_ROSBAG=1)
  target_link_libraries(lidar_viewer_bag PUBLIC
    rosbag2_cpp::rosbag2_cpp sensor_msgs::sensor_msgs__rosidl_typesupport_cpp)
  if(tf2_msgs_FOUND)
    target_compile_definitions(lidar_viewer_bag PUBLIC LIDAR_VIEWER_HAS_STATIC_TF=1)
    target_link_libraries(lidar_viewer_bag PUBLIC tf2_msgs::tf2_msgs__rosidl_typesupport_cpp)
  endif()
  message(STATUS "ROS 2 bag input enabled (offline reader)")
else()
  message(STATUS "ROS 2 bag input disabled; direct Ethernet, PCAP and point cloud files remain available")
endif()

# PCL may provide Eigen 3 or Eigen 5 under the same Eigen3 package/target.
# A requested 3.x version rejects compatible Eigen 5 installations.
find_package(Eigen3 REQUIRED NO_MODULE)

add_library(lidar_viewer_roi STATIC src/roi/roi.cpp)
target_include_directories(lidar_viewer_roi PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
lidar_warnings(lidar_viewer_roi)

if(WIN32)
  add_library(lidar_viewer_file_dialog STATIC src/platform/file_dialog_win.cpp)
  target_link_libraries(lidar_viewer_file_dialog PUBLIC comdlg32 ole32 shell32)
else()
  add_library(lidar_viewer_file_dialog STATIC src/platform/file_dialog.cpp)
endif()
target_include_directories(lidar_viewer_file_dialog PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
lidar_warnings(lidar_viewer_file_dialog)

add_library(lidar_viewer_live STATIC src/io/live_io.cpp src/io/ethernet/direct_live.cpp)
target_include_directories(lidar_viewer_live PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(lidar_viewer_live PUBLIC lidar_viewer_bag Threads::Threads)
if(WIN32)
  target_link_libraries(lidar_viewer_live PRIVATE ws2_32)
endif()
lidar_warnings(lidar_viewer_live)
if(LIDAR_VIEWER_ENABLE_ROSBAG AND rosbag2_cpp_FOUND AND sensor_msgs_FOUND AND tf2_msgs_FOUND AND rclcpp_FOUND)
  target_compile_definitions(lidar_viewer_live PUBLIC LIDAR_VIEWER_HAS_LIVE_ROS=1)
  target_link_libraries(lidar_viewer_live PUBLIC rclcpp::rclcpp)
  message(STATUS "Live ROS 2 input and raw MCAP recording enabled")
endif()

add_library(lidar_viewer_native SHARED src/inference/adapters/detector_native.cpp)
lidar_warnings(lidar_viewer_native)
# Do not fuse or reassociate float32 feature operations: preserve NumPy bits.
if(MSVC)
  target_compile_options(lidar_viewer_native PRIVATE /fp:strict)
else()
  target_compile_options(lidar_viewer_native PRIVATE -ffp-contract=off)
endif()
add_library(lidar_viewer_detector STATIC
  src/inference/learned_detector.cpp
  src/inference/terraseg.cpp
  src/inference/model_process.cpp
  src/inference/detection.cpp)
target_include_directories(lidar_viewer_detector PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(lidar_viewer_detector PUBLIC Threads::Threads)
lidar_warnings(lidar_viewer_detector)

add_library(lidar_viewer_tracking STATIC src/algorithms/tracking/object_tracker.cpp)
target_include_directories(lidar_viewer_tracking PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(lidar_viewer_tracking PRIVATE Eigen3::Eigen)
lidar_warnings(lidar_viewer_tracking)

include(cmake/GroundAlgorithms.cmake)

add_library(lidar_viewer_benchmark STATIC src/benchmark/perception_benchmark.cpp)
target_compile_definitions(lidar_viewer_benchmark PRIVATE LIDAR_VIEWER_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}")
target_link_libraries(lidar_viewer_benchmark PRIVATE
  lidar_viewer_geometry lidar_viewer_detector lidar_viewer_tracking)
lidar_warnings(lidar_viewer_benchmark)

add_executable(lidar_studio_benchmark src/benchmark/perception_benchmark_main.cpp)
target_include_directories(lidar_studio_benchmark PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(lidar_studio_benchmark PRIVATE lidar_viewer_benchmark)
add_dependencies(lidar_studio_benchmark lidar_viewer_native)
lidar_warnings(lidar_studio_benchmark)

add_library(lidar_viewer_export STATIC
  src/roi/roi_export.cpp
  src/io/pointcloud/data_io.cpp
  src/datasets/dataset.cpp
  src/datasets/public_dataset.cpp
  src/datasets/dataset_curation.cpp
  src/training/training_job.cpp)
target_include_directories(lidar_viewer_export PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_include_directories(lidar_viewer_export SYSTEM PRIVATE ${PCL_INCLUDE_DIRS})
target_link_libraries(lidar_viewer_export PRIVATE Boost::headers)
target_link_libraries(lidar_viewer_export PUBLIC lidar_viewer_roi lidar_viewer_bag Threads::Threads)
lidar_warnings(lidar_viewer_export)

add_library(lidar_viewer_mapping STATIC
  src/algorithms/mapping.cpp src/algorithms/mapping_export.cpp src/algorithms/lio_mapping.cpp
  src/algorithms/mapping_preview.cpp
  src/algorithms/odometry/scan_metadata.cpp
  src/algorithms/odometry/continuous_icp.cpp
  src/algorithms/odometry/upstream/kiss_icp_adapter.cpp
  src/algorithms/odometry/upstream/kinematic_icp_adapter.cpp
  src/algorithms/odometry/upstream/loam_adapter.cpp
  src/algorithms/occupancy_grid.cpp src/algorithms/traversability.cpp
  src/algorithms/local_driving.cpp)
target_link_libraries(lidar_viewer_mapping PUBLIC lidar_viewer_export PRIVATE pcl_registration pcl_filters Eigen3::Eigen)
lidar_warnings(lidar_viewer_mapping)

add_executable(lidar_studio
  src/main.cpp
  src/viewer/viewer_app.cpp
  src/viewer/camera.cpp
  src/viewer/frame_processing.cpp
  src/viewer/panels/about_ui.cpp
  src/viewer/panels/benchmark_ui.cpp
  src/viewer/panels/local_driving_ui.cpp
  src/viewer/panels/mapping_canvas.cpp
  src/viewer/panels/mapping_ui.cpp
  src/viewer/panels/training_ui.cpp
  src/viewer/render/scene_overlays.cpp
  src/settings/config.cpp
  src/algorithms/pipeline.cpp
)

lidar_warnings(lidar_studio)
add_dependencies(lidar_studio lidar_viewer_native)
if(UNIX)
  # Compatibility for existing source-build launchers. Desktop IDs and saved
  # settings stay stable so a rename preserves pinned icons and user profiles.
  add_custom_command(TARGET lidar_studio POST_BUILD
    COMMAND "${CMAKE_COMMAND}" -E rm -f "$<TARGET_FILE_DIR:lidar_studio>/lidar_viewer"
    COMMAND "${CMAKE_COMMAND}" -E create_symlink "$<TARGET_FILE_NAME:lidar_studio>"
      "$<TARGET_FILE_DIR:lidar_studio>/lidar_viewer"
    VERBATIM)
endif()
target_compile_definitions(lidar_studio PRIVATE LIDAR_VIEWER_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}")
if(LIDAR_VIEWER_USER_SETTINGS)
  target_compile_definitions(lidar_studio PRIVATE LIDAR_VIEWER_USER_SETTINGS=1)
endif()

target_include_directories(lidar_studio PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include
)

target_link_libraries(lidar_studio PRIVATE
  Boost::headers
  glfw
  GLEW::GLEW
  OpenGL::GL
  lidar_viewer_geometry
  lidar_viewer_bag
  lidar_viewer_imgui
  lidar_viewer_rendering
  lidar_viewer_roi
  lidar_viewer_file_dialog
  lidar_viewer_live
  lidar_viewer_detector
  lidar_viewer_benchmark
  lidar_viewer_mapping
  lidar_viewer_tracking
  lidar_viewer_export
)

# Source builds also need a desktop entry: GNOME docks use the desktop ID
# and StartupWMClass, independently of GLFW's native window icon.
if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
  find_package(Python3 QUIET COMPONENTS Interpreter)
  if(Python3_Interpreter_FOUND)
    add_custom_target(install-user-desktop
      COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/tools/install_linux_desktop.py"
        --binary "$<TARGET_FILE:lidar_studio>"
      DEPENDS lidar_studio
      COMMENT "Registering LiDAR Studio in the user application menu and dock"
      VERBATIM)
  endif()
endif()

include(cmake/ExampleData.cmake)

include(CTest)
if(BUILD_TESTING)
  add_executable(rendering_smoke_test tests/rendering_smoke.cpp)
  target_link_libraries(rendering_smoke_test PRIVATE lidar_viewer_rendering glfw GLEW::GLEW OpenGL::GL)
  add_test(NAME rendering_smoke_test COMMAND rendering_smoke_test)
  set_tests_properties(rendering_smoke_test PROPERTIES TIMEOUT 30 SKIP_RETURN_CODE 77)
  add_executable(mapping_smoke_test tests/mapping_smoke.cpp)
  target_link_libraries(mapping_smoke_test PRIVATE lidar_viewer_mapping)
  add_test(NAME mapping_smoke_test COMMAND mapping_smoke_test)
  set_tests_properties(mapping_smoke_test PROPERTIES TIMEOUT 90)
  add_executable(panorama_smoke_test tests/panorama_smoke.cpp)
  target_include_directories(panorama_smoke_test PRIVATE include)
  add_test(NAME panorama_smoke_test COMMAND panorama_smoke_test)
  add_executable(background_worker_smoke_test tests/background_worker_smoke.cpp)
  target_include_directories(background_worker_smoke_test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
  target_link_libraries(background_worker_smoke_test PRIVATE Threads::Threads)
  add_test(NAME background_worker_smoke_test COMMAND background_worker_smoke_test)
  set_tests_properties(background_worker_smoke_test PROPERTIES TIMEOUT 15)
  find_package(Python3 QUIET COMPONENTS Interpreter)
  if(Python3_Interpreter_FOUND)
    add_executable(detector_setup_smoke_test tests/detector_setup_smoke.cpp)
    add_executable(detector_runtime_fixture tests/detector_runtime_fixture.cpp)
    target_link_libraries(detector_setup_smoke_test PRIVATE lidar_viewer_detector_setup OpenSSL::Crypto)
    if(TARGET LibArchive::LibArchive)
      target_link_libraries(detector_setup_smoke_test PRIVATE LibArchive::LibArchive)
    else()
      target_include_directories(detector_setup_smoke_test PRIVATE ${LibArchive_INCLUDE_DIRS})
      target_link_libraries(detector_setup_smoke_test PRIVATE ${LibArchive_LIBRARIES})
    endif()
    add_test(NAME detector_setup_smoke_test COMMAND detector_setup_smoke_test ${Python3_EXECUTABLE} $<TARGET_FILE:detector_runtime_fixture>)
    set_tests_properties(detector_setup_smoke_test PROPERTIES TIMEOUT 30)
    add_test(NAME detector_setup_installer_test COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_detector_setup.py)
    set_tests_properties(detector_setup_installer_test PROPERTIES ENVIRONMENT "PYTHONDONTWRITEBYTECODE=1")
    add_test(NAME detector_native_smoke_test COMMAND ${Python3_EXECUTABLE}
      ${CMAKE_CURRENT_SOURCE_DIR}/tests/detector_native_smoke.py $<TARGET_FILE:lidar_viewer_native>)
    set_tests_properties(detector_native_smoke_test PROPERTIES TIMEOUT 30)
    add_custom_target(check-native-package
      COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tests/native_package_smoke.py
        --packages ${CMAKE_BINARY_DIR}/packages
      COMMENT "Verifying the native helper in the packaged archive" VERBATIM)
    add_executable(learned_detector_smoke_test tests/learned_detector_smoke.cpp)
    target_link_libraries(learned_detector_smoke_test PRIVATE lidar_viewer_detector)
    add_test(NAME learned_detector_smoke_test COMMAND learned_detector_smoke_test ${Python3_EXECUTABLE})
    set_tests_properties(learned_detector_smoke_test PROPERTIES TIMEOUT 45)
    add_test(NAME terraseg_worker_smoke_test COMMAND ${Python3_EXECUTABLE} -B
      ${CMAKE_CURRENT_SOURCE_DIR}/tests/terraseg_worker_smoke.py)
    if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
      add_test(NAME linux_desktop_smoke_test COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tests/linux_desktop_smoke.py)
    endif()
  endif()
  add_executable(live_io_smoke_test tests/live_io_smoke.cpp)
  target_link_libraries(live_io_smoke_test PRIVATE lidar_viewer_live)
  add_test(NAME live_io_smoke_test COMMAND live_io_smoke_test)
  set_tests_properties(live_io_smoke_test PROPERTIES TIMEOUT 45
    ENVIRONMENT "ROS_DOMAIN_ID=187;ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST")
  add_executable(direct_live_smoke_test tests/direct_live_smoke.cpp)
  target_include_directories(direct_live_smoke_test PRIVATE src/io/ethernet)
  target_link_libraries(direct_live_smoke_test PRIVATE lidar_viewer_live)
  if(WIN32)
    target_link_libraries(direct_live_smoke_test PRIVATE ws2_32)
  endif()
  add_test(NAME direct_live_smoke_test COMMAND direct_live_smoke_test)
  set_tests_properties(direct_live_smoke_test PROPERTIES TIMEOUT 30)
  if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
    add_executable(file_dialog_smoke_test tests/file_dialog_smoke.cpp)
    target_link_libraries(file_dialog_smoke_test PRIVATE lidar_viewer_file_dialog)
    add_test(NAME file_dialog_smoke_test COMMAND file_dialog_smoke_test)
  endif()
  add_executable(roi_smoke_test tests/roi_smoke.cpp)
  target_link_libraries(roi_smoke_test PRIVATE lidar_viewer_roi)
  add_test(NAME roi_smoke_test COMMAND roi_smoke_test)
  add_executable(roi_export_smoke_test tests/roi_export_smoke.cpp)
  target_link_libraries(roi_export_smoke_test PRIVATE lidar_viewer_export Threads::Threads)
  add_test(NAME roi_export_smoke_test COMMAND roi_export_smoke_test)
  set_tests_properties(roi_export_smoke_test PROPERTIES TIMEOUT 30)
  add_executable(object_tracker_smoke_test tests/object_tracker_smoke.cpp)
  target_link_libraries(object_tracker_smoke_test PRIVATE lidar_viewer_tracking lidar_viewer_detector)
  add_test(NAME object_tracker_smoke_test COMMAND object_tracker_smoke_test)
  set_tests_properties(object_tracker_smoke_test PROPERTIES TIMEOUT 30)
  add_executable(imu_alignment_smoke_test tests/imu_alignment_smoke.cpp)
  target_link_libraries(imu_alignment_smoke_test PRIVATE lidar_viewer_bag)
  add_test(NAME imu_alignment_smoke_test COMMAND imu_alignment_smoke_test)
  add_executable(config_data_smoke_test tests/config_data_smoke.cpp src/settings/config.cpp)
  target_include_directories(config_data_smoke_test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
  target_compile_definitions(config_data_smoke_test PRIVATE LIDAR_VIEWER_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}")
  target_link_libraries(config_data_smoke_test PRIVATE lidar_viewer_export)
  add_test(NAME config_data_smoke_test COMMAND config_data_smoke_test)
  add_executable(settings_io_smoke_test tests/settings_io_smoke.cpp)
  target_include_directories(settings_io_smoke_test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
  add_test(NAME settings_io_smoke_test COMMAND settings_io_smoke_test)
  add_executable(ui_layout_smoke_test tests/ui_layout_smoke.cpp)
  target_include_directories(ui_layout_smoke_test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
  add_test(NAME ui_layout_smoke_test COMMAND ui_layout_smoke_test)
  add_executable(bag_io_smoke_test tests/bag_io_smoke.cpp)
  target_link_libraries(bag_io_smoke_test PRIVATE lidar_viewer_bag)
  add_test(NAME bag_io_smoke_test COMMAND bag_io_smoke_test)
  add_executable(bag_catalog_smoke_test tests/bag_catalog_smoke.cpp src/io/bag/bag_catalog.cpp)
  target_include_directories(bag_catalog_smoke_test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
  target_link_libraries(bag_catalog_smoke_test PRIVATE lidar_viewer_packets)
  add_test(NAME bag_catalog_smoke_test COMMAND bag_catalog_smoke_test)
  add_executable(algorithm_smoke_test
    tests/algorithm_smoke.cpp
    tests/algorithm_regression.cpp
  )
  lidar_warnings(algorithm_smoke_test)
  target_include_directories(algorithm_smoke_test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
  target_link_libraries(algorithm_smoke_test PRIVATE lidar_viewer_geometry lidar_viewer_bag)
  add_test(NAME algorithm_smoke_test COMMAND algorithm_smoke_test)
  include(cmake/StudioWorkspaceTests.cmake)
endif()

option(LIDAR_STUDIO_ENABLE_LIO "Build and bundle the offline Elevator-LIO worker" OFF)
if(LIDAR_STUDIO_ENABLE_LIO)
  add_subdirectory(tools/elevator_lio)
  add_dependencies(lidar_studio lidar_studio_lio)
  set_property(TARGET lidar_studio APPEND PROPERTY LINK_DEPENDS "$<TARGET_FILE:lidar_studio_lio>")
  add_custom_command(TARGET lidar_studio POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E copy_if_different
      "$<TARGET_FILE:lidar_studio_lio>" "$<TARGET_FILE_DIR:lidar_studio>"
    COMMAND ${CMAKE_COMMAND} -E copy_directory
      "$<TARGET_FILE_DIR:lidar_studio_lio>/lio-config" "$<TARGET_FILE_DIR:lidar_studio>/lio-config"
    VERBATIM)
endif()
option(LIDAR_STUDIO_ENABLE_EXTENDED_ODOMETRY "Build KISS-ICP and the offline RKO-LIO worker" "${LIDAR_STUDIO_ENABLE_LIO}")
if(LIDAR_STUDIO_ENABLE_EXTENDED_ODOMETRY)
  add_subdirectory(tools/rko_lio)
  target_compile_definitions(lidar_viewer_mapping PRIVATE LIDAR_STUDIO_HAS_KISS_ICP=1)
  target_link_libraries(lidar_viewer_mapping PRIVATE lidar_studio_kinematic_core)
  if(TARGET lidar_studio_loam_core)
    target_compile_definitions(lidar_viewer_mapping PRIVATE LIDAR_STUDIO_HAS_LOAM=1)
    target_link_libraries(lidar_viewer_mapping PRIVATE lidar_studio_loam_core)
  endif()
  add_dependencies(lidar_studio lidar_studio_rko_lio)
  set_property(TARGET lidar_studio APPEND PROPERTY LINK_DEPENDS "$<TARGET_FILE:lidar_studio_rko_lio>")
  add_custom_command(TARGET lidar_studio POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E copy_if_different
      "$<TARGET_FILE:lidar_studio_rko_lio>" "$<TARGET_FILE_DIR:lidar_studio>"
    VERBATIM)
endif()
include(cmake/Packaging.cmake)
include(cmake/AppInfo.cmake)
