# Use Apple's system curl so app bundles use the OS certificate store and do
# not depend on a Homebrew CA bundle being present on the destination Mac.
if(APPLE)
  execute_process(COMMAND xcrun --show-sdk-path OUTPUT_VARIABLE example_macos_sdk
    OUTPUT_STRIP_TRAILING_WHITESPACE RESULT_VARIABLE example_sdk_result)
  if(NOT example_sdk_result EQUAL 0)
    message(FATAL_ERROR "The macOS SDK is required for HTTPS example downloads")
  endif()
  find_library(example_system_curl NAMES curl PATHS "${example_macos_sdk}/usr/lib" /usr/lib NO_DEFAULT_PATH)
  if(NOT example_system_curl)
    message(FATAL_ERROR "Could not find the macOS system libcurl")
  endif()
  set(example_curl_library "${example_system_curl}")
else()
  find_package(CURL REQUIRED)
  set(example_curl_library CURL::libcurl)
endif()
target_link_libraries(lidar_viewer_live PRIVATE ${example_curl_library})
find_package(OpenSSL REQUIRED COMPONENTS Crypto)
find_package(LibArchive REQUIRED)
find_package(ZLIB REQUIRED)
find_package(HDF5 REQUIRED MODULE COMPONENTS C HL)
add_library(lidar_viewer_example STATIC
  src/datasets/examples/example_archive.cpp
  src/datasets/examples/example_catalog.cpp
  src/datasets/examples/example_dataset.cpp
  src/datasets/examples/movin_clip.cpp)
target_include_directories(lidar_viewer_example PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/include")
target_include_directories(lidar_viewer_example SYSTEM PRIVATE ${HDF5_INCLUDE_DIRS})
target_compile_options(lidar_viewer_example PRIVATE ${HDF5_DEFINITIONS})
target_link_libraries(lidar_viewer_example PRIVATE ${example_curl_library} OpenSSL::Crypto Threads::Threads
  ${HDF5_HL_LIBRARIES} ${HDF5_LIBRARIES} ZLIB::ZLIB)
if(TARGET LibArchive::LibArchive)
  target_link_libraries(lidar_viewer_example PRIVATE LibArchive::LibArchive)
else()
  target_include_directories(lidar_viewer_example PRIVATE ${LibArchive_INCLUDE_DIRS})
  target_link_libraries(lidar_viewer_example PRIVATE ${LibArchive_LIBRARIES})
endif()
lidar_warnings(lidar_viewer_example)
target_link_libraries(lidar_studio PRIVATE lidar_viewer_example)

add_library(lidar_viewer_detector_setup STATIC src/inference/detector_setup.cpp src/inference/runtime_archive.cpp)
target_include_directories(lidar_viewer_detector_setup PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/include")
target_link_libraries(lidar_viewer_detector_setup PUBLIC lidar_viewer_export
  PRIVATE ${example_curl_library} OpenSSL::Crypto Boost::headers Threads::Threads)
if(TARGET LibArchive::LibArchive)
  target_link_libraries(lidar_viewer_detector_setup PRIVATE LibArchive::LibArchive)
else()
  target_include_directories(lidar_viewer_detector_setup PRIVATE ${LibArchive_INCLUDE_DIRS})
  target_link_libraries(lidar_viewer_detector_setup PRIVATE ${LibArchive_LIBRARIES})
endif()
lidar_warnings(lidar_viewer_detector_setup)
target_link_libraries(lidar_studio PRIVATE lidar_viewer_detector_setup)
