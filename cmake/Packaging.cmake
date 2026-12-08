set(CPACK_PACKAGE_NAME "lidar_studio")
set(CPACK_PACKAGE_VENDOR "YooJuno")
set(CPACK_PACKAGE_CONTACT "https://github.com/YooJuno/lidar_studio/issues")
set(CPACK_PACKAGE_DESCRIPTION_SUMMARY "LiDAR viewer with Ethernet capture, ground segmentation and ROI tools")
if(NOT CPACK_PACKAGE_VERSION)
  set(CPACK_PACKAGE_VERSION "${PROJECT_VERSION}")
endif()
set(CPACK_PACKAGE_FILE_NAME "lidar_studio-${CPACK_PACKAGE_VERSION}-${CMAKE_SYSTEM_NAME}-${CMAKE_SYSTEM_PROCESSOR}")
set(CPACK_PACKAGE_DIRECTORY "${CMAKE_BINARY_DIR}/packages")
set(LIDAR_STUDIO_BUNDLED_DETECTOR "" CACHE PATH "Prepared offline detector runtime and models for Mac packages")

if(APPLE)
  if(NOT CMAKE_OSX_DEPLOYMENT_TARGET)
    execute_process(COMMAND sw_vers -productVersion OUTPUT_VARIABLE lidar_macos_version
      OUTPUT_STRIP_TRAILING_WHITESPACE COMMAND_ERROR_IS_FATAL ANY)
    string(REGEX MATCH "^[0-9]+\\.[0-9]+" CMAKE_OSX_DEPLOYMENT_TARGET "${lidar_macos_version}")
  endif()
  set_target_properties(lidar_studio PROPERTIES MACOSX_BUNDLE TRUE
    MACOSX_BUNDLE_INFO_PLIST "${CMAKE_CURRENT_SOURCE_DIR}/cmake/macos/Info.plist.in"
    MACOSX_BUNDLE_BUNDLE_NAME "LiDAR Studio"
    MACOSX_BUNDLE_ICON_FILE "lidar-studio.icns"
    MACOSX_BUNDLE_GUI_IDENTIFIER "io.github.yoojuno.lidar"
    MACOSX_BUNDLE_SHORT_VERSION_STRING "${CPACK_PACKAGE_VERSION}"
    MACOSX_BUNDLE_BUNDLE_VERSION "${CPACK_PACKAGE_VERSION}")
  set_source_files_properties("${CMAKE_CURRENT_SOURCE_DIR}/resources/icons/lidar-studio.icns"
    PROPERTIES MACOSX_PACKAGE_LOCATION Resources)
  target_sources(lidar_studio PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/resources/icons/lidar-studio.icns")
  install(TARGETS lidar_studio BUNDLE DESTINATION .)
  # Keep the executable/CLI name stable; Finder uses the installed bundle name.
  install(CODE [[
    file(RENAME "${CMAKE_INSTALL_PREFIX}/lidar_studio.app"
      "${CMAKE_INSTALL_PREFIX}/LiDAR Studio.app")
  ]])
  set(resource_destination "LiDAR Studio.app/Contents/Resources")
  set(CPACK_GENERATOR DragNDrop)
  set(CPACK_DMG_VOLUME_NAME "LiDAR Studio")
elseif(WIN32)
  enable_language(RC)
  configure_file("${CMAKE_CURRENT_SOURCE_DIR}/resources/app_icon.rc.in"
    "${CMAKE_CURRENT_BINARY_DIR}/generated/app_icon.rc" @ONLY)
  target_sources(lidar_studio PRIVATE "${CMAKE_CURRENT_BINARY_DIR}/generated/app_icon.rc")
  target_sources(lidar_studio PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/resources/app.manifest")
  install(TARGETS lidar_studio RUNTIME DESTINATION .)
  set(resource_destination ".")
  if(DEFINED VCPKG_INSTALLED_DIR AND DEFINED VCPKG_TARGET_TRIPLET)
    install(DIRECTORY "${VCPKG_INSTALLED_DIR}/${VCPKG_TARGET_TRIPLET}/bin/" DESTINATION .
      FILES_MATCHING PATTERN "*.dll")
    install(DIRECTORY "${VCPKG_INSTALLED_DIR}/${VCPKG_TARGET_TRIPLET}/share/" DESTINATION third-party-licenses
      FILES_MATCHING PATTERN "copyright")
  endif()
  # Include the redistributable runtime beside the executable.
  set(CMAKE_INSTALL_SYSTEM_RUNTIME_DESTINATION .)
  set(CMAKE_INSTALL_OPENMP_LIBRARIES TRUE)
  include(InstallRequiredSystemLibraries)
  set(CPACK_GENERATOR ZIP)
  set(CPACK_PACKAGE_INSTALL_DIRECTORY "LiDAR Studio")
  set(CPACK_PACKAGE_INSTALL_REGISTRY_KEY "LiDAR Studio")
  set(CPACK_NSIS_PACKAGE_NAME "LiDAR Studio")
  set(CPACK_NSIS_DISPLAY_NAME "LiDAR Studio")
  set(CPACK_NSIS_EXECUTABLES_DIRECTORY ".")
  set(CPACK_NSIS_INSTALLED_ICON_NAME "lidar_studio.exe")
  set(CPACK_NSIS_INSTALL_ROOT "$PROGRAMFILES64")
  set(CPACK_PACKAGE_EXECUTABLES "lidar_studio" "LiDAR Studio")
else()
  install(TARGETS lidar_studio RUNTIME DESTINATION lib/lidar_studio)
  install(PROGRAMS "${CMAKE_CURRENT_SOURCE_DIR}/cmake/linux/lidar_studio"
    "${CMAKE_CURRENT_SOURCE_DIR}/cmake/linux/lidar-viewer" DESTINATION bin)
  install(FILES "${CMAKE_CURRENT_SOURCE_DIR}/resources/lidar-viewer.desktop" DESTINATION share/applications)
  install(FILES "${CMAKE_CURRENT_SOURCE_DIR}/resources/icons/lidar-studio.svg"
    DESTINATION share/icons/hicolor/scalable/apps RENAME lidar-viewer.svg)
  foreach(icon_size IN ITEMS 16 24 32 48 64 128 256 512 1024)
    install(FILES "${CMAKE_CURRENT_SOURCE_DIR}/resources/icons/lidar-studio-${icon_size}.png"
      DESTINATION "share/icons/hicolor/${icon_size}x${icon_size}/apps" RENAME lidar-viewer.png)
  endforeach()
  set(resource_destination "share/lidar_studio")
  set(LIDAR_STUDIO_UBUNTU_VERSION "" CACHE STRING "Ubuntu release for the Debian package filename")
  if(LIDAR_STUDIO_UBUNTU_VERSION)
    set(CPACK_PACKAGE_FILE_NAME "lidar_studio-${CPACK_PACKAGE_VERSION}-Ubuntu${LIDAR_STUDIO_UBUNTU_VERSION}-${CMAKE_SYSTEM_PROCESSOR}")
  endif()
  set(CPACK_GENERATOR DEB)
  set(CPACK_DEBIAN_PACKAGE_NAME "lidar-studio")
  set(CPACK_DEBIAN_PACKAGE_CONFLICTS "lidarviewer")
  set(CPACK_DEBIAN_PACKAGE_REPLACES "lidarviewer")
  set(CPACK_DEBIAN_PACKAGE_PROVIDES "lidarviewer")
  set(CPACK_DEBIAN_PACKAGE_SHLIBDEPS ON)
  set(CPACK_DEBIAN_PACKAGE_MAINTAINER "YooJuno")
  set(CPACK_DEBIAN_PACKAGE_DEPENDS "zenity, ca-certificates")
  if(LIDAR_VIEWER_ENABLE_ROSBAG AND rosbag2_cpp_FOUND)
    set(CPACK_DEBIAN_PACKAGE_DEPENDS "zenity, ca-certificates, ros-jazzy-rclcpp, ros-jazzy-rosbag2-cpp, ros-jazzy-sensor-msgs, ros-jazzy-tf2-msgs, ros-jazzy-rmw-fastrtps-cpp, ros-jazzy-rosbag2-storage-mcap, ros-jazzy-rosbag2-storage-sqlite3")
    set_target_properties(lidar_studio PROPERTIES INSTALL_RPATH "/opt/ros/jazzy/lib")
    if(LIDAR_STUDIO_UBUNTU_VERSION)
      string(APPEND CPACK_PACKAGE_FILE_NAME "-jazzy")
    endif()
  else()
    string(APPEND CPACK_PACKAGE_FILE_NAME "-standalone")
  endif()
endif()
if(TARGET lidar_studio_lio OR TARGET lidar_studio_rko_lio)
  if(APPLE)
    set(lio_destination "LiDAR Studio.app/Contents/MacOS")
  elseif(WIN32)
    set(lio_destination ".")
  else()
    set(lio_destination "lib/lidar_studio")
  endif()
endif()
if(TARGET lidar_studio_rko_lio)
  install(TARGETS lidar_studio_rko_lio RUNTIME DESTINATION "${lio_destination}")
  install(DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/tools/rko_lio/licenses/"
    DESTINATION "${resource_destination}/third-party-licenses")
endif()
if(TARGET lidar_studio_lio)
  install(TARGETS lidar_studio_lio RUNTIME DESTINATION "${lio_destination}")
  install(DIRECTORY "$<TARGET_FILE_DIR:lidar_studio_lio>/lio-config"
    DESTINATION "${lio_destination}")
endif()

install(DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/config/" DESTINATION "${resource_destination}/config"
  FILES_MATCHING PATTERN "*.cfg" PATTERN "*.yaml")
install(DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/python/" DESTINATION "${resource_destination}/python"
  FILES_MATCHING PATTERN "*.py" PATTERN "*.json" PATTERN "__pycache__" EXCLUDE)
install(TARGETS lidar_viewer_native
  RUNTIME DESTINATION "${resource_destination}/python/lidar_detection"
  LIBRARY DESTINATION "${resource_destination}/python/lidar_detection")
install(FILES "${CMAKE_CURRENT_SOURCE_DIR}/tools/setup_detector.py"
  "${CMAKE_CURRENT_SOURCE_DIR}/tools/setup_terraseg.py"
  "${CMAKE_CURRENT_SOURCE_DIR}/tools/setup_centerpoint_training.py"
  "${CMAKE_CURRENT_SOURCE_DIR}/tools/benchmark_perception.py"
  "${CMAKE_CURRENT_SOURCE_DIR}/tools/compare_perception_reports.py"
  "${CMAKE_CURRENT_SOURCE_DIR}/tools/nuscenes_benchmark_data.py"
  "${CMAKE_CURRENT_SOURCE_DIR}/tools/nuscenes_benchmark_metrics.py" DESTINATION "${resource_destination}/tools")
install(FILES "${CMAKE_CURRENT_SOURCE_DIR}/README.md" DESTINATION "${resource_destination}")
install(FILES "${CMAKE_CURRENT_SOURCE_DIR}/LICENSE" "${CMAKE_CURRENT_SOURCE_DIR}/THIRD_PARTY_NOTICES.md"
  DESTINATION "${resource_destination}")
if(APPLE AND LIDAR_STUDIO_BUNDLED_DETECTOR)
  foreach(required IN ITEMS runtime/bin/python3 models/centerpoint-tiny-v4.1/centerpoint-tiny-v4.1-portable-v2.onnx
      models/centerpoint-shortrange-v2.0.0/centerpoint-shortrange-v2.0.0-portable-v2.onnx manifest.json)
    if(NOT EXISTS "${LIDAR_STUDIO_BUNDLED_DETECTOR}/${required}")
      message(FATAL_ERROR "Incomplete bundled detector: ${required}")
    endif()
  endforeach()
endif()
# Keep documentation in the default install component. DragNDrop installs
# components separately; a later documentation component would modify the
# already-signed app and make the distributed DMG fail signature verification.
install(DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/docs/" DESTINATION "${resource_destination}/docs"
  FILES_MATCHING PATTERN "*.md" PATTERN "*.png" PATTERN "*.gif" PATTERN "*.mp4")
install(DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/third_party/licenses/" DESTINATION "${resource_destination}/third-party-licenses")
install(FILES "${CMAKE_CURRENT_SOURCE_DIR}/third_party/fugseg/LICENSE"
  DESTINATION "${resource_destination}/third-party-licenses" RENAME FugSeg-MIT.txt)
install(FILES "${CMAKE_CURRENT_SOURCE_DIR}/third_party/ground_segmentation/LICENSE.txt"
  DESTINATION "${resource_destination}/third-party-licenses" RENAME GSeg3D-BSD-3-Clause.txt)
install(FILES "${CMAKE_CURRENT_SOURCE_DIR}/third_party/linefit_ground_segmentation/LICENSE"
  DESTINATION "${resource_destination}/third-party-licenses" RENAME LineFit-BSD-3-Clause.txt)
install(FILES "${CMAKE_CURRENT_SOURCE_DIR}/third_party/patchwork_plusplus/LICENSE"
  DESTINATION "${resource_destination}/third-party-licenses" RENAME PatchworkPlusPlus-BSD-2-Clause.txt)
install(FILES "${dear_imgui_SOURCE_DIR}/LICENSE.txt"
  DESTINATION "${resource_destination}/third-party-licenses" RENAME Dear-ImGui-MIT.txt)
if(APPLE)
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  set(lidar_fixup_dirs ${PCL_LIBRARY_DIRS})
  foreach(prefix IN LISTS CMAKE_PREFIX_PATH)
    list(APPEND lidar_fixup_dirs "${prefix}/lib")
  endforeach()
  if(TARGET lidar_studio_loam_core)
    # Homebrew Ceres can pull in GCC's Fortran runtime through OpenBLAS.
    # Its sibling dylibs live outside the prefix's top-level lib directory.
    foreach(prefix IN ITEMS ${CMAKE_PREFIX_PATH} /opt/homebrew /usr/local)
      set(lidar_gcc_runtime_dir "${prefix}/opt/gcc/lib/gcc/current")
      if(IS_DIRECTORY "${lidar_gcc_runtime_dir}")
        list(APPEND lidar_fixup_dirs "${lidar_gcc_runtime_dir}")
      endif()
    endforeach()
    list(REMOVE_DUPLICATES lidar_fixup_dirs)
  endif()
  install(CODE "set(lidar_fixup_dirs \"${lidar_fixup_dirs}\")")
  install(CODE "set(lidar_sign_python \"${Python3_EXECUTABLE}\")\nset(lidar_sign_script \"${CMAKE_CURRENT_SOURCE_DIR}/tools/sign_macos_bundle.py\")")
  install(CODE [[
    include(BundleUtilities)
    set(BU_CHMOD_BUNDLE_ITEMS ON)
    fixup_bundle("${CMAKE_INSTALL_PREFIX}/LiDAR Studio.app" "" "${lidar_fixup_dirs}")
  ]])
  # The standalone interpreter and wheels already use relocatable loader paths.
  # Copy them after main-app fixup so BundleUtilities cannot rewrite their
  # Python-relative dependencies into main-executable-relative paths.
  if(LIDAR_STUDIO_BUNDLED_DETECTOR)
    install(DIRECTORY "${LIDAR_STUDIO_BUNDLED_DETECTOR}/" DESTINATION "${resource_destination}/detector" USE_SOURCE_PERMISSIONS
      PATTERN "__pycache__" EXCLUDE PATTERN "*.pyc" EXCLUDE)
  endif()
  install(CODE [[
    execute_process(COMMAND "${lidar_sign_python}" "${lidar_sign_script}" "${CMAKE_INSTALL_PREFIX}/LiDAR Studio.app"
      COMMAND_ERROR_IS_FATAL ANY)
  ]])
endif()
include(CPack)
