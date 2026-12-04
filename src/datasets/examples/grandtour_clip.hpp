#pragma once
#include "lidar_viewer/imu_alignment.hpp"

#include <cstddef>
#include <filesystem>
#include <functional>

namespace lidar_viewer {
void ConvertGrandTourRecording(const std::filesystem::path & source,
  const std::filesystem::path & stage, std::size_t scan_count, const std::function<bool()> & keep_running);
ImuTimeline ReadGrandTourImu(const std::filesystem::path & source,
  const std::function<bool()> & keep_running);
}
