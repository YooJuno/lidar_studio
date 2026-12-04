#pragma once

#include <cstddef>
#include <filesystem>
#include <functional>

namespace lidar_viewer {
void ConvertGrandTourRecording(const std::filesystem::path & source,
  const std::filesystem::path & stage, std::size_t scan_count, const std::function<bool()> & keep_running);
}
