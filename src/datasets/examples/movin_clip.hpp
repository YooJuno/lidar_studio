#pragma once

#include "lidar_viewer/example_dataset.hpp"

namespace lidar_viewer {

// Expand one raw ZIP member and convert the selected MOVIN scans to Z-up XYZI.
void ConvertMovinClip(const std::filesystem::path & compressed, const std::filesystem::path & stage,
  std::uint64_t hdf5_size, const char * hdf5_sha256, std::size_t first_frame,
  const ExampleFile * members, std::size_t count, const std::function<bool()> & keep_running);

}  // namespace lidar_viewer
