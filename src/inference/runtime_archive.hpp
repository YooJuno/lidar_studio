#pragma once
#include <filesystem>
#include <functional>

namespace lidar_viewer::inference {
// Extract a checksum-verified standalone runtime, preserving relative links.
// The callback keeps cancellation responsive during large file copies.
void ExtractRuntimeArchive(const std::filesystem::path & archive,const std::filesystem::path & directory,
  const std::function<void()> & check);
}
