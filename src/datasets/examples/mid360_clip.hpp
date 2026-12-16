#pragma once
#include "lidar_viewer/example_dataset.hpp"

namespace lidar_viewer {
inline constexpr std::uint64_t kMid360DrivingDbBytes=1468932096;
void ConvertMid360Recording(const std::filesystem::path & source,const std::filesystem::path & stage,
  ExamplePreparation preparation,const std::function<bool()> & keep_running,
  const std::filesystem::path & metadata={},std::string_view scene={});
ImuTimeline ReadMid360Imu(const std::filesystem::path & stage,const std::function<bool()> & keep_running);
}
