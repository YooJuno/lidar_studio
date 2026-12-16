#pragma once

#include <array>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <vector>
#include <string_view>

namespace lidar_viewer {
struct VigsScan {
  std::uint64_t stamp{};
  std::vector<std::array<float,4>> points;
  std::vector<std::uint64_t> timestamps;
};

void ReadVigsScans(const std::filesystem::path & archive,std::string_view scene,const std::function<bool()> & keep_running,
  const std::function<void(const VigsScan &)> & receive);
void ReadVigsMotion(const std::filesystem::path & archive,const std::filesystem::path & stage,std::string_view scene,
  const std::function<bool()> & keep_running,
  const std::function<void(std::uint64_t,const std::array<double,3> &,const std::array<double,3> &)> & receive);
}
