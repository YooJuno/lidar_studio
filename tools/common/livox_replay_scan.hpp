#pragma once

#include <array>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <stdexcept>
#include <vector>

namespace lidar_studio::replay {

// The app stores each point as four float32 values and its timing as an
// offset (uint32 ns), tag and scan line. Read both arrays in bulk and reuse
// their allocations across the recording.
struct LivoxScan {
  using Point = std::array<float,4>;
  using PointTiming = std::array<std::uint8_t,6>;
  static_assert(sizeof(Point)==16 && sizeof(PointTiming)==6);

  std::int64_t start_ns{};
  std::vector<Point> points;
  std::vector<PointTiming> timing;

  void Read(const std::filesystem::path & path) {
    auto timing_path=path;
    timing_path.replace_extension(".livox");
    std::ifstream timing_file(timing_path,std::ios::binary);
    if(!timing_file.read(reinterpret_cast<char *>(&start_ns),sizeof(start_ns)) ||
        start_ns<=0 || start_ns>4000000000000000000ll)
      throw std::runtime_error("Invalid MID-360 scan timestamp");

    const auto bytes=std::filesystem::file_size(path);
    const auto count=bytes/sizeof(Point);
    const auto timing_bytes=count*sizeof(PointTiming);
    if(bytes%sizeof(Point) || count>100000 ||
        std::filesystem::file_size(timing_path)!=sizeof(start_ns)+timing_bytes)
      throw std::runtime_error("MID-360 point and timing counts differ");

    points.resize(count);
    timing.resize(count);
    std::ifstream point_file(path,std::ios::binary);
    if(!point_file || (count &&
        (!point_file.read(reinterpret_cast<char *>(points.data()),static_cast<std::streamsize>(bytes)) ||
         !timing_file.read(reinterpret_cast<char *>(timing.data()),static_cast<std::streamsize>(timing_bytes)))))
      throw std::runtime_error("Truncated MID-360 scan");
  }

  std::uint32_t Offset(std::size_t i) const {
    std::uint32_t result;
    std::memcpy(&result,timing[i].data(),sizeof(result));
    if(result>=1000000000u) throw std::runtime_error("Invalid MID-360 point timestamp");
    return result;
  }
};
} // namespace lidar_studio::replay
