#pragma once

#include "lidar_viewer/mapping.hpp"

namespace lidar_viewer::mapping
{
enum class Occupancy : std::uint8_t {Occupied = 0, Unknown = 205, Free = 254};

struct GridOptions
{
  ObstacleLayer heights;
  float resolution_m{.10f};
};

struct OccupancyGrid
{
  float resolution_m{};
  double origin_x_m{}, origin_y_m{};
  int width{}, height{};
  std::size_t unreadable_scans{};
  // Image order, with the northernmost row first.
  std::vector<Occupancy> cells;
};

// Raycast registered returns through the obstacle height band above the initial floor.
std::optional<OccupancyGrid> BuildOccupancyGrid(const std::vector<FrameHandle> & frames,
  std::size_t first_frame, const MethodResult & map, const GridOptions & options, Progress & progress);

fs::path ExportOccupancyGrid(const OccupancyGrid & grid, const fs::path & parent);
}  // namespace lidar_viewer::mapping
