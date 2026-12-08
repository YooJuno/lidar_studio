#pragma once

#include "lidar_viewer/mapping.hpp"

namespace lidar_viewer {class PreparedRoi;}

namespace lidar_viewer::mapping
{
enum class Occupancy : std::uint8_t {Occupied = 0, Unknown = 205, Free = 254};

struct GridTerrainOptions
{
  float max_slope_deg{20.f};
  float max_step_m{.15f};
  float footprint_radius_m{};

  bool operator==(const GridTerrainOptions & other) const
  {
    return max_slope_deg == other.max_slope_deg && max_step_m == other.max_step_m &&
      footprint_radius_m == other.footprint_radius_m;
  }
};

struct GridOptions
{
  ObstacleLayer heights;
  float resolution_m{.10f};
  // No terrain settings selects the original constant-height projection.
  std::optional<GridTerrainOptions> terrain;
  bool allow_unobserved{false};
  std::size_t rays_per_scan{8192};
};

struct OccupancyGrid
{
  float resolution_m{};
  double origin_x_m{}, origin_y_m{};
  int width{}, height{};
  std::size_t unreadable_scans{};
  // Image order, with the northernmost row first.
  std::vector<Occupancy> cells;
  std::optional<GridTerrainOptions> terrain;
};

// With local terrain enabled, project rays through the obstacle band above measured ground.
// Sensor-space ROI exclusions discard the entire return, including its ray.
std::optional<OccupancyGrid> BuildOccupancyGrid(const std::vector<FrameHandle> & frames,
  std::size_t first_frame, const MethodResult & map, const GridOptions & options, Progress & progress,
  const PreparedRoi * sensor_roi = nullptr);

fs::path ExportOccupancyGrid(const OccupancyGrid & grid, const fs::path & parent);
}  // namespace lidar_viewer::mapping
