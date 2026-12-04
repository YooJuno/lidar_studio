#pragma once

#include <optional>

namespace lidar_viewer
{
struct ObstacleHeightRange
{
  float minimum_m{.15f};
  float maximum_m{2.5f};

  bool Valid() const {return minimum_m >= 0.f && maximum_m <= 50.f && minimum_m <= maximum_m;}
  bool Contains(float height_m) const {return height_m >= minimum_m && height_m <= maximum_m;}
};

struct ObstacleHeightFilter
{
  bool enabled{false};
  ObstacleHeightRange range;
  // When unset, use Expected ground Z in aligned coordinates.
  std::optional<float> sensor_mount_m;

  float GroundZ(float sensor_z, float expected_ground_z) const
  {
    return sensor_mount_m ? sensor_z - *sensor_mount_m : expected_ground_z;
  }
};
}  // namespace lidar_viewer
