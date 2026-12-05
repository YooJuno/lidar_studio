#pragma once

#include "lidar_viewer/data_io.hpp"
#include "lidar_viewer/display_alignment.hpp"
#include "lidar_viewer/obstacle_height.hpp"
#include "lidar_viewer/ui_layout.hpp"

namespace lidar_viewer
{
struct MappingGroundSettings
{
  DisplayAlignment alignment;
  ImuMountSettings imu_mount;
  float mount_height_m{};
  ObstacleHeightRange height;
  bool imu_enabled{false}, obstacles_enabled{false};
};

class MappingWorkspace
{
public:
  MappingWorkspace();
  ~MappingWorkspace();
  void Draw(bool open, const UiLayout & layout, const std::vector<FrameHandle> & frames,
    const fs::path & source, bool is_live, bool loading, const MappingGroundSettings & ground = {});

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
}  // namespace lidar_viewer
