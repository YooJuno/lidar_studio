#pragma once

#include "lidar_viewer/data_io.hpp"
#include "lidar_viewer/display_alignment.hpp"
#include "lidar_viewer/obstacle_height.hpp"
#include "lidar_viewer/ui_layout.hpp"

#include <cstddef>
#include <string>

namespace lidar_viewer
{
struct MappingInput
{
  std::size_t revision{};
  std::size_t first_index{};
  std::size_t scan_count{};
  std::size_t viewer_scan{};
  fs::path path;
  std::string name;
};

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
  void DrawInline(float scale, const std::vector<FrameHandle> & frames, const MappingInput & input,
    const MappingGroundSettings & ground = {});
  void Draw(bool open, const UiLayout & layout, const std::vector<FrameHandle> & frames,
    const MappingInput & input, bool is_live, bool loading, const MappingGroundSettings & ground = {});

private:
  void DrawContent(float scale, const std::vector<FrameHandle> & frames, bool is_live, bool loading,
    const MappingGroundSettings & ground);
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
}  // namespace lidar_viewer
