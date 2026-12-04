#pragma once

#include "lidar_viewer/mapping.hpp"

namespace lidar_viewer::traversability
{
struct Robot
{
  float length_m{1.2f}, width_m{.8f}, height_m{1.f}, clearance_m{.10f};
  float max_slope_deg{20.f}, max_step_m{.15f};
  float lidar_forward_m{}, lidar_left_m{}, lidar_yaw_deg{};
  float lookahead_m{};
};

enum class Status {Unknown, Clear, Slope, Step, Collision};
const char * StatusName(Status status);

struct Sample
{
  std::size_t frame{};
  Status status{Status::Unknown};
  Vec3 center;
  // Four floor corners followed by four roof corners.
  std::optional<std::array<Vec3, 8>> body;
  std::optional<Vec3> collision;
  std::optional<float> slope_deg, step_m;
  float observed_fraction{};
};

struct Result
{
  std::vector<Sample> samples;
  std::size_t unreadable_scans{};
};

// Replays registered raw returns in order and bounds evidence to recent scans.
// One assessment per scan pose, including unknowns for rejected scans.
std::optional<Result> Analyze(const std::vector<FrameHandle> & frames, std::size_t first_frame,
  const mapping::MethodResult & map, const Robot & robot, float mount_height_m,
  const Vec3 & map_up, mapping::Progress & progress);
}  // namespace lidar_viewer::traversability
