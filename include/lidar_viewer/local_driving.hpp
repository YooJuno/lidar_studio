#pragma once

#include "lidar_viewer/occupancy_grid.hpp"
#include "lidar_viewer/traversability.hpp"

namespace lidar_viewer::local_driving
{
struct Options
{
  int recent_scans{6};
  bool local_ground{true};
  float horizon_m{10.f}, min_turn_radius_m{6.f};
  float speed_mps{3.f}, braking_mps2{3.f};
};

// Horizontal occupancy-grid coordinates in metres. Heading is CCW from east.
struct Start {double x{}, y{}, heading{};};
enum class Status {Observed, Unobserved, Blocked};

struct Candidate
{
  float curvature_per_m{};
  std::vector<Start> path;
  std::vector<Status> segments;
  float observed_m{};
  Status status{Status::Unobserved};
  std::optional<Start> limit;
};

struct Snapshot
{
  std::size_t frame{}, scans_used{};
  mapping::OccupancyGrid grid;
  Start ego;
  std::vector<Candidate> candidates;
  float braking_distance_m{};
  std::optional<std::size_t> preferred;
};

// Test the swept robot footprint over forward constant-curvature candidates.
std::vector<Candidate> EvaluateCandidates(const mapping::OccupancyGrid & grid, const Start & ego,
  const traversability::Robot & robot, const Options & options, const mapping::Progress & progress);

// Reconstruct evidence from the selected uncorrected pose and preceding scans.
// Only this window contributes to the grid. An empty optional means cancelled.
std::optional<Snapshot> EvaluateScan(const std::vector<FrameHandle> & frames, std::size_t first_frame,
  const mapping::MethodResult & odometry, std::size_t frame, const traversability::Robot & robot,
  float mount_height_m, const Vec3 & up, const Options & options, mapping::Progress & progress);
}  // namespace lidar_viewer::local_driving
