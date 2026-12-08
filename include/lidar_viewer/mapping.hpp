#pragma once

#include "lidar_viewer/data_io.hpp"
#include "lidar_viewer/obstacle_height.hpp"

#include <atomic>
#include <memory>

namespace lidar_viewer::mapping
{
enum class Method {Icp, Gicp, Ndt, Lio, ElevatorLio, KissIcp, RkoLio, Loam, ContinuousIcp, KinematicIcp};
inline constexpr std::array<Method, 3> kMethods{Method::Icp, Method::Gicp, Method::Ndt};
const char * MethodName(Method method);
inline bool IsNativeOdometry(Method method) {
  return method==Method::KissIcp || method==Method::Loam ||
    method==Method::ContinuousIcp || method==Method::KinematicIcp;
}
inline bool IsLio(Method method) {return method==Method::Lio || method==Method::ElevatorLio || method==Method::RkoLio;}

struct Options
{
  float voxel_m{.4f};
  float match_distance_m{2.f};
  float ndt_cell_m{2.f};
  int iterations{35};
};

enum class Status {Seed, Registered, Unreadable, Sparse, NoConvergence, ExcessMotion, LowOverlap, LioPose, NoLioPose, OdometryLost};
const char * StatusName(Status status);

struct Pose
{
  Vec3 position;
  std::array<float, 4> orientation_xyzw{0, 0, 0, 1};
};

struct ScanResult
{
  std::size_t frame{}; // Zero-based index in the original recording.
  std::optional<std::int64_t> timestamp_ns;
  Status status{Status::Unreadable};
  std::optional<Pose> pose;
  std::optional<float> overlap, inlier_rmse_m;
  std::optional<double> registration_ms;
  std::optional<float> elevator_displacement_m;
};

struct MethodResult
{
  Method method;
  std::vector<ScanResult> scans;
  std::vector<Vec3> map;
  bool map_limit_reached{false};
  bool loop_corrected{false};
  std::optional<Vec3> gravity_up{};
};

struct Result
{
  std::vector<MethodResult> methods;
  bool cancelled{false};
  std::string first_read_error;
  std::optional<FrameImuData> origin_imu;
  std::string odometry_error;
};

struct MappingPreview
{
  MethodResult map;
  std::size_t frame{};
};

struct Progress
{
  std::atomic<std::size_t> completed{0};
  std::atomic<bool> cancel{false};
  std::atomic<bool> awaiting_lio{false};
  std::atomic<int> active_odometry{-1};
  bool show_preview{false}; // Set before starting the worker.
  // Read and write with std::atomic_load and std::atomic_store.
  std::shared_ptr<const MappingPreview> preview;
};

struct ScanOverlay
{
  std::vector<Vec3> points;
  Vec3 origin;
  std::array<Vec3, 3> axis_ends;
};

// Preview one scan in the same fixed coordinate frame as the registered map.
ScanOverlay LoadScanOverlay(const FrameHandle & frame, const Options & options, const Pose & pose);

// Each method gets the same ordered raw scans. The first usable scan defines
// the run's local coordinate system. Only accepted poses update either map.
Result Run(const std::vector<FrameHandle> & frames, std::size_t first_frame,
  const Options & options, const std::vector<Method> & methods, Progress & progress);

// Align and fuse externally estimated LiDAR poses into the same map convention as Run.
void FuseTrajectoryMap(MethodResult & estimate, const std::vector<FrameHandle> & frames,
  const Options & options, const MethodResult * reference, Progress & progress);

struct LoopOptions
{
  std::size_t anchor_frame{}, revisit_frame{};
  bool seed_at_anchor{false};
  Vec3 seed_shift_m;
  float seed_yaw_deg{};
};

struct MatchQuality
{
  float overlap{};
  std::optional<float> inlier_rmse_m;
};

struct LoopPreview
{
  Method method;
  std::size_t anchor_frame{}, revisit_frame{};
  Pose original_relative, aligned_relative;
  MatchQuality before, after;
  float translation_change_m{}, rotation_change_deg{};
  bool can_apply{false};
  // Both versions of the revisit are expressed in the anchor scan's coordinates.
  std::vector<Vec3> anchor, original_revisit, aligned_revisit;
};

// Inspect the selected scan pair without rebuilding or changing the active map.
std::optional<LoopPreview> PreviewLoop(const std::vector<FrameHandle> & frames, std::size_t first_frame,
  const Options & options, const MethodResult & original, const LoopOptions & loop, Progress & progress);

// Apply a preview to a copy of the source map. Cancellation preserves the original result.
std::optional<MethodResult> ApplyLoop(const std::vector<FrameHandle> & frames, std::size_t first_frame,
  const Options & options, const MethodResult & original, const LoopPreview & preview, Progress & progress);

struct ObstacleLayer
{
  ObstacleHeightRange range;
  float mount_height_m{};
  Vec3 up{0, 0, 1};

  bool Contains(const Vec3 & point) const
  {
    return range.Contains(point.x*up.x + point.y*up.y + point.z*up.z + mount_height_m);
  }
};

// Write one new directory under an existing folder. Existing runs are never overwritten.
fs::path Export(const MethodResult & result, const fs::path & parent,
  const std::optional<ObstacleLayer> & obstacles = std::nullopt);
}  // namespace lidar_viewer::mapping
