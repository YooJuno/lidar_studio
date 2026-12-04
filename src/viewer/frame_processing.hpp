#pragma once

#include "lidar_viewer/algorithms/clustering.hpp"
#include "lidar_viewer/algorithms/ground_removal.hpp"
#include "lidar_viewer/display_alignment.hpp"
#include "lidar_viewer/obstacle_height.hpp"
#include "lidar_viewer/roi.hpp"

#include <memory>
#include <optional>

namespace lidar_viewer
{
class TerraSeg;

namespace frame_processing
{
struct AlignmentOptions
{
  DisplayAlignment manual;
  ImuMountSettings imu_mount;
  float ground_offset{0};
  bool imu_enabled{false};
};

struct DisplayOptions
{
  RoiSettings roi;
  algorithms::ClusteringParams clustering;
  ObstacleHeightFilter obstacle_height;
  float expected_ground_z{0};
  bool ground_enabled{false};
};

struct GeometryOptions
{
  AlignmentOptions alignment;
  algorithms::GroundRemovalParams ground;
  RoiSettings exclusions;
  DisplayOptions display;
};

struct DetectorFrame
{
  std::shared_ptr<const std::vector<KittiPoint>> points;
  float yaw{0};
};

struct DisplayFrame
{
  std::shared_ptr<const FrameData> frame;
  std::vector<algorithms::Cluster> clusters;
  std::size_t ground_points{0}, obstacle_points{0};
  std::optional<double> clustering_ms;
  double elapsed_ms{0};
};

struct GeometryResult
{
  std::shared_ptr<const FrameData> processed;
  DisplayFrame display;
  DetectorFrame detector;
  RoiCoordinateFrame coordinates;
  ImuLevelingResult leveling;
  std::size_t obstacles{0}, excluded_points{0};
  bool ground_pass{false};
  std::optional<double> ground_ms;
  double elapsed_ms{0};
};

void ApplyGlobalAlignment(FrameData & frame, float ground_offset);
Vec3 SensorUp(const AlignmentOptions & options, const std::optional<FrameImuData> & imu);
DisplayFrame BuildDisplayFrame(const std::shared_ptr<const FrameData> & processed, std::size_t non_ground,
  const RoiCoordinateFrame & coordinates, const DisplayOptions & options);
DetectorFrame BuildDetectorFrame(const FrameData & source, const AlignmentOptions & options);

// The source is already translated by the dataset floor offset. Keep it in
// sensor point order for learned inference, then remove exclusions for ground.
GeometryResult ProcessFrame(const FrameData & source, const GeometryOptions & options,
  bool prepare_detector, TerraSeg * terraseg);
}  // namespace frame_processing
}  // namespace lidar_viewer
