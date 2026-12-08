#pragma once

#include "lidar_viewer/object_tracker.hpp"
#include "lidar_viewer/panorama.hpp"
#include "lidar_viewer/rendering.hpp"
#include "lidar_viewer/roi.hpp"
#include "lidar_viewer/ui_layout.hpp"

#include <utility>

struct ImDrawList;

namespace lidar_viewer::rendering
{
struct DetectionOverlay
{
  const std::vector<algorithms::Detection> & detections;
  const std::vector<ObjectTrack> & tracks;
  const TrackingParams & tracking;
};

struct PanoramaOverlay
{
  UiRect viewport;
  float scale;
  const PanoramaView & view;
  bool show_grid;
  float yaw_deg;
  const RoiCoordinateFrame & sensor_frame;
  const DetectionOverlay * objects;
};

std::array<Vec3, 8> ObjectBoxCorners(const algorithms::BoundingBox3D & bounds,
  const algorithms::OrientedBox3D & oriented);
std::pair<Color, Color> DetectionClassColors(int class_id);
void DrawPanoramaOverlay(ImDrawList & draw, const PanoramaOverlay & overlay);
void DrawDatasetBoxes(ImDrawList & draw, const UiRect & viewport, const Matrix4 & mvp,
  const DatasetAnnotations & labels);
void DrawDetectionLabels(ImDrawList & draw, const UiRect & viewport, float scale, const Matrix4 & mvp,
  const DetectionOverlay & objects);
}  // namespace lidar_viewer::rendering
