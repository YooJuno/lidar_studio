#pragma once

#include "lidar_viewer/mapping.hpp"

#include <imgui.h>

#include <cstdint>
#include <utility>

namespace lidar_viewer::mapping { struct OccupancyGrid; }
namespace lidar_viewer::traversability { enum class Status; struct Result; }

namespace lidar_viewer::mapping_ui
{
struct MapView
{
  Vec3 center{};
  float fitted_width{1}, fitted_height{1}, zoom{1}, yaw{.45f-kPi}, pitch{.95f}, top_yaw{};
  bool top{false};
  Vec3 east{1,0,0}, north{0,1,0}, vertical{0,0,1};

  std::pair<Vec3, Vec3> Axes() const;
  void SetVertical(const Vec3 & up);
  void Fit(const std::vector<Vec3> & map);
  void Zoom(float steps);
};

void Trace(const char * name);
ImVec4 MethodColor(mapping::Method method);
ImVec4 AnchorColor();
ImVec4 RevisitColor();
ImVec4 RouteColor(traversability::Status status);
float Dot(const Vec3 & a, const Vec3 & b);

void FitGrid(MapView & view, const mapping::OccupancyGrid & grid);
void DrawGrid(MapView & view, std::uintptr_t texture, float scale);
void DrawGridLegend(float scale);
bool DrawMap(MapView & view, const mapping::MethodResult & selected, const mapping::MethodResult & original,
  const std::vector<mapping::MethodResult> & comparisons, const std::vector<Vec3> & points, bool compare,
  int anchor, int revisit, int & inspect, float scale, const traversability::Result * route = nullptr,
  const mapping::ScanOverlay * scan_overlay = nullptr);
void FitPair(MapView & view, const mapping::LoopPreview & preview);
void DrawPair(MapView & view, const mapping::LoopPreview & preview, float scale);
}  // namespace lidar_viewer::mapping_ui
