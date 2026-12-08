#include "mapping_canvas.hpp"

#include "lidar_viewer/camera_2d.hpp"
#include "lidar_viewer/occupancy_grid.hpp"
#include "lidar_viewer/traversability.hpp"
#include "lidar_viewer/ui_theme.hpp"
#include "../camera.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <iostream>

namespace lidar_viewer::mapping_ui
{
namespace m = mapping;
namespace t = traversability;

void Trace(const char * name)
{
  if (!std::getenv("LIDAR_VIEWER_UI_TRACE") || ImGui::GetFrameCount() % 2 || !ImGui::IsItemVisible()) return;
  const auto a = ImGui::GetItemRectMin(), b = ImGui::GetItemRectMax();
  std::cout << "UI mapping_" << name << ' ' << a.x << ' ' << a.y << ' ' << b.x << ' ' << b.y << std::endl;
}

ImVec4 MethodColor(m::Method method)
{
  const auto & palette = ui::LabelColors();
  if (method==m::Method::ContinuousIcp) return ui::Tone({.71f,.89f,.43f,1},{.32f,.49f,.09f,1});
  if (method==m::Method::KinematicIcp) return ui::Tone({.92f,.89f,.56f,1},{.58f,.47f,.08f,1});
  return palette[static_cast<std::size_t>(method)];
}

ImVec4 AnchorColor() {return ui::Tone({.33f,.82f,.97f,1}, {.01f,.38f,.60f,1});}
ImVec4 RevisitColor() {return ui::Tone({1,.70f,.33f,1}, {.67f,.26f,.02f,1});}

ImVec4 RouteColor(t::Status status)
{
  if (status == t::Status::Clear) return ui::SuccessColor();
  if (status == t::Status::Unknown) return ui::Tone({.69f,.72f,.79f,1}, {.39f,.44f,.51f,1});
  return ui::ErrorColor();
}

float Dot(const Vec3 & a, const Vec3 & b) {return a.x*b.x + a.y*b.y + a.z*b.z;}

std::pair<Vec3, Vec3> MapView::Axes() const
{
  const auto [right,up] = top ? std::make_pair(Vec3{std::cos(top_yaw),std::sin(top_yaw),0},TopViewUp(top_yaw))
    : viewer::OrbitAxes(yaw,pitch);
  const auto to_map = [&](const Vec3 & axis) {return east*axis.x+north*axis.y+vertical*axis.z;};
  return {to_map(right),to_map(up)};
}

void MapView::SetVertical(const Vec3 & up)
{
  vertical = up;
  const auto reference = std::abs(up.x) < .9f ? Vec3{1,0,0} : Vec3{0,1,0};
  east = reference - up*Dot(up, reference);
  east = east*(1.f/std::sqrt(Dot(east,east)));
  north = viewer::Cross(up,east);
}

void MapView::Fit(const std::vector<Vec3> & map)
{
  if (map.empty()) return;
  const auto [right, up] = Axes();
  float min_x = Dot(map.front(), right), max_x = min_x;
  float min_y = Dot(map.front(), up), max_y = min_y;
  Vec3 minimum = map.front(), maximum = map.front();
  for (const auto & p : map) {
    const float x = Dot(p, right), y = Dot(p, up);
    min_x = std::min(min_x, x); max_x = std::max(max_x, x);
    min_y = std::min(min_y, y); max_y = std::max(max_y, y);
    minimum = {std::min(minimum.x, p.x), std::min(minimum.y, p.y), std::min(minimum.z, p.z)};
    maximum = {std::max(maximum.x, p.x), std::max(maximum.y, p.y), std::max(maximum.z, p.z)};
  }
  center = (minimum + maximum) * .5f;
  center = center + right*((min_x + max_x)*.5f - Dot(center, right)) + up*((min_y + max_y)*.5f - Dot(center, up));
  fitted_width = std::max(1.f, max_x - min_x);
  fitted_height = std::max(1.f, max_y - min_y);
  zoom = 1;
}

void MapView::Zoom(float steps)
{
  zoom = std::clamp(zoom * std::pow(1.f/.9f, steps), .15f, 60.f);
}

namespace
{
constexpr std::size_t kPreviewPoints = 16000;

struct Projection
{
  ImVec2 min, max;
  Vec3 center, right, up;
  float pixels;

  ImVec2 Point(const Vec3 & point) const
  {
    const auto local = point - center;
    return {(min.x + max.x)*.5f + Dot(local, right)*pixels,
      (min.y + max.y)*.5f - Dot(local, up)*pixels};
  }
};

bool Navigate(MapView & view, float pixels)
{
  const auto & input = ImGui::GetIO();
  const bool zooming = ImGui::IsItemHovered() && input.MouseWheel != 0;
  if (zooming) view.Zoom(input.MouseWheel);
  if (!ImGui::IsItemActive() || (input.MouseDelta.x == 0 && input.MouseDelta.y == 0)) return zooming;
  const auto orbit_button = view.top ? ImGuiMouseButton_Right : ImGuiMouseButton_Left;
  const auto pan_button = view.top ? ImGuiMouseButton_Left : ImGuiMouseButton_Right;
  if (ImGui::IsMouseDragging(orbit_button)) {
    if (view.top) view.top_yaw = RotateTopView(view.top_yaw,input.MouseDelta.x*viewer::kOrbitSensitivity);
    else viewer::OrbitCamera(view.yaw,view.pitch,input.MouseDelta.x,input.MouseDelta.y);
    return true;
  }
  if (ImGui::IsMouseDragging(pan_button)) {
    const auto [right,up] = view.Axes();
    view.center = viewer::PanCamera(view.center,right,up,input.MouseDelta.x,input.MouseDelta.y,1.f/pixels);
    return true;
  }
  return zooming;
}

void DrawPoints(ImDrawList & draw, const Projection & projection, const std::vector<Vec3> & points,
  ImU32 color, float size)
{
  const auto step = std::max<std::size_t>(1, (points.size() + kPreviewPoints - 1) / kPreviewPoints);
  for (std::size_t i = 0; i < points.size(); i += step) {
    const auto p = projection.Point(points[i]);
    if (p.x >= projection.min.x && p.x < projection.max.x && p.y >= projection.min.y && p.y < projection.max.y) {
      draw.AddRectFilled(p, {p.x + size, p.y + size}, color);
    }
  }
}

void DrawRoute(ImDrawList & draw, const Projection & projection, const t::Result & route, int inspect, float scale)
{
  const t::Sample * current = nullptr;
  for (const auto & sample : route.samples) {
    if (!sample.body) continue;
    draw.AddCircleFilled(projection.Point(sample.center), 3.3f*scale, ImGui::GetColorU32(RouteColor(sample.status)), 12);
    if (sample.frame+1 == static_cast<std::size_t>(inspect)) current = &sample;
  }
  if (!current) return;
  const auto tint = RouteColor(current->status);
  const auto color = ImGui::GetColorU32(tint);
  const auto & box = *current->body;
  for (unsigned i = 0; i < box.size(); ++i) {
    for (unsigned edge : {1u,2u,4u}) {
      if ((i&edge) == 0) draw.AddLine(projection.Point(box[i]), projection.Point(box[i|edge]), color, 2*scale);
    }
  }
  const auto front = (box[1]+box[3])*.5f;
  draw.AddLine(projection.Point(current->center), projection.Point(front), color, 2*scale);
  if (current->collision) {
    const auto p = projection.Point(*current->collision);
    draw.AddCircle(p, 8*scale, color, 16, 2*scale);
    draw.AddCircleFilled(p, 2*scale, color, 12);
  }
}

void DrawScanOverlay(ImDrawList & draw, const Projection & projection, const m::ScanOverlay & scan, float scale)
{
  const auto cyan = ImGui::GetColorU32(ui::Tone({.35f,.88f,1,.95f}, {.05f,.43f,.57f,.95f}));
  DrawPoints(draw, projection, scan.points, cyan, 2.f*scale);
  const auto p = projection.Point(scan.origin);
  const auto & palette = ui::LabelColors();
  for (std::size_t axis = 0; axis < scan.axis_ends.size(); ++axis) {
    draw.AddLine(p, projection.Point(scan.axis_ends[axis]), ImGui::GetColorU32(palette[axis]), 2.2f*scale);
  }
  draw.AddCircleFilled(p, 3.5f*scale, cyan, 12);
  draw.AddText({p.x+8*scale,p.y-16*scale}, cyan, "LiDAR");
}
}  // namespace

void FitGrid(MapView & view, const m::OccupancyGrid & grid)
{
  view.fitted_width = grid.width*grid.resolution_m;
  view.fitted_height = grid.height*grid.resolution_m;
  view.center = {view.fitted_width*.5f, view.fitted_height*.5f, 0};
  view.zoom = 1;
  view.top_yaw = 0;
}

void DrawGrid(MapView & view, std::uintptr_t texture, float scale)
{
  const auto available = ImGui::GetContentRegionAvail();
  const ImVec2 size{std::max(1.f, available.x), std::max(180*scale, available.y-4*scale)};
  ImGui::InvisibleButton("##Occupancy grid", size, ImGuiButtonFlags_MouseButtonLeft | ImGuiButtonFlags_MouseButtonRight);
  Trace("grid_canvas");
  const auto min = ImGui::GetItemRectMin(), max = ImGui::GetItemRectMax();
  const float fit = .92f*std::min(size.x/view.fitted_width, size.y/view.fitted_height);
  Navigate(view, fit*view.zoom);
  const auto [right,up] = view.Axes();
  const Projection projection{min, max, view.center, right, up, fit*view.zoom};
  auto * draw = ImGui::GetWindowDrawList();
  draw->AddRectFilled(min,max,ImGui::GetColorU32(ui::CanvasBackground()),5*scale);
  draw->PushClipRect(min,max,true);
  draw->AddImageQuad(static_cast<ImTextureID>(texture),projection.Point({0,view.fitted_height,0}),
    projection.Point({view.fitted_width,view.fitted_height,0}),projection.Point({view.fitted_width,0,0}),
    projection.Point({0,0,0}));
  draw->PopClipRect();
  draw->AddRect(min,max,ImGui::GetColorU32(ImGuiCol_Border),5*scale);
}

void DrawGridLegend(float scale)
{
  const auto item = [scale](m::Occupancy cell, const char * label) {
    const float size = 11*scale;
    const auto start = ImGui::GetCursorScreenPos();
    const float offset = (ImGui::GetTextLineHeight()-size)*.5f;
    const ImVec2 a{start.x,start.y+offset}, b{a.x+size,a.y+size};
    const auto pixel = static_cast<int>(cell);
    auto * draw = ImGui::GetWindowDrawList();
    draw->AddRectFilled(a,b,IM_COL32(pixel,pixel,pixel,255),2*scale);
    draw->AddRect(a,b,ImGui::GetColorU32(ImGuiCol_Border),2*scale);
    ImGui::Dummy({size,ImGui::GetTextLineHeight()});
    ImGui::SameLine(0,5*scale);
    ImGui::TextUnformatted(label);
  };
  item(m::Occupancy::Free,"Free");
  ImGui::SameLine(0,14*scale);
  item(m::Occupancy::Occupied,"Occupied");
  ImGui::SameLine(0,14*scale);
  item(m::Occupancy::Unknown,"Unknown");
}

bool DrawMap(MapView & view, const m::MethodResult & selected, const m::MethodResult & original,
  const std::vector<m::MethodResult> & comparisons, const std::vector<Vec3> & points, bool compare,
  int anchor, int revisit, int & inspect, float scale, const t::Result * route,
  const m::ScanOverlay * scan_overlay)
{
  const auto available = ImGui::GetContentRegionAvail();
  const ImVec2 size{std::max(1.f, available.x), std::clamp(available.y - (route ? 100 : 72)*scale, 185*scale, 560*scale)};
  const bool pressed = ImGui::InvisibleButton("##Mapping preview", size,
    ImGuiButtonFlags_MouseButtonLeft | ImGuiButtonFlags_MouseButtonRight);
  Trace("canvas");
  const auto a = ImGui::GetItemRectMin(), b = ImGui::GetItemRectMax();
  const float fit = .86f * std::min(size.x / view.fitted_width, size.y / view.fitted_height);
  const bool navigated = Navigate(view,fit*view.zoom);
  const auto [right, up] = view.Axes();
  const Projection projection{a, b, view.center, right, up, fit * view.zoom};
  auto * draw = ImGui::GetWindowDrawList();
  draw->AddRectFilled(a, b, ImGui::GetColorU32(ui::CanvasBackground()), 5*scale);
  draw->PushClipRect(a, b, true);
  const auto point_color = ImGui::GetColorU32(ui::Tone({.61f,.70f,.79f,.6f}, {.15f,.29f,.39f,.56f}));
  DrawPoints(*draw, projection, points, point_color, 1.3f*scale);

  const auto drag = ImGui::GetMouseDragDelta();
  if (pressed && ImGui::IsMouseReleased(ImGuiMouseButton_Left) && drag.x == 0 && drag.y == 0) {
    const auto mouse = ImGui::GetMousePos();
    float nearest = 12*scale * 12*scale;
    const auto candidate = [&](const Vec3 & position, std::size_t frame) {
      const auto point = projection.Point(position);
      const float dx = mouse.x - point.x, dy = mouse.y - point.y;
      if (dx*dx + dy*dy < nearest) {
        nearest = dx*dx + dy*dy;
        inspect = static_cast<int>(frame+1);
      }
    };
    if (route) {
      for (const auto & sample : route->samples) if (sample.body) candidate(sample.center, sample.frame);
    } else {
      for (const auto & scan : selected.scans) if (scan.pose) candidate(scan.pose->position, scan.frame);
    }
  }

  const auto path = [&](const m::MethodResult & result, ImU32 color, float thickness) {
    std::optional<ImVec2> last;
    for (const auto & scan : result.scans) {
      if (!scan.pose) {
        last.reset();
        continue;
      }
      const auto point = projection.Point(scan.pose->position);
      if (last) draw->AddLine(*last, point, color, thickness);
      last = point;
    }
  };
  if (compare) {
    for (const auto & method : comparisons) {
      if (method.method != selected.method) path(method, ImGui::GetColorU32(MethodColor(method.method)), 1.4f*scale);
    }
  }
  if (selected.loop_corrected && !route) {
    path(original, ImGui::GetColorU32(ui::Tone({.70f,.74f,.80f,.72f}, {.24f,.30f,.37f,.72f})), 1.7f*scale);
  }
  if (route) {
    DrawRoute(*draw, projection, *route, inspect, scale);
  } else {
    path(selected, ImGui::GetColorU32(MethodColor(selected.method)), 2.6f*scale);
    for (const auto & scan : selected.scans) {
      const int number = static_cast<int>(scan.frame + 1);
      if (!scan.pose || (number != inspect && number != anchor && number != revisit)) continue;
      const auto point = projection.Point(scan.pose->position);
      const auto marker_color = number == anchor ? AnchorColor() : number == revisit ? RevisitColor() :
        ui::Tone({1,1,1,1}, {.18f,.22f,.28f,1});
      const auto marker = ImGui::GetColorU32(marker_color);
      draw->AddCircle(point, 5*scale, marker, 12, 1.4f*scale);
      if (number == anchor || number == revisit) {
        draw->AddText({point.x + 8*scale, point.y - 11*scale}, marker, number == anchor ? "A" : "B");
      }
    }
  }
  if (scan_overlay) DrawScanOverlay(*draw, projection, *scan_overlay, scale);
  draw->PopClipRect();
  draw->AddRect(a, b, ImGui::GetColorU32(ImGuiCol_Border), 5*scale);
  return navigated;
}

void FitPair(MapView & view, const m::LoopPreview & preview)
{
  std::vector<Vec3> bounds;
  bounds.reserve(preview.anchor.size() + preview.original_revisit.size() + preview.aligned_revisit.size());
  for (const auto * cloud : {&preview.anchor, &preview.original_revisit, &preview.aligned_revisit}) {
    bounds.insert(bounds.end(), cloud->begin(), cloud->end());
  }
  view.Fit(bounds);
}

void DrawPair(MapView & view, const m::LoopPreview & preview, float scale)
{
  const auto available = ImGui::GetContentRegionAvail();
  const ImVec2 size{std::max(1.f, available.x), std::clamp(available.y, 175*scale, 560*scale)};
  ImGui::InvisibleButton("##Loop comparison", size, ImGuiButtonFlags_MouseButtonLeft | ImGuiButtonFlags_MouseButtonRight);
  Trace("pair");
  const auto min = ImGui::GetItemRectMin(), max = ImGui::GetItemRectMax();
  const float middle = (min.x + max.x)*.5f;
  const float header = 2*ImGui::GetTextLineHeightWithSpacing() + 14*scale;
  const float fit = .90f * std::min(size.x*.5f / view.fitted_width, (size.y - header) / view.fitted_height);
  Navigate(view,fit*view.zoom);
  const auto updated_axes = view.Axes();
  auto * draw = ImGui::GetWindowDrawList();
  auto anchor_color = AnchorColor(), revisit_color = RevisitColor();
  anchor_color.w = .82f;
  revisit_color.w = .74f;
  const auto anchor_fill = ImGui::GetColorU32(anchor_color), revisit_fill = ImGui::GetColorU32(revisit_color);
  const auto panel = [&](float x0, float x1, const char * title, const std::vector<Vec3> & revisit,
    const m::MatchQuality & quality) {
    const ImVec2 a{x0, min.y}, b{x1, max.y};
    draw->AddRectFilled(a, b, ImGui::GetColorU32(ui::CanvasBackground()), 5*scale);
    const Projection projection{{a.x, a.y + header}, b, view.center,
      updated_axes.first, updated_axes.second, fit * view.zoom};
    draw->PushClipRect(projection.min, projection.max, true);
    DrawPoints(*draw, projection, preview.anchor, anchor_fill, 1.6f*scale);
    DrawPoints(*draw, projection, revisit, revisit_fill, 1.6f*scale);
    draw->PopClipRect();
    draw->PushClipRect(a, b, true);
    const ImVec2 title_point{a.x + 10*scale, a.y + 8*scale};
    draw->AddText(title_point, ImGui::GetColorU32(ImGuiCol_Text), title);
    char metrics[80];
    if (quality.inlier_rmse_m) {
      std::snprintf(metrics, sizeof(metrics), "Overlap %.0f%% | RMSE %.2f m", 100.f*quality.overlap, *quality.inlier_rmse_m);
    } else {
      std::snprintf(metrics, sizeof(metrics), "Overlap %.0f%% | RMSE --", 100.f*quality.overlap);
    }
    draw->AddText({title_point.x, title_point.y + ImGui::GetTextLineHeightWithSpacing()},
      ImGui::GetColorU32(ImGuiCol_TextDisabled), metrics);
    draw->PopClipRect();
    draw->AddRect(a, b, ImGui::GetColorU32(ImGuiCol_Border), 5*scale);
  };
  panel(min.x, middle - 3*scale, "Before", preview.original_revisit, preview.before);
  panel(middle + 3*scale, max.x, "GICP preview", preview.aligned_revisit, preview.after);
}
}  // namespace lidar_viewer::mapping_ui
