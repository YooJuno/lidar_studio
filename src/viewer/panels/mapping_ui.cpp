#include "lidar_viewer/mapping_ui.hpp"

#include "lidar_viewer/background_worker.hpp"
#include "lidar_viewer/file_dialog.hpp"
#include "lidar_viewer/lio_mapping.hpp"
#include "lidar_viewer/occupancy_grid.hpp"
#include "lidar_viewer/platform.hpp"
#include "lidar_viewer/traversability.hpp"
#include "lidar_viewer/ui_icons.hpp"
#include "lidar_viewer/ui_theme.hpp"
#include "../frame_processing.hpp"

#include <GL/glew.h>
#include <GLFW/glfw3.h>
#include <imgui.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <functional>
#include <iostream>
#include <limits>
#include <utility>

namespace lidar_viewer
{
namespace
{
namespace m = mapping;
namespace t = traversability;
constexpr std::size_t kPreviewPoints = 16000;
constexpr float kDefaultGridResolutionM = .10f;
enum class ResultView {Map, Grid, Route, Elevation};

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

float Dot(const Vec3 & a, const Vec3 & b) {return a.x*b.x + a.y*b.y + a.z*b.z;}

Vec3 Cross(const Vec3 & a, const Vec3 & b)
{
  return {a.y*b.z-a.z*b.y, a.z*b.x-a.x*b.z, a.x*b.y-a.y*b.x};
}

struct MapView
{
  Vec3 center{};
  float fitted_width{1}, fitted_height{1}, zoom{1}, yaw{-.45f}, pitch{.95f};
  bool top{false};
  Vec3 east{1,0,0}, north{0,1,0}, vertical{0,0,1};

  std::pair<Vec3, Vec3> Axes() const
  {
    if (top) return {east, north};
    return {east*std::cos(yaw) + north*std::sin(yaw),
      (north*std::cos(yaw) - east*std::sin(yaw))*std::sin(pitch) + vertical*std::cos(pitch)};
  }

  void SetVertical(const Vec3 & up)
  {
    vertical = up;
    const auto reference = std::abs(up.x) < .9f ? Vec3{1,0,0} : Vec3{0,1,0};
    east = reference - up*Dot(up, reference);
    east = east*(1.f/std::sqrt(Dot(east,east)));
    north = Cross(up,east);
  }

  void Fit(const std::vector<Vec3> & map)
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
};

struct Summary
{
  std::size_t accepted{}, rejected{};
  std::optional<double> p95_ms;
  std::optional<std::size_t> tracking_lost;
};

Summary Summarize(const m::MethodResult & method)
{
  Summary result;
  std::vector<double> times;
  for (const auto & scan : method.scans) {
    if (scan.pose) ++result.accepted;
    else ++result.rejected;
    if (scan.registration_ms) times.push_back(*scan.registration_ms);
    if (scan.status==m::Status::OdometryLost && !result.tracking_lost) result.tracking_lost=scan.frame+1;
  }
  if (!times.empty()) {
    const auto percentile = times.begin() + (times.size() * 95 + 99) / 100 - 1;
    std::nth_element(times.begin(), percentile, times.end());
    result.p95_ms = *percentile;
  }
  return result;
}

struct Recording
{
  std::vector<FrameHandle> frames;
  std::size_t first{};
  MappingInput input;
  m::Options options;
  MappingGroundSettings ground;
};

bool SameRecording(const MappingInput & a, const MappingInput & b)
{
  return a.revision == b.revision && a.first_index == b.first_index && a.scan_count == b.scan_count;
}

void ShowRecordingName(const MappingInput & input)
{
  ImGui::TextWrapped("%s",input.name.empty() ? "Point cloud recording" : input.name.c_str());
  if (!input.path.empty()) ImGui::SetItemTooltip("%s",input.path.u8string().c_str());
}

struct ScanPlayback
{
  bool playing{false};
  double next_scan{};

  void Advance(const std::vector<m::ScanResult> & scans, int & current, int begin, int end)
  {
    if (!playing || current >= end || ImGui::GetTime() < next_scan) return;
    const auto index = static_cast<std::size_t>(current-begin);
    const auto & a = scans[index].timestamp_ns;
    const auto & b = scans[index+1].timestamp_ns;
    const double interval = a && b ?
      std::clamp((static_cast<double>(*b)-static_cast<double>(*a))*1e-9, .02, 1.) : .1;
    next_scan = ImGui::GetTime()+interval;
    ++current;
    if (current == end) playing = false;
  }

  void DrawButton(int & current, int begin, int end, const char * play_trace, const char * pause_trace)
  {
    ImGui::BeginDisabled(begin == end);
    if (ImGui::Button(playing ? "Pause" : "Play")) {
      playing = !playing;
      if (playing && current == end) current = begin;
      next_scan = ImGui::GetTime()+.1;
    }
    Trace(playing ? pause_trace : play_trace);
    ImGui::EndDisabled();
  }
};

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

void Zoom(MapView & view, float steps)
{
  view.zoom = std::clamp(view.zoom * std::pow(1.16f, steps), .15f, 60.f);
}

void Navigate(MapView & view, float pixels, const Vec3 & right, const Vec3 & up, bool left_pan = false)
{
  const auto & input = ImGui::GetIO();
  if (ImGui::IsItemHovered() && input.MouseWheel) Zoom(view,input.MouseWheel);
  if (!view.top && ImGui::IsItemActive() && ImGui::IsMouseDragging(ImGuiMouseButton_Left)) {
    view.yaw += .009f * input.MouseDelta.x;
    view.pitch = std::clamp(view.pitch + .007f * input.MouseDelta.y, .08f, kPi * .5f);
  }
  if (ImGui::IsItemActive() && (ImGui::IsMouseDragging(ImGuiMouseButton_Right) ||
    (left_pan && ImGui::IsMouseDragging(ImGuiMouseButton_Left)))) {
    view.center = view.center - right * (input.MouseDelta.x / pixels) + up * (input.MouseDelta.y / pixels);
  }
}

void FitGrid(MapView & view, const m::OccupancyGrid & grid)
{
  view.fitted_width = grid.width*grid.resolution_m;
  view.fitted_height = grid.height*grid.resolution_m;
  view.center = {view.fitted_width*.5f, view.fitted_height*.5f, 0};
  view.zoom = 1;
}

void DrawGrid(MapView & view, GLuint texture, float scale)
{
  const auto available = ImGui::GetContentRegionAvail();
  const ImVec2 size{std::max(1.f, available.x), std::max(180*scale, available.y-4*scale)};
  ImGui::InvisibleButton("##Occupancy grid", size, ImGuiButtonFlags_MouseButtonLeft | ImGuiButtonFlags_MouseButtonRight);
  Trace("grid_canvas");
  const auto min = ImGui::GetItemRectMin(), max = ImGui::GetItemRectMax();
  const auto [right, up] = view.Axes();
  const float fit = .92f*std::min(size.x/view.fitted_width, size.y/view.fitted_height);
  Navigate(view, fit*view.zoom, right, up, true);
  const Projection projection{min, max, view.center, right, up, fit*view.zoom};
  auto * draw = ImGui::GetWindowDrawList();
  draw->AddRectFilled(min,max,ImGui::GetColorU32(ui::CanvasBackground()),5*scale);
  draw->PushClipRect(min,max,true);
  draw->AddImage(static_cast<ImTextureID>(texture), projection.Point({0,view.fitted_height,0}),
    projection.Point({view.fitted_width,0,0}));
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

ImVec4 RouteColor(t::Status status)
{
  if (status == t::Status::Clear) return ui::SuccessColor();
  if (status == t::Status::Unknown) return ui::Tone({.69f,.72f,.79f,1}, {.39f,.44f,.51f,1});
  return ui::ErrorColor();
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

void DrawMap(MapView & view, const m::MethodResult & selected, const m::MethodResult & original,
  const std::vector<m::MethodResult> & comparisons, const std::vector<Vec3> & points, bool compare,
  int anchor, int revisit, int & inspect, float scale, const t::Result * route = nullptr,
  const m::ScanOverlay * scan_overlay = nullptr)
{
  const auto available = ImGui::GetContentRegionAvail();
  const ImVec2 size{std::max(1.f, available.x), std::clamp(available.y - (route ? 100 : 72)*scale, 185*scale, 560*scale)};
  const bool pressed = ImGui::InvisibleButton("##Mapping preview", size,
    ImGuiButtonFlags_MouseButtonLeft | ImGuiButtonFlags_MouseButtonRight);
  Trace("canvas");
  const auto a = ImGui::GetItemRectMin(), b = ImGui::GetItemRectMax();
  const auto axes = view.Axes();
  const float fit = .86f * std::min(size.x / view.fitted_width, size.y / view.fitted_height);
  Navigate(view, fit * view.zoom, axes.first, axes.second);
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
  const auto axes = view.Axes();
  Navigate(view, fit * view.zoom, axes.first, axes.second);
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
}  // namespace

struct MappingWorkspace::Impl
{
  struct AppliedLoop
  {
    m::MethodResult result;
    int anchor, revisit;
  };

  struct PlaybackScan
  {
    std::weak_ptr<const m::MethodResult> map;
    std::size_t frame{};
    std::future<m::ScanOverlay> loading;
    std::optional<m::ScanOverlay> overlay;
    std::string error;
  };

  struct GridBuild
  {
    m::GridOptions options;
    m::OccupancyGrid map;
  };

  m::Options settings;
  std::array<bool, m::kMethods.size()> methods{true, true, true};
  bool kiss_on{false}, lio_on{false}, elevator_on{false}, rko_on{false};
  bool loam_on{false}, continuous_on{false}, kinematic_on{false};
  m::WheelInput wheel;
  FileDialog wheel_picker;
  const fs::path lio_worker=m::FindLioWorker();
  const fs::path rko_worker=m::FindLioWorker(m::Method::RkoLio);
  MappingInput input;
  int first{1}, last{1};
  int inspect{1}, anchor{1}, revisit{2};
  bool compare{true}, show_corrected{true}, seed_at_anchor{false}, show_pair{false};
  std::array<float, 3> seed_shift{};
  float seed_yaw{};
  std::size_t selected{}, job_total{};
  MapView view;
  MapView pair_view;
  MapView route_view;
  MapView grid_view;
  float grid_resolution_m{kDefaultGridResolutionM};
  bool grid_local_ground{false}, grid_robot_footprint{true};
  GLuint grid_texture{};
  std::shared_ptr<const m::OccupancyGrid> grid;
  m::GridOptions built_grid_options;
  std::future<std::optional<GridBuild>> grid_job;
  fs::path saved_grid_folder;
  bool saving_grid{false};
  double grid_folder_copied_at{-10.};
  t::Robot robot;
  float route_mount_m{};
  ResultView result_view{ResultView::Map};
  bool select_map_tab{false};
  bool show_lidar{false};
  ScanPlayback route_playback, lidar_playback;
  PlaybackScan playback_scan;
  std::array<std::size_t, 3> route_counts{};
  std::shared_ptr<const m::MethodResult> route_source;
  std::optional<t::Result> route_result;
  std::future<std::optional<t::Result>> route_job;
  std::vector<Summary> stats;
  std::shared_ptr<const Recording> recording, pending_recording;
  std::shared_ptr<const m::Result> result;
  std::vector<std::shared_ptr<const AppliedLoop>> corrections;
  std::shared_ptr<const m::LoopPreview> preview;
  std::shared_ptr<m::Progress> progress;
  std::future<m::Result> run;
  std::future<std::optional<m::LoopPreview>> preview_job;
  std::future<std::optional<m::MethodResult>> apply_job;
  std::future<fs::path> export_job;
  FileDialog picker;
  std::shared_ptr<const m::MethodResult> pending_export;
  std::optional<m::ObstacleLayer> pending_obstacle_export;
  m::ObstacleLayer obstacle_layer;
  bool show_obstacles{false};
  const m::MethodResult * obstacle_source{nullptr};
  std::vector<Vec3> obstacle_points;
  fs::path export_parent;
  std::string error, message;
  BackgroundWorker worker;
  std::unique_ptr<BackgroundWorker> scan_reader;

  Impl() {pair_view.top = route_view.top = grid_view.top = true;}
  ~Impl()
  {
    if (progress) progress->cancel.store(true);
    if (grid_texture && glfwGetCurrentContext()) glDeleteTextures(1,&grid_texture);
  }

  bool Processing() const
  {
    return run.valid() || preview_job.valid() || apply_job.valid() || route_job.valid() || grid_job.valid();
  }
  bool Busy() const {return Processing() || export_job.valid() || picker.Active();}

  const m::MethodResult & Original() const {return result->methods[selected];}
  const std::shared_ptr<const AppliedLoop> & Correction() const {return corrections[selected];}
  const m::MethodResult & Displayed() const {return Correction() && show_corrected ? Correction()->result : Original();}

  bool MatchesPlaybackScan(const m::ScanResult & scan) const
  {
    return playback_scan.map.lock().get() == &Displayed() && playback_scan.frame == scan.frame;
  }

  std::shared_ptr<const m::MethodResult> ShareDisplayed() const
  {
    const auto & map = Displayed();
    if (map.loop_corrected) return {Correction(), &map};
    return {result, &map};
  }

  void ClearRoute()
  {
    route_result.reset();
    route_source.reset();
    route_playback.playing = false;
  }

  const PlaybackScan * CurrentPlaybackScan(const m::ScanResult & scan)
  {
    using namespace std::chrono_literals;
    if (playback_scan.loading.valid() && playback_scan.loading.wait_for(0s) == std::future_status::ready) {
      try {playback_scan.overlay = playback_scan.loading.get();}
      catch (const std::exception & e) {playback_scan.error = e.what();}
    }
    if (!scan.pose) return nullptr;
    if (MatchesPlaybackScan(scan)) return &playback_scan;
    if (playback_scan.loading.valid()) return nullptr;
    if (!scan_reader) scan_reader = std::make_unique<BackgroundWorker>();
    playback_scan = {};
    playback_scan.map = ShareDisplayed();
    playback_scan.frame = scan.frame;
    playback_scan.loading = scan_reader->Submit([input = recording, frame = scan.frame, pose = *scan.pose] {
      return m::LoadScanOverlay(input->frames.at(frame - input->first), input->options, pose);
    });
    return &playback_scan;
  }

  void FitRoute()
  {
    std::vector<Vec3> bounds;
    if (route_result) {
      for (const auto & sample : route_result->samples) {
        if (!sample.body) continue;
        const auto padding = (route_view.east+route_view.north)*4.f;
        bounds.push_back(sample.center-padding);
        bounds.push_back(sample.center+padding);
        bounds.insert(bounds.end(), sample.body->begin(), sample.body->end());
      }
    }
    route_view.Fit(bounds.empty() ? Displayed().map : bounds);
  }

  const std::vector<Vec3> & VisibleMap()
  {
    const auto & displayed = Displayed();
    if (!show_obstacles) return displayed.map;
    if (obstacle_source != &displayed) {
      obstacle_points.clear();
      for (const auto & point : displayed.map) {
        if (obstacle_layer.Contains(point)) obstacle_points.push_back(point);
      }
      obstacle_source = &displayed;
    }
    return obstacle_points;
  }

  void ClearPreview()
  {
    preview.reset();
    show_pair = false;
  }

  void Select(std::size_t index)
  {
    selected = index;
    const auto & ground=recording->ground;
    obstacle_layer.up=Original().gravity_up.value_or(frame_processing::SensorUp(
      {ground.alignment,ground.imu_mount,0,ground.imu_enabled},result->origin_imu));
    route_view.SetVertical(obstacle_layer.up);
    view.SetVertical(Original().gravity_up.value_or(Vec3{0,0,1}));
    obstacle_source=nullptr;
    ClearPreview();
    ClearRoute();
    grid.reset();
    lidar_playback.playing = false;
    const auto & scans = Original().scans;
    const auto first_pose = std::find_if(scans.begin(), scans.end(), [](const auto & scan) {return scan.pose.has_value();});
    const auto last_pose = std::find_if(scans.rbegin(), scans.rend(), [](const auto & scan) {return scan.pose.has_value();});
    if (first_pose != scans.end() && last_pose != scans.rend()) {
      anchor = static_cast<int>(first_pose->frame + 1);
      revisit = static_cast<int>(last_pose->frame + 1);
      inspect = revisit;
    } else if (!scans.empty()) {
      inspect = static_cast<int>(scans.front().frame + 1);
    }
    if (Correction()) {
      anchor = Correction()->anchor;
      revisit = Correction()->revisit;
      inspect = revisit;
    }
    view.Fit(Displayed().map);
    route_view.Fit(Displayed().map);
  }

  void SetInput(const MappingInput & latest)
  {
    if (SameRecording(input,latest)) {
      input.viewer_scan = latest.viewer_scan;
      return;
    }
    input = latest;
    kiss_on=lio_on=elevator_on=rko_on=loam_on=continuous_on=kinematic_on=false;
    wheel_picker.Cancel();
    wheel={};
    if (std::none_of(methods.begin(),methods.end(),[](bool on) {return on;})) methods[1]=true;
    first = 1;
    last = static_cast<int>(std::clamp<std::size_t>(input.scan_count,1,120));
    result_view = ResultView::Map;
    select_map_tab = true;
  }

  void Start(const std::vector<FrameHandle> & frames, const MappingGroundSettings & ground)
  {
    auto job = std::make_shared<Recording>();
    const auto begin = input.first_index+static_cast<std::size_t>(first-1);
    const auto end = input.first_index+static_cast<std::size_t>(last);
    job->frames.assign(frames.begin()+begin,frames.begin()+end);
    job->first = static_cast<std::size_t>(first-1);
    job->input = input;
    job->options = settings;
    job->ground = ground;
    std::vector<m::Method> chosen;
    for (std::size_t i = 0; i < methods.size(); ++i) if (methods[i]) chosen.push_back(m::kMethods[i]);
    if (kiss_on && m::HasKissIcp()) chosen.push_back(m::Method::KissIcp);
    m::LioInput lio;
    lio.wheel=wheel;
    const auto & first_scan=frames.at(input.first_index);
    if (loam_on && m::HasLoam() && m::CanUseScanRings(first_scan)) chosen.push_back(m::Method::Loam);
    if (continuous_on && m::CanUseScanTiming(first_scan)) chosen.push_back(m::Method::ContinuousIcp);
    if (kinematic_on && m::HasKissIcp() && !wheel.csv.empty()) chosen.push_back(m::Method::KinematicIcp);
    const bool timed=m::HasLioPointTiming(first_scan);
    if (timed && first_scan.motion_profile==MotionProfile::Mid360Indoor && !lio_worker.empty()) {
      if (lio_on) chosen.push_back(m::Method::Lio);
      if (elevator_on) chosen.push_back(m::Method::ElevatorLio);
    }
    if (timed && !rko_worker.empty() && rko_on) chosen.push_back(m::Method::RkoLio);
    if (std::any_of(chosen.begin(),chosen.end(),m::IsLio)) {
      lio.worker=lio_worker;
      lio.rko_worker=rko_worker;
      lio.before_range=begin-input.first_index;
      lio.scan_paths.reserve(end-input.first_index);
      for (auto i=input.first_index;i<end;++i) lio.scan_paths.push_back(frames[i].path);
    }

    error.clear();
    message.clear();
    pending_recording = job;
    const auto independent=std::count_if(chosen.begin(),chosen.end(),
      [](m::Method method) {return m::IsLio(method) || m::IsNativeOdometry(method);});
    const auto native=std::count_if(chosen.begin(),chosen.end(),m::IsNativeOdometry);
    job_total=job->frames.size()*(independent+(static_cast<std::size_t>(independent)<chosen.size())+native);
    progress = std::make_shared<m::Progress>();
    if (std::getenv("LIDAR_VIEWER_UI_TRACE"))
      std::cout << "Mapping source frames " << begin << ' ' << end-1 << std::endl;
    run = worker.Submit([job, chosen, lio=std::move(lio), progress = progress] {
      return m::RunComparison(job->frames, job->first, job->options, chosen, lio, *progress);
    });
  }

  bool CanPreview() const
  {
    const auto & scans = Original().scans;
    const auto valid = [&](int number) {
      const auto frame = static_cast<std::size_t>(number - 1);
      return frame >= scans.front().frame && frame <= scans.back().frame &&
        scans[frame - scans.front().frame].pose.has_value();
    };
    return !scans.empty() && anchor > 0 && revisit > anchor && valid(anchor) && valid(revisit);
  }

  void StartPreview()
  {
    ClearPreview();
    const m::LoopOptions request{static_cast<std::size_t>(anchor - 1), static_cast<std::size_t>(revisit - 1),
      seed_at_anchor, {seed_shift[0], seed_shift[1], seed_shift[2]}, seed_yaw};
    progress = std::make_shared<m::Progress>();
    error.clear();
    message.clear();
    preview_job = worker.Submit([recording = recording, result = result, selected = selected, request, progress = progress] {
      return m::PreviewLoop(recording->frames, recording->first, recording->options, result->methods[selected], request, *progress);
    });
  }

  void ApplyPreview()
  {
    progress = std::make_shared<m::Progress>();
    job_total = Original().scans.size();
    error.clear();
    message.clear();
    apply_job = worker.Submit([recording = recording, result = result, selected = selected,
      preview = preview, progress = progress] {
      return m::ApplyLoop(
        recording->frames, recording->first, recording->options, result->methods[selected], *preview, *progress);
    });
  }

  void StartRoute()
  {
    ClearRoute();
    route_source = ShareDisplayed();
    progress = std::make_shared<m::Progress>();
    job_total = route_source->scans.size();
    error.clear();
    message.clear();
    route_job = worker.Submit([recording = recording, map = route_source, robot = robot,
      mount = route_mount_m, up = obstacle_layer.up, progress = progress] {
      return t::Analyze(recording->frames, recording->first, *map, robot, mount, up, *progress);
    });
  }

  m::GridOptions GridSettings() const
  {
    m::GridOptions options{obstacle_layer,grid_resolution_m,std::nullopt};
    if (grid_local_ground) {
      options.heights.mount_height_m = route_mount_m;
      options.heights.range = {robot.clearance_m,robot.height_m};
      options.terrain = m::GridTerrainOptions{robot.max_slope_deg,robot.max_step_m,
        grid_robot_footprint ? .5f*std::hypot(robot.length_m,robot.width_m) : 0.f};
    }
    return options;
  }

  bool GridMatchesSettings(const m::GridOptions & current) const
  {
    const auto & heights = built_grid_options.heights;
    return grid && built_grid_options.resolution_m == current.resolution_m &&
      heights.mount_height_m == current.heights.mount_height_m &&
      heights.range.minimum_m == current.heights.range.minimum_m &&
      heights.range.maximum_m == current.heights.range.maximum_m &&
      built_grid_options.terrain == current.terrain;
  }

  void StartGrid(const m::GridOptions & options)
  {
    const auto map = ShareDisplayed();
    progress = std::make_shared<m::Progress>();
    job_total = map->scans.size()*(options.terrain ? 2 : 1);
    error.clear();
    message.clear();
    grid_job = worker.Submit([recording = recording, map, options, progress = progress]() -> std::optional<GridBuild> {
      auto built = m::BuildOccupancyGrid(recording->frames, recording->first, *map, options, *progress);
      if (!built) return std::nullopt;
      return GridBuild{options,std::move(*built)};
    });
  }

  void UpdateGrid(GridBuild outcome)
  {
    grid = std::make_shared<m::OccupancyGrid>(std::move(outcome.map));
    built_grid_options = outcome.options;
    saved_grid_folder.clear();
    FitGrid(grid_view,*grid);
    if (!grid_texture) glGenTextures(1,&grid_texture);
    GLint previous_texture, previous_alignment;
    glGetIntegerv(GL_TEXTURE_BINDING_2D,&previous_texture);
    glGetIntegerv(GL_UNPACK_ALIGNMENT,&previous_alignment);
    glBindTexture(GL_TEXTURE_2D,grid_texture);
    glPixelStorei(GL_UNPACK_ALIGNMENT,1);
    glTexImage2D(GL_TEXTURE_2D,0,GL_R8,grid->width,grid->height,0,GL_RED,GL_UNSIGNED_BYTE,grid->cells.data());
    glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_MIN_FILTER,GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_MAG_FILTER,GL_NEAREST);
    const GLint grayscale[] = {GL_RED,GL_RED,GL_RED,GL_ONE};
    glTexParameteriv(GL_TEXTURE_2D,GL_TEXTURE_SWIZZLE_RGBA,grayscale);
    glPixelStorei(GL_UNPACK_ALIGNMENT,previous_alignment);
    glBindTexture(GL_TEXTURE_2D,static_cast<GLuint>(previous_texture));
  }

  void SaveGrid()
  {
    const auto parent = UserHome()/"Documents/LiDARViewer/maps";
    error.clear();
    message.clear();
    export_job = worker.Submit([map = grid, parent] {
      fs::create_directories(parent);
      return m::ExportOccupancyGrid(*map,parent);
    });
    saving_grid = true;
  }

  void ChooseExportFolder()
  {
    pending_export = ShareDisplayed();
    pending_obstacle_export = show_obstacles && !VisibleMap().empty() ?
      std::optional<m::ObstacleLayer>{obstacle_layer} : std::nullopt;
    error.clear();
    message.clear();
    picker.OpenDirectory(export_parent.empty() ? UserHome() : export_parent);
  }

  void Poll()
  {
    constexpr auto ready = std::future_status::ready;
    constexpr auto now = std::chrono::seconds(0);
    try {
      if (run.valid() && run.wait_for(now) == ready) {
        auto outcome = run.get();
        auto input = std::move(pending_recording);
        const auto count = outcome.methods.empty() ? 0 : outcome.methods.front().scans.size();
        if (count != 0) {
          recording = std::move(input);
          result = std::make_shared<m::Result>(std::move(outcome));
          const auto & ground = recording->ground;
          obstacle_layer = {ground.height, ground.mount_height_m};
          show_obstacles = ground.obstacles_enabled;
          route_mount_m = ground.mount_height_m;
          corrections.assign(result->methods.size(),{});
          stats.clear();
          for (const auto & method : result->methods) stats.push_back(Summarize(method));
          const auto elevator=std::find_if(result->methods.begin(),result->methods.end(),[](const auto & map) {
            return map.method==m::Method::ElevatorLio && !map.map.empty();
          });
          Select(elevator==result->methods.end() ? 0 : elevator-result->methods.begin());
          if (!result->first_read_error.empty()) error = result->first_read_error;
          if (!result->odometry_error.empty()) {
            if (!error.empty()) error+='\n';
            error+=result->odometry_error;
          }
          if (result->cancelled) message = "Stopped. Showing completed results.";
        } else if (!outcome.odometry_error.empty()) {
          error=std::move(outcome.odometry_error);
        } else {
          message = "Stopped before the first map.";
        }
      }
      if (preview_job.valid() && preview_job.wait_for(now) == ready) {
        auto outcome = preview_job.get();
        if (outcome) {
          preview = std::make_shared<m::LoopPreview>(std::move(*outcome));
          show_pair = true;
          FitPair(pair_view, *preview);
        } else {
          message = "Loop preview cancelled.";
        }
      }
      if (apply_job.valid() && apply_job.wait_for(now) == ready) {
        auto outcome = apply_job.get();
        if (outcome) {
          corrections[selected] = std::make_shared<AppliedLoop>(AppliedLoop{std::move(*outcome), anchor, revisit});
          obstacle_source = nullptr;
          show_corrected = true;
          ClearPreview();
          ClearRoute();
          grid.reset();
          view.Fit(Displayed().map);
        } else {
          message = "Loop correction cancelled.";
        }
      }
      if (route_job.valid() && route_job.wait_for(now) == ready) {
        route_result = route_job.get();
        if (route_result) {
          route_counts = {};
          for (const auto & sample : route_result->samples) {
            const int index = sample.status == t::Status::Clear ? 0 : sample.status == t::Status::Unknown ? 2 : 1;
            ++route_counts[index];
          }
          inspect = static_cast<int>(route_result->samples.front().frame+1);
          FitRoute();
          if (route_result->unreadable_scans) {
            message = "Skipped " + std::to_string(route_result->unreadable_scans) + " unreadable scans.";
          }
        } else {
          message = "Route analysis cancelled.";
        }
      }
      if (grid_job.valid() && grid_job.wait_for(now) == ready) {
        auto outcome = grid_job.get();
        if (outcome) {
          if (outcome->map.unreadable_scans) {
            message = "Skipped " + std::to_string(outcome->map.unreadable_scans) + " unreadable scans.";
          }
          UpdateGrid(std::move(*outcome));
        } else {
          message = "2D map generation cancelled.";
        }
      }
      if (const auto file=wheel_picker.Poll()) {
        if (!file->error.empty()) error=file->error;
        else if (!file->path.empty()) wheel.csv=file->path;
      }
      if (const auto folder = picker.Poll()) {
        auto exported = std::move(pending_export);
        auto obstacles = std::exchange(pending_obstacle_export, std::nullopt);
        if (!folder->error.empty()) error = folder->error;
        else if (!folder->path.empty() && exported) {
          export_parent = folder->path;
          export_job = worker.Submit([exported, parent = export_parent, obstacles] {
            return m::Export(*exported, parent, obstacles);
          });
        }
      }
      if (export_job.valid() && export_job.wait_for(now) == ready) {
        const bool grid_export = std::exchange(saving_grid,false);
        auto folder = export_job.get();
        if (grid_export) {
          saved_grid_folder = std::move(folder);
          grid_folder_copied_at = -10.;
        } else {
          message = "Saved to " + folder.u8string();
        }
      }
    } catch (const std::exception & e) {
      pending_recording.reset();
      error = e.what();
    }
  }

  void RouteControls()
  {
    ImGui::SeparatorText("Robot profile");
    ImGui::BeginDisabled(Busy());
    const auto number = [](const char * label, float & current, float minimum, float maximum, const char * format = "%.2f") {
      ImGui::SetNextItemWidth(-1);
      return ImGui::DragFloat(label, &current, .02f, minimum, maximum, format, ImGuiSliderFlags_AlwaysClamp);
    };
    ImGui::TextDisabled("Body dimensions (m)");
    bool changed = number("##BodyLength", robot.length_m, .4f, 8.f, "Length %.2f");
    changed |= number("##BodyWidth", robot.width_m, .4f, 5.f, "Width %.2f");
    changed |= number("##BodyHeight", robot.height_m, .2f, 5.f, "Height %.2f");
    ImGui::TextDisabled("LiDAR mount height (m)");
    changed |= number("##RouteMount", route_mount_m, 0.f, 20.f);
    ImGui::TextDisabled("Maximum slope (deg)");
    changed |= number("##RouteSlope", robot.max_slope_deg, 0.f, 50.f);
    ImGui::TextDisabled("Maximum step (m)");
    changed |= number("##RouteStep", robot.max_step_m, 0.f, 1.f);
    ImGui::TextDisabled("Probe ahead (m)");
    changed |= number("##RouteLookahead", robot.lookahead_m, 0.f, 8.f);
    Trace("route_lookahead");
    ImGui::SetItemTooltip("Check a pose straight ahead from each recorded position. Zero checks the recorded position.");
    if (ImGui::CollapsingHeader("Body clearance and sensor offsets")) {
      ImGui::TextDisabled("Chassis clearance (m)");
      changed |= number("##ChassisClearance", robot.clearance_m, 0.f, std::max(0.f,robot.height_m-.02f));
      ImGui::TextDisabled("LiDAR forward from center (m)");
      changed |= number("##RouteSensorX", robot.lidar_forward_m, -5.f, 5.f);
      ImGui::TextDisabled("LiDAR left from center (m)");
      changed |= number("##RouteSensorY", robot.lidar_left_m, -5.f, 5.f);
      ImGui::TextDisabled("Robot heading from LiDAR +X (deg)");
      changed |= number("##RouteSensorYaw", robot.lidar_yaw_deg, -180.f, 180.f);
    }
    robot.clearance_m = std::min(robot.clearance_m, std::max(0.f, robot.height_m-.02f));
    if (Correction()) {
      if (ImGui::Checkbox("Use corrected trajectory", &show_corrected)) {
        changed = true;
        grid.reset();
      }
    }
    if (changed) ClearRoute();
    ImGui::Spacing();
    ImGui::PushStyleColor(ImGuiCol_Button, ui::SelectionColor());
    if (ImGui::Button("Analyze route", {-1,0})) StartRoute();
    Trace("analyze_route");
    ImGui::PopStyleColor();
    ImGui::EndDisabled();
  }

  void GridControls()
  {
    ImGui::SeparatorText("2D map settings");
    ImGui::BeginDisabled(Busy());
    const auto number = [](const char * label, const char * id, float & value, float low, float high, float step = 0.f) {
      ImGui::AlignTextToFramePadding();
      ImGui::TextUnformatted(label);
      ImGui::SetNextItemWidth(-1);
      float edited = value;
      if (!ImGui::InputFloat(id,&edited,step,0.f,"%.2f") || !std::isfinite(edited)) return false;
      value = std::clamp(edited,low,high);
      return true;
    };
    number("Cell size (m)","##GridResolution",grid_resolution_m,.05f,.50f,.01f);
    ImGui::SetItemTooltip("Smaller cells show more detail. Larger cells cover longer routes with fewer cells.");
    ImGui::TextUnformatted("Ground reference");
    ImGui::SetNextItemWidth(-1);
    int reference = grid_local_ground ? 1 : 0;
    if (ImGui::Combo("##GridGround",&reference,"Starting floor\0Local ground\0")) grid_local_ground = reference == 1;
    Trace("ground_reference");
    ImGui::SetItemTooltip("Local ground uses measured surface height near the recorded route. Unsupported areas stay unknown.");
    bool robot_changed = false, height_changed = false;
    if (grid_local_ground) {
      robot_changed = number("LiDAR mount height (m)","##TerrainMount",route_mount_m,0.f,20.f,.05f);
      ImGui::SetItemTooltip("Sensor height used to seed the measured ground surface.");
      ImGui::Checkbox("Apply robot footprint",&grid_robot_footprint);
      ImGui::SetItemTooltip("Add a conservative margin around obstacles. Unobserved footprint cells limit free space.");
      if (ImGui::CollapsingHeader("Robot profile")) {
        robot_changed |= number("Length (m)","##TerrainLength",robot.length_m,.4f,8.f);
        robot_changed |= number("Width (m)","##TerrainWidth",robot.width_m,.4f,5.f);
        robot_changed |= number("Height (m)","##TerrainHeight",robot.height_m,.2f,5.f);
        robot.clearance_m = std::min(robot.clearance_m,robot.height_m-.02f);
        robot_changed |= number("Chassis clearance (m)","##TerrainClearance",robot.clearance_m,0.f,robot.height_m-.02f);
        robot_changed |= number("Maximum slope (deg)","##TerrainSlope",robot.max_slope_deg,0.f,50.f);
        robot_changed |= number("Maximum step (m)","##TerrainStep",robot.max_step_m,0.f,1.f);
      }
    } else {
      height_changed = number("LiDAR mount height (m)","##GridMount",obstacle_layer.mount_height_m,0.f,20.f,.05f);
      ImGui::SetItemTooltip("Vertical distance from the LiDAR to the floor at the start of the run.");
      ImGui::TextUnformatted("Above starting floor (m)");
      auto & range = obstacle_layer.range;
      if (ImGui::BeginTable("##Grid heights",2,ImGuiTableFlags_SizingStretchSame | ImGuiTableFlags_NoPadOuterX)) {
        ImGui::TableNextColumn();
        height_changed |= number("Minimum","##GridMin",range.minimum_m,0.f,range.maximum_m);
        ImGui::TableNextColumn();
        height_changed |= number("Maximum","##GridMax",range.maximum_m,range.minimum_m,50.f);
        ImGui::EndTable();
      }
    }
    if (ImGui::SmallButton("Restore defaults")) {
      grid_resolution_m = kDefaultGridResolutionM;
      if (grid_local_ground) {
        const t::Robot defaults;
        robot.length_m = defaults.length_m;
        robot.width_m = defaults.width_m;
        robot.height_m = defaults.height_m;
        robot.clearance_m = defaults.clearance_m;
        robot.max_slope_deg = defaults.max_slope_deg;
        robot.max_step_m = defaults.max_step_m;
        route_mount_m = recording->ground.mount_height_m;
        grid_robot_footprint = true;
        robot_changed = true;
      } else {
        obstacle_layer.mount_height_m = recording->ground.mount_height_m;
        obstacle_layer.range = recording->ground.height;
        height_changed = true;
      }
    }
    if (height_changed) obstacle_source = nullptr;
    if (robot_changed) ClearRoute();
    if (Correction() && ImGui::Checkbox("Use corrected trajectory",&show_corrected)) {
      grid.reset();
      ClearRoute();
    }
    ImGui::EndDisabled();
  }

  void DrawStatus()
  {
    if (!message.empty()) ImGui::TextWrapped("%s", message.c_str());
    if (!error.empty()) {
      ImGui::PushStyleColor(ImGuiCol_Text, ui::ErrorColor());
      ImGui::TextWrapped("%s", error.c_str());
      ImGui::PopStyleColor();
    }
  }

  void ScanControls(const std::vector<FrameHandle> & frames, bool is_live, bool loading, float scale,
    const MappingGroundSettings & ground)
  {
    ImGui::SeparatorText("Input recording");
    if (is_live) ImGui::TextWrapped("Open a saved capture for offline mapping.");
    else if (loading) ImGui::TextUnformatted("Opening recording...");
    else if (input.scan_count == 0) ImGui::TextWrapped("In Scan Viewer, open a recording with at least two scans.");
    else {
      ShowRecordingName(input);
      Trace("input_recording");
      if (input.scan_count == 1) ImGui::TextWrapped("At least two scans are required.");
      else ImGui::TextDisabled("%zu scans available", input.scan_count);
    }
    if (is_live || loading || input.scan_count < 2) return;
    ImGui::BeginDisabled(Busy());
    const int maximum = static_cast<int>(std::min<std::size_t>(input.scan_count,std::numeric_limits<int>::max()));
    if (ImGui::BeginTable("##Scan range",2,ImGuiTableFlags_SizingStretchSame | ImGuiTableFlags_NoPadOuterX)) {
      ImGui::TableNextColumn();
      ImGui::AlignTextToFramePadding();
      ImGui::TextUnformatted("First scan");
      ImGui::SetNextItemWidth(-1);
      ImGui::InputInt("##FirstScan",&first,0);
      Trace("first_scan");
      ImGui::TableNextColumn();
      ImGui::AlignTextToFramePadding();
      ImGui::TextUnformatted("Last scan");
      ImGui::SetNextItemWidth(-1);
      ImGui::InputInt("##LastScan",&last,0);
      Trace("last_scan");
      ImGui::EndTable();
    }
    first = std::clamp(first, 1, maximum);
    last = std::clamp(last, 1, maximum);
    ImGui::BeginDisabled(first == 1 && last == maximum);
    if (ImGui::Button("Use all scans")) {
      first = 1;
      last = maximum;
    }
    Trace("all_scans");
    ImGui::EndDisabled();
    if (input.viewer_scan > 1 && input.viewer_scan < static_cast<std::size_t>(maximum)) {
      const int viewer_scan = static_cast<int>(input.viewer_scan);
      const auto label = "Start at scan "+std::to_string(viewer_scan);
      ImGui::BeginDisabled(first == viewer_scan);
      if (ImGui::Button(label.c_str())) {
        first = viewer_scan;
        last = std::max(last,first+1);
      }
      Trace("start_at_viewer_scan");
      ImGui::SetItemTooltip("Use the scan shown in Scan Viewer as the first scan.");
      ImGui::EndDisabled();
    }
    ImGui::SeparatorText("Odometry");
    for (std::size_t i = 0; i < methods.size(); ++i) {
      if (i) ImGui::SameLine();
      ImGui::Checkbox(m::MethodName(m::kMethods[i]), &methods[i]);
    }
    const auto & first_scan=frames.at(input.first_index);
    if (m::HasKissIcp()) {
      ImGui::Checkbox("KISS-ICP",&kiss_on);
      Trace("kiss_icp");
      ImGui::SetItemTooltip("LiDAR-only odometry. Deskews scans that have per-point timestamps.");
    }
    const bool loam_ready=m::HasLoam() && m::CanUseScanRings(first_scan);
    const bool continuous_ready=m::CanUseScanTiming(first_scan);
    if (loam_ready) {
      ImGui::Checkbox("LOAM features",&loam_on);
      ImGui::SetItemTooltip("Matches edge and plane features using recorded scan lines.");
    }
    if (continuous_ready) {
      ImGui::Checkbox("Continuous-time ICP",&continuous_on);
      ImGui::SetItemTooltip("Fits motion within each scan using recorded per-point timestamps.");
    }
    const bool timed=m::HasLioPointTiming(first_scan);
    const bool lio_ready=timed && first_scan.motion_profile==MotionProfile::Mid360Indoor && !lio_worker.empty();
    const bool rko_ready=timed && !rko_worker.empty();
    if (lio_ready || rko_ready) {
      ImGui::TextDisabled("LiDAR + IMU");
      if (rko_ready) {
        ImGui::Checkbox("RKO-LIO",&rko_on);
        Trace("rko_lio");
      }
      if (lio_ready) {
        ImGui::Checkbox("ESKF-LIO",&lio_on);
        Trace("lio");
        ImGui::SetItemTooltip("Elevator-LIO estimator with the elevator mode disabled.");
        ImGui::Checkbox("Elevator-LIO",&elevator_on);
        Trace("elevator_lio");
      }
      if (ImGui::SmallButton("Compare across full recording")) {
        kiss_on=m::HasKissIcp();
        methods={false,!kiss_on,false};
        rko_on=rko_ready;
        lio_on=elevator_on=lio_ready;
        first=1;
        last=maximum;
      }
      Trace("lio_compare_all");
    } else if (first_scan.motion_profile!=MotionProfile::None) {
      ImGui::TextWrapped("%s",timed ? "No compatible LIO engine in this build." :
        "For LIO, reopen this example using Prepare LIO input.");
    }
    if (m::HasKissIcp()) {
      ImGui::SeparatorText("LiDAR + wheel odometry");
      ImGui::Checkbox("Kinematic-ICP",&kinematic_on);
      if (kinematic_on) {
        ImGui::BeginDisabled(wheel_picker.Active());
        if (ImGui::Button(wheel.csv.empty() ? "Open wheel poses CSV" : "Replace wheel poses CSV"))
          wheel_picker.OpenFile(wheel.csv.empty() ? UserHome() : wheel.csv.parent_path());
        ImGui::EndDisabled();
        if (!wheel.csv.empty()) ImGui::TextWrapped("%s",wheel.csv.filename().u8string().c_str());
        ImGui::TextDisabled("CSV column format");
        ImGui::SetItemTooltip("Header: timestamp_ns,x_m,y_m,yaw_deg or scan,x_m,y_m,yaw_deg. Scan numbers start at 1.");
        if (ImGui::CollapsingHeader("LiDAR to robot calibration",ImGuiTreeNodeFlags_DefaultOpen)) {
          float origin[]{wheel.lidar_origin_in_base_m.x,wheel.lidar_origin_in_base_m.y,wheel.lidar_origin_in_base_m.z};
          float rotation[]{wheel.lidar_rpy_in_base_deg.x,wheel.lidar_rpy_in_base_deg.y,wheel.lidar_rpy_in_base_deg.z};
          ImGui::TextUnformatted("LiDAR origin in base (m)");
          ImGui::SetNextItemWidth(-1);
          if (ImGui::InputFloat3("##WheelLidarTranslation",origin,"%.3f"))
            wheel.lidar_origin_in_base_m={origin[0],origin[1],origin[2]};
          ImGui::TextUnformatted("Roll, pitch, yaw (deg)");
          ImGui::SetNextItemWidth(-1);
          if (ImGui::InputFloat3("##WheelLidarRotation",rotation,"%.1f"))
            wheel.lidar_rpy_in_base_deg={rotation[0],rotation[1],rotation[2]};
        }
      }
    }
    ImGui::SetNextItemWidth(94*scale);
    ImGui::SliderFloat("Map voxel (m)", &settings.voxel_m, .2f, 2.f, "%.2f", ImGuiSliderFlags_AlwaysClamp);
    if (ImGui::CollapsingHeader("LiDAR registration settings")) {
      ImGui::SetNextItemWidth(94*scale);
      ImGui::SliderFloat("Match dist. (m)", &settings.match_distance_m, .25f, 10.f, "%.2f", ImGuiSliderFlags_AlwaysClamp);
      ImGui::SetNextItemWidth(94*scale);
      ImGui::SliderFloat("NDT cell (m)", &settings.ndt_cell_m, .5f, 8.f, "%.2f", ImGuiSliderFlags_AlwaysClamp);
      ImGui::SetNextItemWidth(94*scale);
      ImGui::SliderInt("Iterations", &settings.iterations, 5, 100, "%d", ImGuiSliderFlags_AlwaysClamp);
    }
    ImGui::Spacing();
    const bool any_method=std::any_of(methods.begin(),methods.end(),[](bool on) {return on;}) ||
      (kiss_on && m::HasKissIcp()) || (lio_ready && (lio_on || elevator_on)) || (rko_ready && rko_on) ||
      (loam_ready && loam_on) || (continuous_ready && continuous_on) ||
      (kinematic_on && m::HasKissIcp() && !wheel.csv.empty());
    ImGui::BeginDisabled(first >= last || !any_method);
    ImGui::PushStyleColor(ImGuiCol_Button,ui::SelectionColor());
    if (ImGui::Button("Run mapping", {-1, 30*scale})) Start(frames,ground);
    ImGui::PopStyleColor();
    Trace("run");
    ImGui::EndDisabled();
    ImGui::EndDisabled();
  }

  void Controls(const std::vector<FrameHandle> & frames, bool is_live, bool loading, float scale,
    const MappingGroundSettings & ground)
  {
    const bool previous = result && !SameRecording(recording->input,input);
    const bool editing_grid = result && !Original().map.empty() && result_view == ResultView::Grid;
    if (editing_grid && !previous) {
      GridControls();
      ImGui::Spacing();
    }
    if (previous || !editing_grid || ImGui::CollapsingHeader("Scan registration"))
      ScanControls(frames,is_live,loading,scale,ground);
    if (preview_job.valid()) {
      ImGui::TextDisabled("Aligning the two scans...");
      ImGui::BeginDisabled(progress->cancel.load());
      if (ImGui::Button("Cancel preview")) progress->cancel.store(true);
      ImGui::EndDisabled();
    } else if (Processing() && !(editing_grid && grid_job.valid())) {
      if (run.valid()) {
        const auto estimating=progress->active_odometry.load();
        if (estimating>=0) ImGui::TextWrapped("Running %s...",m::MethodName(static_cast<m::Method>(estimating)));
        else ImGui::TextWrapped("%s",progress->awaiting_lio.load() ? "Replaying LiDAR + IMU..." : "Building maps...");
      }
      const auto done = progress->completed.load();
      ImGui::ProgressBar(job_total ? static_cast<float>(done) / job_total : 0, {-1, 0});
      ImGui::TextDisabled("%s %zu / %zu scans", grid_job.valid() ? "Projected" : route_job.valid() ? "Checked" :
        apply_job.valid() ? "Rebuilding" : "Processed", done, job_total);
      ImGui::BeginDisabled(progress->cancel.load());
      if (ImGui::Button(progress->cancel.load() ? "Stopping..." : "Stop")) progress->cancel.store(true);
      ImGui::EndDisabled();
    }
    if (previous) {
      if (select_map_tab) ImGui::SetNextItemOpen(false);
      const bool show_settings = ImGui::CollapsingHeader("Previous result settings");
      Trace("previous_result_settings");
      if (!show_settings) {
        DrawStatus();
        return;
      }
      ShowRecordingName(recording->input);
      if (editing_grid) GridControls();
    }
    if (editing_grid) return;
    if (result && !Original().map.empty() && result_view == ResultView::Route) {
      RouteControls();
    } else if (result && !Original().map.empty() && result_view==ResultView::Map) {
      ImGui::SeparatorText("Manual loop closure");
      ImGui::BeginDisabled(Busy());
      ImGui::SetNextItemWidth(106*scale);
      bool changed = ImGui::InputInt("A  Anchor", &anchor);
      ImGui::SetNextItemWidth(106*scale);
      changed |= ImGui::InputInt("B  Revisit", &revisit);
      if (ImGui::CollapsingHeader("Loop seed")) {
        changed |= ImGui::Checkbox("Start at anchor pose", &seed_at_anchor);
        ImGui::SetNextItemWidth(138*scale);
        changed |= ImGui::DragFloat3("XYZ (m)", seed_shift.data(), .05f, -100.f, 100.f, "%.2f", ImGuiSliderFlags_AlwaysClamp);
        ImGui::SetNextItemWidth(94*scale);
        changed |= ImGui::DragFloat("Yaw (deg)", &seed_yaw, .5f, -180.f, 180.f, "%.1f", ImGuiSliderFlags_AlwaysClamp);
      }
      if (changed) ClearPreview();
      const bool valid_pair = CanPreview();
      ImGui::BeginDisabled(!valid_pair);
      if (ImGui::Button("Preview alignment", {-1, 0})) StartPreview();
      Trace("preview");
      ImGui::EndDisabled();
      if (!valid_pair) ImGui::TextWrapped("Choose two accepted scans, with B later than A.");
      if (preview) {
        ImGui::BeginDisabled(!preview->can_apply);
        ImGui::PushStyleColor(ImGuiCol_Button, ui::SelectionColor());
        if (ImGui::Button("Apply and rebuild map", {-1, 0})) ApplyPreview();
        Trace("apply");
        ImGui::PopStyleColor();
        ImGui::EndDisabled();
        if (!preview->can_apply) ImGui::TextWrapped("Match quality is too low. Adjust the seed or choose a different scan.");
      }
      ImGui::EndDisabled();
      if (Correction()) {
        ImGui::BeginDisabled(Processing());
        if (ImGui::Checkbox("Show corrected map", &show_corrected)) {
          ClearRoute();
          grid.reset();
        }
        Trace("corrected");
        ImGui::EndDisabled();
        ImGui::TextDisabled("Applied loop: %d to %d", Correction()->anchor, Correction()->revisit);
      }
      ImGui::SeparatorText("Map layer");
      ImGui::BeginDisabled(Busy());
      ImGui::Checkbox("Obstacle points", &show_obstacles);
      Trace("obstacle_layer");
      if (show_obstacles) {
        float mount = obstacle_layer.mount_height_m;
        ImGui::TextDisabled("Sensor mount height (m)");
        ImGui::SetNextItemWidth(-1);
        if (ImGui::InputFloat("##MapMountHeight", &mount, .05f, .5f, "%.2f") && std::isfinite(mount)) {
          obstacle_layer.mount_height_m = std::clamp(mount, 0.f, 20.f);
          obstacle_source = nullptr;
        }
        ImGui::SetItemTooltip("Height of the LiDAR above the level floor at the start of this map.");
        ImGui::TextDisabled("Height above ground (m)");
        auto range = obstacle_layer.range;
        ImGui::SetNextItemWidth(-1);
        if (ImGui::DragFloatRange2("##MapObstacleHeight", &range.minimum_m,
            &range.maximum_m, .02f, 0.f, 50.f, "Min %.2f", "Max %.2f", ImGuiSliderFlags_AlwaysClamp) && range.Valid()) {
          obstacle_layer.range = range;
          obstacle_source = nullptr;
        }
        if (!VisibleMap().empty()) ImGui::TextDisabled("%zu points  |  obstacles.pcd", VisibleMap().size());
        else ImGui::TextDisabled("No points in this height range");
      }
      ImGui::EndDisabled();
      ImGui::SeparatorText("Export");
      ImGui::BeginDisabled(Busy() || show_pair);
      try {
        if (ImGui::Button("Save PCD and trajectory", {-1, 0})) ChooseExportFolder();
      } catch (const std::exception & e) {
        error = e.what();
      }
      Trace("export");
      ImGui::EndDisabled();
      if (export_job.valid()) ImGui::TextDisabled("Saving...");
    }
    DrawStatus();
  }

  void ViewControls(MapView & camera, const std::function<void()> & fit)
  {
    if (ImGui::Button(camera.top ? "Top view" : "3D view")) {
      camera.top = !camera.top;
      fit();
    }
    Trace("view_mode");
    ImGui::SameLine();
    if (ImGui::Button("Fit")) fit();
  }

  void PairResults(float scale)
  {
    ViewControls(pair_view, [&] {FitPair(pair_view, *preview);});
    ImGui::SameLine();
    ImGui::TextColored(AnchorColor(), "A  Anchor %d", anchor);
    ImGui::SameLine();
    ImGui::TextColored(RevisitColor(), "B  Revisit %d", revisit);
    ImGui::Text("Revisit pose change   %.2f m   /   %.1f deg",
      preview->translation_change_m, preview->rotation_change_deg);
    DrawPair(pair_view, *preview, scale);
  }

  void RouteResults(float scale)
  {
    const auto & map = Displayed();
    const auto * route = route_result && route_source.get()==&map ? &*route_result : nullptr;
    if (route) {
      ImGui::TextColored(RouteColor(t::Status::Clear), "%zu clear", route_counts[0]);
      ImGui::SameLine();
      ImGui::TextColored(RouteColor(t::Status::Collision), "%zu blocked", route_counts[1]);
      ImGui::SameLine();
      ImGui::TextColored(RouteColor(t::Status::Unknown), "%zu unobserved", route_counts[2]);
      Trace("route_result");
      ImGui::SetItemTooltip("Assessment at recorded poses using the current and recent scans.");
    } else {
      ImGui::TextDisabled("Set the robot dimensions and analyze the selected trajectory.");
    }
    ViewControls(route_view, [&] {FitRoute();});
    const auto & scans = map.scans;
    const int begin = static_cast<int>(scans.front().frame+1), end = static_cast<int>(scans.back().frame+1);
    inspect = std::clamp(inspect, begin, end);
    if (route) route_playback.Advance(scans, inspect, begin, end);
    const int previous = inspect;
    DrawMap(route_view, map, Original(), result->methods, map.map, false, 0, 0, inspect, scale, route);
    if (!route) return;
    if (inspect != previous) route_playback.playing = false;
    route_playback.DrawButton(inspect, begin, end, "route_play", "route_pause");
    ImGui::SameLine();
    ImGui::SetNextItemWidth(140*scale);
    if (ImGui::SliderInt("Scan", &inspect, begin, end)) route_playback.playing = false;
    if (route_counts[1] > 0) {
      ImGui::SameLine();
      if (ImGui::SmallButton("Next blocked")) {
        const auto blocked = [](const t::Sample & sample) {
          return sample.status != t::Status::Clear && sample.status != t::Status::Unknown;
        };
        const auto start = route->samples.begin()+(inspect-begin)+1;
        auto target = std::find_if(start, route->samples.end(), blocked);
        if (target == route->samples.end()) target = std::find_if(route->samples.begin(), start, blocked);
        inspect = static_cast<int>(target->frame+1);
        route_playback.playing = false;
      }
    }
    const auto & sample = route->samples[static_cast<std::size_t>(inspect-begin)];
    ImGui::TextColored(RouteColor(sample.status), "%s", t::StatusName(sample.status));
    if (sample.slope_deg && sample.step_m) {
      ImGui::SameLine();
      ImGui::TextDisabled("Slope %.1f deg  |  Step %.2f m", *sample.slope_deg, *sample.step_m);
      if (sample.status == t::Status::Unknown) ImGui::TextDisabled("Body space observed %.0f%%", 100.f*sample.observed_fraction);
    } else if (sample.status == t::Status::Unknown) {
      ImGui::SameLine();
      ImGui::TextDisabled("%s",sample.body ? "Ground support uncertain" : "No registered pose");
    }
  }

  void GridResults(float scale)
  {
    const auto settings = GridSettings();
    const bool up_to_date = GridMatchesSettings(settings);
    const auto & range = settings.heights.range;
    const bool valid_range = range.minimum_m < range.maximum_m;
    const char * build_label = grid_job.valid() ? "Building map..." : grid ? "Rebuild 2D map" : "Build 2D map";
    const char * save_label = saving_grid ? "Saving..." : "Save PGM + YAML";
    const auto action_width = [scale](const char * label) {return ImGui::CalcTextSize(label).x + 42*scale;};
    const float build_width = action_width(build_label), save_width = action_width(save_label);
    const bool actions_fit = build_width + save_width + ImGui::GetStyle().ItemSpacing.x <= ImGui::GetContentRegionAvail().x;
    ImGui::BeginDisabled(Busy() || !valid_range);
    if (!up_to_date) ImGui::PushStyleColor(ImGuiCol_Button,ui::SelectionColor());
    if (ActionButton("##BuildOccupancyMap",UiIcon::Play,build_label,{build_width,32*scale},scale)) StartGrid(settings);
    if (!up_to_date) ImGui::PopStyleColor();
    Trace("build_grid");
    ImGui::EndDisabled();
    if (actions_fit) ImGui::SameLine();
    ImGui::BeginDisabled(Busy() || !up_to_date);
    if (up_to_date) ImGui::PushStyleColor(ImGuiCol_Button,ui::SelectionColor());
    if (ActionButton("##SaveOccupancyMap",UiIcon::Export,save_label,{save_width,32*scale},scale)) SaveGrid();
    if (up_to_date) ImGui::PopStyleColor();
    Trace("export_grid");
    ImGui::SetItemTooltip("Save the occupancy grid to Documents/LiDARViewer/maps.");
    ImGui::EndDisabled();

    if (grid_job.valid()) {
      const auto done = progress->completed.load();
      ImGui::ProgressBar(job_total ? static_cast<float>(done) / job_total : 0.f, {-1, 0});
      const auto scans = Displayed().scans.size();
      if (settings.terrain && done < scans) ImGui::TextDisabled("Measuring ground %zu / %zu scans",done,scans);
      else if (settings.terrain && done == scans) ImGui::TextDisabled("Finding connected ground...");
      else if (settings.terrain) ImGui::TextDisabled("Projected %zu / %zu scans",done-scans,scans);
      else ImGui::TextDisabled("Projected %zu / %zu scans",done,job_total);
      ImGui::SameLine();
      ImGui::BeginDisabled(progress->cancel.load());
      if (ImGui::SmallButton(progress->cancel.load() ? "Cancelling..." : "Cancel")) progress->cancel.store(true);
      ImGui::EndDisabled();
    } else if (!valid_range || (grid && !up_to_date)) {
      ImGui::PushStyleColor(ImGuiCol_Text,ui::WarningColor());
      ImGui::TextWrapped("%s",valid_range ? "Settings changed. Rebuild the map to apply them." :
        "Maximum height must be greater than minimum height.");
      ImGui::PopStyleColor();
      Trace(valid_range ? "grid_stale" : "grid_invalid_height");
    }
    if (up_to_date && !saved_grid_folder.empty()) {
      ImGui::AlignTextToFramePadding();
      ImGui::TextColored(ui::SuccessColor(),"Map files saved");
      const float copy_width = action_width("Copy folder path");
      if (ImGui::CalcTextSize("Map files saved").x + ImGui::GetStyle().ItemSpacing.x + copy_width <=
        ImGui::GetContentRegionAvail().x) ImGui::SameLine();
      const auto path = saved_grid_folder.u8string();
      const char * copy_label = ImGui::GetTime()-grid_folder_copied_at < 2. ? "Copied" : "Copy folder path";
      if (ActionButton("##CopyGridFolder",UiIcon::Copy,copy_label,{copy_width,0},scale)) {
        ImGui::SetClipboardText(path.c_str());
        grid_folder_copied_at = ImGui::GetTime();
      }
      Trace("copy_grid_folder");
      ImGui::SetItemTooltip("%s",path.c_str());
    }
    DrawStatus();
    if (!grid) return;

    ImGui::Spacing();
    ImGui::TextDisabled("%s",grid->terrain ?
      (grid->terrain->footprint_radius_m > 0 ? "Local ground with robot footprint" : "Local ground") : "Starting floor");
    if (ImGui::Button("-##GridZoomOut",{28*scale,0})) Zoom(grid_view,-1);
    ImGui::SetItemTooltip("Zoom out");
    ImGui::SameLine();
    if (ImGui::Button("+##GridZoomIn",{28*scale,0})) Zoom(grid_view,1);
    ImGui::SetItemTooltip("Zoom in");
    ImGui::SameLine();
    if (ImGui::Button("Fit map")) FitGrid(grid_view,*grid);
    char extent[64];
    std::snprintf(extent,sizeof(extent),"%.1f x %.1f m  |  %.2f m cells",grid->width*grid->resolution_m,
      grid->height*grid->resolution_m,grid->resolution_m);
    const float right_edge = ImGui::GetCursorScreenPos().x + ImGui::GetContentRegionAvail().x;
    if (ImGui::GetItemRectMax().x + ImGui::GetStyle().ItemSpacing.x + ImGui::CalcTextSize(extent).x <= right_edge) {
      ImGui::SameLine();
    }
    ImGui::AlignTextToFramePadding();
    ImGui::TextDisabled("%s",extent);
    DrawGridLegend(scale);
    DrawGrid(grid_view,grid_texture,scale);
  }

  void SetResultView(ResultView next)
  {
    if (next == result_view) return;
    result_view = next;
    route_playback.playing = false;
    lidar_playback.playing = false;
  }

  void Results(float scale)
  {
    ImGui::SeparatorText("Map and trajectory");
    if (!result) {
      ImGui::TextWrapped("Run mapping to register scans for the 3D map and 2D occupancy grid.");
      return;
    }
    ShowRecordingName(recording->input);
    Trace("result_recording");
    const bool previous = !SameRecording(recording->input,input);
    if (previous) {
      ImGui::TextColored(ui::WarningColor(),"Result from an earlier recording");
      Trace("previous_recording");
    }
    const auto & scans = Displayed().scans;
    if (!scans.empty()) {
      ImGui::TextDisabled("Scans %zu to %zu of %zu",scans.front().frame+1,scans.back().frame+1,
        recording->input.scan_count);
      Trace(previous ? "previous_scan_range" : "current_scan_range");
    }
    ImGui::BeginDisabled(Processing());
    if (ImGui::BeginTable("Mapping results", 5, ImGuiTableFlags_RowBg | ImGuiTableFlags_SizingStretchSame)) {
      ImGui::TableSetupColumn("Map");
      ImGui::TableSetupColumn("Poses");
      ImGui::TableSetupColumn("No pose");
      ImGui::TableSetupColumn("P95 ms / scan");
      ImGui::TableSetupColumn("Map points");
      ImGui::TableHeadersRow();
      for (std::size_t i = 0; i < result->methods.size(); ++i) {
        const auto & method = result->methods[i];
        ImGui::TableNextRow();
        ImGui::TableSetColumnIndex(0);
        ImGui::PushStyleColor(ImGuiCol_Text, MethodColor(method.method));
        if (ImGui::Selectable(m::MethodName(method.method), selected == i, ImGuiSelectableFlags_SpanAllColumns) && selected != i) {
          Select(i);
        }
        ImGui::PopStyleColor();
        ImGui::TableSetColumnIndex(1); ImGui::Text("%zu", stats[i].accepted);
        ImGui::TableSetColumnIndex(2); ImGui::Text("%zu", stats[i].rejected);
        if (stats[i].tracking_lost) {
          ImGui::SameLine();
          ImGui::TextColored(ui::ErrorColor(),"Lost at %zu",*stats[i].tracking_lost);
          ImGui::SetItemTooltip("Odometry stopped at this scan; earlier poses are kept.");
        }
        ImGui::TableSetColumnIndex(3);
        if (stats[i].p95_ms) ImGui::Text("%.1f", *stats[i].p95_ms);
        else ImGui::TextUnformatted("--");
        ImGui::TableSetColumnIndex(4); ImGui::Text("%zu", method.map.size());
      }
      ImGui::EndTable();
    }
    ImGui::EndDisabled();
    Trace("results");
    if (Displayed().map.empty()) {
      ImGui::TextDisabled("This method has no usable map in the selected range.");
      return;
    }

    if (ImGui::BeginTabBar("Mapping views")) {
      const auto flags = select_map_tab ? ImGuiTabItemFlags_SetSelected : ImGuiTabItemFlags_None;
      select_map_tab = false;
      if (ImGui::BeginTabItem("3D map",nullptr,flags)) {
        SetResultView(ResultView::Map);
        MapResults(scale);
        ImGui::EndTabItem();
      }
      const bool grid_tab = ImGui::BeginTabItem("2D occupancy");
      Trace("grid_view");
      if (grid_tab) {
        SetResultView(ResultView::Grid);
        GridResults(scale);
        ImGui::EndTabItem();
      }
      const bool route_tab = ImGui::BeginTabItem("Route clearance");
      Trace("route_view");
      if (route_tab) {
        SetResultView(ResultView::Route);
        RouteResults(scale);
        ImGui::EndTabItem();
      }
      const bool has_lio=std::any_of(result->methods.begin(),result->methods.end(),
        [](const m::MethodResult & map) {return m::IsLio(map.method);});
      if (has_lio && ImGui::BeginTabItem("Elevation")) {
        SetResultView(ResultView::Elevation);
        ElevationResults(scale);
        ImGui::EndTabItem();
      }
      ImGui::EndTabBar();
    }
  }

  void ElevationResults(float scale)
  {
    const auto & maps=result->methods;
    const auto first_scan=maps.front().scans.front().frame;
    const std::size_t count=maps.front().scans.size();
    const auto has_pose_at=[&](std::size_t i) {
      return std::all_of(maps.begin(),maps.end(),[i](const auto & map) {
        return map.map.empty() || map.scans[i].pose.has_value();
      });
    };
    std::size_t start=0;
    const std::size_t end=count-1;
    while (start<count && !has_pose_at(start)) ++start;
    if (start>=end) {
      ImGui::TextWrapped("Elevation comparison needs a common starting scan.");
      return;
    }
    const auto gravity=std::find_if(maps.begin(),maps.end(),[](const auto & map) {return map.gravity_up.has_value();});
    const Vec3 up=gravity==maps.end() ? Vec3{0,0,1} : *gravity->gravity_up;
    const auto height=[&](const m::MethodResult & map,std::size_t i) {
      return Dot(map.scans[i].pose->position-map.scans[start].pose->position,up);
    };
    float low=0.f,high=0.f;
    for (const auto & map:maps) {
      for (auto i=start;i<=end;++i) if (map.scans[i].pose) {
        const auto z=height(map,i);
        low=std::min(low,z);
        high=std::max(high,z);
      }
    }
    low-=.1f;
    high+=.1f;
    ImGui::TextUnformatted("LiDAR height change (m)");
    const auto origin=ImGui::GetCursorScreenPos();
    const ImVec2 size{std::max(1.f,ImGui::GetContentRegionAvail().x),180*scale};
    ImGui::InvisibleButton("##Elevation",size);
    Trace("elevation");
    auto * draw=ImGui::GetWindowDrawList();
    const auto x=[&](std::size_t i) {return origin.x+(i-start)*size.x/(end-start);};
    const auto y=[&](float z) {return origin.y+(high-z)*size.y/(high-low);};
    draw->AddRectFilled(origin,{origin.x+size.x,origin.y+size.y},ImGui::GetColorU32(ImGuiCol_FrameBg),4.f);
    draw->AddLine({origin.x,y(0.f)},{origin.x+size.x,y(0.f)},ImGui::GetColorU32(ImGuiCol_Border));
    for (const auto & map:maps) {
      const auto color=ImGui::GetColorU32(MethodColor(map.method));
      for (auto i=start;i<end;++i) {
        if (map.scans[i].pose && map.scans[i+1].pose)
          draw->AddLine({x(i),y(height(map,i))},{x(i+1),y(height(map,i+1))},color,2.f*scale);
      }
    }
    char label[32];
    std::snprintf(label,sizeof(label),"%+.1f m",high);
    draw->AddText({origin.x+6*scale,origin.y+4*scale},ImGui::GetColorU32(ImGuiCol_TextDisabled),label);
    std::snprintf(label,sizeof(label),"%+.1f m",low);
    draw->AddText({origin.x+6*scale,origin.y+size.y-ImGui::GetTextLineHeight()-4*scale},
      ImGui::GetColorU32(ImGuiCol_TextDisabled),label);
    ImGui::TextDisabled("Scans %zu to %zu",first_scan+start+1,first_scan+end+1);
    for (const auto & map:maps) {
      if (map.map.empty()) continue;
      float min_height=0,max_height=0,end_height=0;
      std::size_t end_scan=start;
      for (auto i=start;i<=end;++i) if (map.scans[i].pose) {
        end_height=height(map,i);
        end_scan=i;
        min_height=std::min(min_height,end_height);
        max_height=std::max(max_height,end_height);
      }
      ImGui::TextColored(MethodColor(map.method),"%s  %+.2f to %+.2f m  |  End %+.2f m",
        m::MethodName(map.method),min_height,max_height,end_height);
      if (end_scan!=end) {
        ImGui::SameLine();
        ImGui::TextDisabled("through scan %zu",first_scan+end_scan+1);
      }
    }
  }

  void MapResults(float scale)
  {
    if (preview) {
      if (ImGui::Button(show_pair ? "Back to map" : "View alignment preview")) {
        show_pair = !show_pair;
        lidar_playback.playing = false;
      }
      Trace("toggle_pair");
    }
    if (show_pair) {
      PairResults(scale);
      return;
    }
    const auto & points = VisibleMap();
    ViewControls(view, [&] {view.Fit(points.empty() ? Displayed().map : points);});
    ImGui::SameLine();
    ImGui::Checkbox("Compare paths", &compare);
    ImGui::SameLine();
    if (ImGui::Checkbox("LiDAR playback", &show_lidar)) lidar_playback.playing = false;
    Trace("lidar_playback");
    const auto & scans = Displayed().scans;
    if (scans.empty()) return;
    const int begin = static_cast<int>(scans.front().frame + 1), end = static_cast<int>(scans.back().frame + 1);
    inspect = std::clamp(inspect, begin, end);
    const PlaybackScan * playback = nullptr;
    if (show_lidar) {
      const auto & previous = scans[static_cast<std::size_t>(inspect-begin)];
      if (!previous.pose || (MatchesPlaybackScan(previous) && !playback_scan.loading.valid())) {
        lidar_playback.Advance(scans, inspect, begin, end);
      }
      playback = CurrentPlaybackScan(scans[static_cast<std::size_t>(inspect-begin)]);
      ImGui::TextDisabled("%s", Displayed().loop_corrected ? "Fixed corrected map frame" : "Fixed odom frame");
      if (playback && playback->overlay) Trace("lidar_overlay");
    } else if (Displayed().loop_corrected) {
      ImGui::TextDisabled("Gray: original path");
    }
    const int drawn_scan = inspect;
    DrawMap(view, Displayed(), Original(), result->methods, points, compare, anchor, revisit, inspect, scale, nullptr,
      playback && playback->overlay ? &*playback->overlay : nullptr);
    if (inspect != drawn_scan) lidar_playback.playing = false;
    if (Displayed().map_limit_reached) ImGui::TextWrapped("Map limited to 500,000 voxels. Increase the voxel size for longer recordings.");
    if (show_lidar) {
      lidar_playback.DrawButton(inspect, begin, end, "lidar_play", "lidar_pause");
      ImGui::SameLine();
    }
    ImGui::SetNextItemWidth(150*scale);
    if (ImGui::SliderInt("Inspect scan", &inspect, begin, end)) lidar_playback.playing = false;
    ImGui::SetItemTooltip("You can also click the trajectory to pick a scan.");
    const auto & scan = scans[static_cast<std::size_t>(inspect - begin)];
    ImGui::SameLine();
    ImGui::TextUnformatted(m::StatusName(scan.status));
    if (scan.elevator_displacement_m)
      ImGui::TextDisabled("Elevator active  |  Cabin travel %+.2f m",*scan.elevator_displacement_m);
    if (show_lidar && scan.pose && inspect == drawn_scan) {
      if (playback && !playback->error.empty()) ImGui::TextWrapped("%s", playback->error.c_str());
      else if (!playback || !playback->overlay) {
        ImGui::SameLine();
        ImGui::TextDisabled("Reading scan...");
      }
    }
    if (scan.overlap && scan.inlier_rmse_m) {
      ImGui::TextDisabled("Overlap %.0f%%  |  Inlier RMSE %.2f m", 100.f * *scan.overlap, *scan.inlier_rmse_m);
    }
    ImGui::BeginDisabled(Processing() || !scan.pose);
    if (ImGui::SmallButton("Use as anchor A") && anchor != inspect) {
      anchor = inspect;
      ClearPreview();
    }
    ImGui::SameLine();
    if (ImGui::SmallButton("Use as revisit B") && revisit != inspect) {
      revisit = inspect;
      ClearPreview();
    }
    ImGui::EndDisabled();
  }
};

MappingWorkspace::MappingWorkspace() : impl_(std::make_unique<Impl>()) {}
MappingWorkspace::~MappingWorkspace() = default;

void MappingWorkspace::Draw(bool open, const UiLayout & layout, const std::vector<FrameHandle> & frames,
  const MappingInput & input, bool is_live, bool loading, const MappingGroundSettings & ground)
{
  impl_->Poll();
  if (!open) {
    impl_->lidar_playback.playing = false;
    impl_->route_playback.playing = false;
    return;
  }
  impl_->SetInput(input);
  const auto & rect = layout.workspace;
  const float scale = layout.scale;
  ImGui::SetNextWindowPos({rect.x,rect.y});
  ImGui::SetNextWindowSize({rect.w,rect.h});
  if (ImGui::Begin("Mapping",nullptr,ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoMove |
    ImGuiWindowFlags_NoSavedSettings)) {
    const float left = std::clamp(ImGui::GetContentRegionAvail().x * .29f, 185.f*scale, 273.f*scale);
    if (ImGui::BeginChild("Mapping controls", {left, 0})) impl_->Controls(frames, is_live, loading, scale, ground);
    ImGui::EndChild();
    ImGui::SameLine();
    if (ImGui::BeginChild("Mapping results panel", {0, 0})) impl_->Results(scale);
    ImGui::EndChild();
  }
  ImGui::End();
}
}  // namespace lidar_viewer
