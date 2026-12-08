#include "local_driving_ui.hpp"

#include "lidar_viewer/ui_theme.hpp"
#include "mapping_canvas.hpp"

#include <imgui.h>

#include <algorithm>
#include <cmath>

namespace lidar_viewer::local_driving_ui
{
namespace
{
namespace l = local_driving;

ImVec4 PathColor(l::Status status)
{
  switch (status) {
    case l::Status::Observed: return ui::Tone({.17f,.93f,.59f,1},{.06f,.48f,.25f,1});
    case l::Status::Blocked: return ui::Tone({1,.31f,.35f,1},{.69f,.12f,.16f,1});
    case l::Status::Unobserved: return ui::Tone({1,.75f,.22f,1},{.55f,.30f,.04f,1});
  }
  return ui::WarningColor();
}

const char * StatusLabel(l::Status status)
{
  switch (status) {
    case l::Status::Observed: return "Observed";
    case l::Status::Blocked: return "Blocked";
    case l::Status::Unobserved: return "Unobserved";
  }
  return "Unobserved";
}

void DrawCanvas(const l::Snapshot & snapshot, std::uintptr_t texture, float scale)
{
  const auto available = ImGui::GetContentRegionAvail();
  const ImVec2 size{std::max(1.f,available.x),std::clamp(available.y-146*scale,160*scale,525*scale)};
  ImGui::InvisibleButton("##Local driving canvas",size);
  mapping_ui::Trace("local_driving_canvas");
  const auto min = ImGui::GetItemRectMin(), max = ImGui::GetItemRectMax();
  auto & draw = *ImGui::GetWindowDrawList();
  draw.AddRectFilled(min,max,ImGui::GetColorU32(ui::CanvasBackground()),6*scale);
  draw.PushClipRect(min,max,true);

  const auto & ego = snapshot.ego;
  const double sine = std::sin(ego.heading), cosine = std::cos(ego.heading);
  double front = 3, side = 3, rear = 2;
  for (const auto & candidate : snapshot.candidates) {
    for (const auto & p : candidate.path) {
      const auto x = p.x-ego.x, y = p.y-ego.y;
      front = std::max(front,x*cosine+y*sine+2);
      rear = std::max(rear,-x*cosine-y*sine+2);
      side = std::max(side,std::abs(x*sine-y*cosine)+2);
    }
  }
  const auto pixels = .90*std::min(size.x/(2*side),size.y/(front+rear));
  const ImVec2 origin{(min.x+max.x)*.5f, static_cast<float>((min.y+max.y)*.5+(front-rear)*pixels*.5)};
  const auto screen = [&](double x,double y) {
    const auto dx = x-ego.x, dy = y-ego.y;
    return ImVec2{origin.x+static_cast<float>((dx*sine-dy*cosine)*pixels),
      origin.y-static_cast<float>((dx*cosine+dy*sine)*pixels)};
  };
  const auto & grid = snapshot.grid;
  const double west = grid.origin_x_m, south = grid.origin_y_m;
  const double east = west+grid.resolution_m*grid.width, north = south+grid.resolution_m*grid.height;
  draw.AddImageQuad(static_cast<ImTextureID>(texture),screen(west,north),screen(east,north),screen(east,south),screen(west,south),
    {0,0},{1,0},{1,1},{0,1});
  for (std::size_t i = 0; i < snapshot.candidates.size(); ++i) {
    const auto & candidate = snapshot.candidates[i];
    const float width = snapshot.preferred == i ? 3.5f*scale : 2.f*scale;
    const auto status_color = ImGui::GetColorU32(PathColor(candidate.status));
    for (std::size_t j = 0; j < candidate.segments.size(); ++j) {
      const auto & a = candidate.path[j];
      const auto & b = candidate.path[j+1];
      const auto color = ImGui::GetColorU32(PathColor(candidate.segments[j]));
      draw.AddLine(screen(a.x,a.y),screen(b.x,b.y),color,width);
    }
    if (candidate.limit) draw.AddCircleFilled(screen(candidate.limit->x,candidate.limit->y),3*scale,status_color,12);
  }
  const auto fill = IM_COL32(19,82,146,255);
  draw.AddTriangleFilled({origin.x,origin.y-8*scale},{origin.x-5*scale,origin.y+5*scale},{origin.x+5*scale,origin.y+5*scale},fill);
  draw.AddTriangle({origin.x,origin.y-8*scale},{origin.x-5*scale,origin.y+5*scale},{origin.x+5*scale,origin.y+5*scale},
    IM_COL32(255,255,255,255),1.2f*scale);
  draw.PopClipRect();
  draw.AddRect(min,max,ImGui::GetColorU32(ImGuiCol_Border),6*scale);
}
}  // namespace

bool DrawSettings(l::Options & options)
{
  ImGui::SeparatorText("Path candidates");
  ImGui::SetNextItemWidth(-1);
  int ground = options.local_ground ? 0 : 1;
  bool changed = ImGui::Combo("##LocalGround",&ground,"Measured ground\0Level height band\0");
  options.local_ground = ground == 0;
  ImGui::SetNextItemWidth(-1);
  changed |= ImGui::SliderInt("##LocalHistory",&options.recent_scans,1,12,"Recent scans: %d");
  ImGui::SetNextItemWidth(-1);
  changed |= ImGui::SliderFloat("##LocalHorizon",&options.horizon_m,2,20,"Horizon: %.1f m");
  ImGui::SetNextItemWidth(-1);
  changed |= ImGui::SliderFloat("##LocalRadius",&options.min_turn_radius_m,1,40,"Turn radius: %.1f m");
  if (ImGui::CollapsingHeader("Braking model")) {
    ImGui::SetNextItemWidth(-1);
    changed |= ImGui::SliderFloat("##LocalSpeed",&options.speed_mps,0,30,"Speed: %.1f m/s");
    ImGui::SetNextItemWidth(-1);
    changed |= ImGui::SliderFloat("##LocalBraking",&options.braking_mps2,.5f,8,"Deceleration: %.1f m/s²");
  }
  return changed;
}

void DrawSnapshot(const l::Snapshot & snapshot, std::uintptr_t texture, float scale)
{
  mapping_ui::DrawGridLegend(scale);
  DrawCanvas(snapshot,texture,scale);
  ImGui::TextDisabled("%zu scans  |  Braking distance %.1f m",snapshot.scans_used,snapshot.braking_distance_m);
  if (!snapshot.preferred) ImGui::TextColored(ui::WarningColor(),"No candidate meets the configured braking distance.");
  constexpr const char * names[]{"Straight","Gentle left","Gentle right","Tight left","Tight right"};
  if (ImGui::BeginTable("Candidate results",3,ImGuiTableFlags_RowBg | ImGuiTableFlags_SizingStretchProp)) {
    for (std::size_t i = 0; i < snapshot.candidates.size(); ++i) {
      const auto & candidate = snapshot.candidates[i];
      ImGui::TableNextRow();
      ImGui::TableNextColumn();
      if (snapshot.preferred == i) ImGui::TextColored(PathColor(l::Status::Observed),"%s *",names[i]);
      else ImGui::TextUnformatted(names[i]);
      ImGui::TableNextColumn();
      ImGui::Text("%.1f m continuous",candidate.observed_m);
      ImGui::TableNextColumn();
      ImGui::TextColored(PathColor(candidate.status),"%s",StatusLabel(candidate.status));
    }
    ImGui::EndTable();
  }
}
}  // namespace lidar_viewer::local_driving_ui
