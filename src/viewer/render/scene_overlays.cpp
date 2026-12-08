#include "scene_overlays.hpp"

#include "lidar_viewer/dataset.hpp"
#include "lidar_viewer/ui_theme.hpp"
#include "panorama_palette.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <optional>

namespace lidar_viewer::rendering
{
std::array<Vec3, 8> ObjectBoxCorners(const lidar_viewer::algorithms::BoundingBox3D & bounds,
  const lidar_viewer::algorithms::OrientedBox3D & oriented)
{
  const auto corner=[&](float x,float y,float z) {
    return oriented.valid ? oriented.center+oriented.axis_x*(x*oriented.half_length)+oriented.axis_y*(y*oriented.half_width)+
      Vec3{0,0,(z<0 ? oriented.min_z : oriented.max_z)-oriented.center.z} :
      Vec3{x<0 ? bounds.min.x : bounds.max.x,y<0 ? bounds.min.y : bounds.max.y,z<0 ? bounds.min.z : bounds.max.z};
  };
  return {corner(-1,-1,-1), corner(1,-1,-1), corner(-1,1,-1), corner(1,1,-1),
    corner(-1,-1,1), corner(1,-1,1), corner(-1,1,1), corner(1,1,1)};
}

std::pair<Color, Color> DetectionClassColors(int class_id)
{
  if(ui::IsLight()) {
    switch(class_id) {
      case lidar_viewer::algorithms::DetectionClassCar:
        return {{.04f,.38f,.62f,.08f},{.02f,.35f,.55f,1}};
      case lidar_viewer::algorithms::DetectionClassBus:
        return {{.64f,.36f,.04f,.08f},{.55f,.29f,.03f,1}};
      case lidar_viewer::algorithms::DetectionClassTruck:
        return {{.76f,.23f,.14f,.08f},{.68f,.16f,.09f,1}};
      case lidar_viewer::algorithms::DetectionClassPerson:
        return {{.06f,.48f,.23f,.08f},{.04f,.39f,.17f,1}};
      case lidar_viewer::algorithms::DetectionClassCyclist:
        return {{.58f,.45f,.03f,.08f},{.46f,.34f,.01f,1}};
      case lidar_viewer::algorithms::DetectionClassTree:
        return {{.08f,.42f,.14f,.08f},{.05f,.34f,.10f,1}};
      default:return {{.59f,.20f,.55f,.08f},{.51f,.12f,.47f,1}};
    }
  }
  switch (class_id) {
    case lidar_viewer::algorithms::DetectionClassCar:
      return {{0.12f, 0.72f, 1.00f, 0.14f}, {0.12f, 0.84f, 1.00f, 0.92f}};
    case lidar_viewer::algorithms::DetectionClassBus:
      return {{1.00f, 0.52f, 0.08f, 0.16f}, {1.00f, 0.66f, 0.14f, 0.94f}};
    case lidar_viewer::algorithms::DetectionClassTruck:
      return {{0.84f, 0.24f, 0.18f, 0.16f}, {0.96f, 0.34f, 0.28f, 0.94f}};
    case lidar_viewer::algorithms::DetectionClassPerson:
      return {{0.28f, 0.92f, 0.46f, 0.16f}, {0.38f, 1.00f, 0.54f, 0.94f}};
    case lidar_viewer::algorithms::DetectionClassCyclist:
      return {{0.98f, 0.90f, 0.20f, 0.16f}, {1.00f, 0.96f, 0.32f, 0.94f}};
    case lidar_viewer::algorithms::DetectionClassTree:
      return {{0.16f, 0.58f, 0.22f, 0.16f}, {0.24f, 0.78f, 0.30f, 0.94f}};
    default:
      return {{0.86f, 0.30f, 0.82f, 0.14f}, {0.94f, 0.42f, 0.90f, 0.92f}};
  }
}

namespace
{
float PanoramaGridStep(float degrees_per_tick)
{
  for (const float step : {.5f, 1.f, 2.f, 5.f, 10.f, 15.f, 30.f, 45.f, 90.f}) {
    if (step >= degrees_per_tick) return step;
  }
  return 90.f;
}

lidar_viewer::UiRect PanoramaPaneRect(lidar_viewer::UiRect canvas, const lidar_viewer::PanoramaSector & sector)
{
  canvas.w *= .5f;
  canvas.h *= .5f;
  if (sector.right) canvas.x += canvas.w;
  if (sector.lower) canvas.y += canvas.h;
  return canvas;
}

void DrawPanoramaSectors(ImDrawList & draw, const PanoramaOverlay & overlay)
{
  const auto & canvas = overlay.viewport;
  const float scale = overlay.scale;
  const auto & panorama = overlay.view;
  const ImU32 grid = ImGui::ColorConvertFloat4ToU32(ui::GridColor());
  const ImU32 border = ImGui::GetColorU32(ImGuiCol_Border);
  const ImU32 text = ImGui::GetColorU32(ImGuiCol_Text);
  const ImU32 background = ImGui::ColorConvertFloat4ToU32(ui::OverlayBackground());
  draw.AddLine({canvas.x+canvas.w*.5f,canvas.y}, {canvas.x+canvas.w*.5f,canvas.y+canvas.h}, border);
  draw.AddLine({canvas.x,canvas.y+canvas.h*.5f}, {canvas.x+canvas.w,canvas.y+canvas.h*.5f}, border);
  for (const auto & sector : lidar_viewer::kPanoramaSectors) {
    const auto pane = PanoramaPaneRect(canvas,sector);
    const float right = pane.x+pane.w, bottom = pane.y+pane.h;
    const float title_y = pane.y+(!sector.lower && canvas.w>300*scale ? 55.f : 8.f)*scale;
    const auto size = ImGui::CalcTextSize(sector.name);
    draw.PushClipRect({pane.x,pane.y}, {right,bottom}, true);
    if (overlay.show_grid && title_y + size.y + 8*scale < bottom) {
      const float center = pane.x+pane.w*.5f;
      draw.AddLine({center,title_y+size.y+8*scale}, {center,bottom}, grid);
      const float y = pane.y+pane.h*(.5f+panorama.elevation_deg/panorama.vertical_fov);
      if (y > title_y+size.y+8*scale && y < bottom-8*scale)
        draw.AddLine({pane.x,y}, {right,y}, grid);
    }
    draw.AddRectFilled({pane.x+7*scale,title_y}, {pane.x+size.x+19*scale,title_y+size.y+6*scale},
      background, 4*scale);
    draw.AddText({pane.x+13*scale,title_y+3*scale}, text, sector.name);
    if (!lidar_viewer::PanoramaSectorOverlapsCoverage(panorama,sector,overlay.yaw_deg)) {
      const char * message = "Outside fitted scan";
      const auto message_size = ImGui::CalcTextSize(message);
      if (pane.w > message_size.x+16*scale && pane.h > 130*scale) {
        const ImVec2 min{pane.x+(pane.w-message_size.x)*.5f-6*scale,
          pane.y+(pane.h-message_size.y)*.5f-3*scale};
        draw.AddRectFilled(min,{min.x+message_size.x+12*scale,min.y+message_size.y+6*scale},
          background,4*scale);
        draw.AddText({min.x+6*scale,min.y+3*scale},ImGui::GetColorU32(ImGuiCol_TextDisabled),message);
      }
    }
    draw.PopClipRect();
  }
}

void DrawDetectionBadge(ImDrawList & draw, float scale, bool show_speed,
  const lidar_viewer::algorithms::Detection & detection, const lidar_viewer::ObjectTrack * track,
  const lidar_viewer::UiRect & canvas, const ImVec4 & bounds, std::vector<ImVec4> & labels)
{
  char text[160];
  const char * name = lidar_viewer::algorithms::DetectionClassName(detection.class_id);
  if (track) {
    const auto id = static_cast<unsigned long long>(track->id);
    if (track->predicted) std::snprintf(text,sizeof(text),"%s #%llu est.",name,id);
    else std::snprintf(text,sizeof(text),"%s #%llu %.2f%s",name,id,detection.confidence,
      track->low_confidence_update ? " weak" : track->confirmed ? "" : " new");
    if (show_speed && track->confirmed) {
      const auto length = std::strlen(text);
      std::snprintf(text+length,sizeof(text)-length," | %.1f m/s",std::hypot(track->velocity.x,track->velocity.y));
    }
  } else std::snprintf(text,sizeof(text),"%s %.2f",name,detection.confidence);
  const auto size = ImGui::CalcTextSize(text);
  const float pad_x = 7*scale, pad_y = 4*scale, gap = 6*scale;
  if (size.x+2*pad_x>canvas.w) return;
  const float above = bounds.y-size.y-pad_y-gap;
  const ImVec2 a{std::clamp((bounds.x+bounds.z-size.x)*.5f,canvas.x+pad_x,canvas.x+canvas.w-size.x-pad_x),
    above>=canvas.y+pad_y ? above : bounds.w+pad_y+gap};
  const ImVec4 rectangle{a.x-pad_x,a.y-pad_y,a.x+size.x+pad_x,a.y+size.y+pad_y};
  if (rectangle.x<canvas.x || rectangle.z>canvas.x+canvas.w ||
      rectangle.y<canvas.y || rectangle.w>canvas.y+canvas.h) return;
  if (std::any_of(labels.begin(),labels.end(),[&](const ImVec4 & other) {
      return rectangle.x<other.z+3 && rectangle.z>other.x-3 && rectangle.y<other.w+3 && rectangle.w>other.y-3;
    })) return;
  labels.push_back(rectangle);
  const auto color = DetectionClassColors(detection.class_id).second;
  const ImVec2 badge_min{rectangle.x,rectangle.y}, badge_max{rectangle.z,rectangle.w};
  const auto accent = ImGui::ColorConvertFloat4ToU32({color.r,color.g,color.b,1});
  draw.AddRectFilled(badge_min,badge_max,ImGui::ColorConvertFloat4ToU32(ui::DetectionLabelBackground()),3*scale);
  draw.AddRect(badge_min,badge_max,accent,3*scale,0,scale);
  draw.AddRectFilled({rectangle.x,rectangle.y+3*scale},{rectangle.x+3*scale,rectangle.w-3*scale},accent);
  draw.AddText(a,ImGui::ColorConvertFloat4ToU32(ui::DetectionLabelText()),text);
}

void DrawPanoramaDetections(ImDrawList & draw, const PanoramaOverlay & overlay)
{
  if (!overlay.objects || overlay.objects->detections.empty()) return;
  const auto & canvas = overlay.viewport;
  if (canvas.w<=0 || canvas.h<=0) return;
  const auto & objects = *overlay.objects;
  const float scale = overlay.scale;
  const auto & panorama = overlay.view;
  const auto & sectors = lidar_viewer::kPanoramaSectors;
  const auto pane_count = panorama.four_views ? sectors.size() : 1;
  std::array<lidar_viewer::UiRect, 4> panes;
  std::array<lidar_viewer::PanoramaView, 4> projections;
  std::array<std::vector<ImVec4>, 4> labels;
  for (std::size_t i = 0; i < pane_count; ++i) {
    auto view = panorama;
    panes[i] = canvas;
    if (panorama.four_views) {
      view.center_deg = sectors[i].bearing_deg;
      panes[i] = PanoramaPaneRect(canvas,sectors[i]);
    }
    projections[i] = lidar_viewer::PanoramaSensorView(view,overlay.yaw_deg);
  }
  for (std::size_t index=0;index<objects.detections.size();++index) {
    const auto & detection = objects.detections[index];
    const auto * track = index<objects.tracks.size() && objects.tracks[index].id ?
      &objects.tracks[index] : nullptr;
    auto corners = ObjectBoxCorners(detection.bounds,detection.oriented_bounds);
    const auto center = (corners.front()+corners.back())*.5f;
    // Measure in sensor coordinates once and project into the yaw-aligned panes.
    for (auto & corner:corners) corner=overlay.sensor_frame.InverseTransform(corner);
    const auto angles = lidar_viewer::MeasurePanoramaBox(corners,overlay.sensor_frame.InverseTransform(center));
    if (!angles) continue;
    auto color = DetectionClassColors(detection.class_id).second;
    if (track && track->predicted) color.a *= .75f;
    const auto accent = ImGui::ColorConvertFloat4ToU32({color.r,color.g,color.b,color.a});
    for (std::size_t pane_index = 0; pane_index < pane_count; ++pane_index) {
      const auto projection = lidar_viewer::ProjectPanoramaBox(projections[pane_index],*angles);
      if (!projection.count) continue;
      const auto & pane = panes[pane_index];
      const auto screen = [&pane](float x, float y) {
        return ImVec2{pane.x+x*pane.w,pane.y+y*pane.h};
      };
      draw.PushClipRect(screen(0,0),screen(1,1),true);
      float widest = 0;
      ImVec4 label_bounds{};
      for (std::size_t i=0;i<projection.count;++i) {
        const auto & rect = projection.rects[i];
        const auto a = screen(rect.left,rect.top), b = screen(rect.right,rect.bottom);
        draw.AddRect(a,b,IM_COL32(0,0,0,150),0,0,3*scale);
        draw.AddRect(a,b,accent,0,0,1.5f*scale);
        const auto visible_min = screen(std::max(0.f,rect.left),std::max(0.f,rect.top));
        const auto visible_max = screen(std::min(1.f,rect.right),std::min(1.f,rect.bottom));
        if (visible_max.x-visible_min.x>widest) {
          widest = visible_max.x-visible_min.x;
          label_bounds = {visible_min.x,visible_min.y,visible_max.x,visible_max.y};
        }
      }
      if (widest>0) DrawDetectionBadge(draw,scale,objects.tracking.show_speed,detection,track,pane,label_bounds,labels[pane_index]);
      draw.PopClipRect();
    }
  }
}

std::optional<ImVec4> VisibleDetectionBounds(const lidar_viewer::algorithms::Detection & detection,
  const Matrix4 & mvp, const lidar_viewer::UiRect & canvas)
{
  using ClipPoint = std::array<double,4>;
  constexpr unsigned plane_count=6;
  const auto distance=[](const ClipPoint & point, unsigned plane) {
    return point[3]+(plane%2==0 ? point[plane/2] : -point[plane/2]);
  };
  const auto corners=ObjectBoxCorners(detection.bounds,detection.oriented_bounds);
  std::array<ClipPoint,8> clip;
  std::array<unsigned,8> outside{};
  unsigned outside_every_corner=(1u<<plane_count)-1;
  unsigned outside_any_corner=0;
  for (std::size_t i=0;i<corners.size();++i) {
    const auto & m=mvp;
    const double x=corners[i].x,y=corners[i].y,z=corners[i].z;
    for (std::size_t row=0;row<4;++row) {
      clip[i][row]=m[row]*x+m[row+4]*y+m[row+8]*z+m[row+12];
      if (!std::isfinite(clip[i][row])) return std::nullopt;
    }
    for (unsigned plane=0;plane<plane_count;++plane)
      if (distance(clip[i],plane)<0) outside[i]|=1u<<plane;
    outside_every_corner&=outside[i];
    outside_any_corner|=outside[i];
  }
  if (outside_every_corner) return std::nullopt;

  ImVec4 bounds{canvas.x+canvas.w,canvas.y+canvas.h,canvas.x,canvas.y};
  const auto include=[&](const ClipPoint & a, const ClipPoint & b, double t) {
    const double w=a[3]+t*(b[3]-a[3]);
    if (w<=1e-5) return;
    const auto x=static_cast<float>(std::clamp((a[0]+t*(b[0]-a[0]))/w,-1.,1.));
    const auto y=static_cast<float>(std::clamp((a[1]+t*(b[1]-a[1]))/w,-1.,1.));
    const float px=canvas.x+(x+1)*.5f*canvas.w,py=canvas.y+(1-y)*.5f*canvas.h;
    bounds.x=std::min(bounds.x,px);bounds.z=std::max(bounds.z,px);
    bounds.y=std::min(bounds.y,py);bounds.w=std::max(bounds.w,py);
  };
  for (std::size_t i=0;i<clip.size();++i)
    if (!outside[i]) include(clip[i],clip[i],0);

  // Project only the visible part of each box edge. This also finds edges
  // that cross the view when neither endpoint is on-screen.
  if (outside_any_corner) {
    for (unsigned i=0;i<clip.size();++i) for (unsigned axis:{1u,2u,4u}) {
      if (i&axis) continue;
      const unsigned j=i|axis;
      const unsigned planes=outside[i]|outside[j];
      if (!planes || (outside[i]&outside[j])) continue;
      double begin=0,end=1;
      for (unsigned plane=0;plane<plane_count;++plane) {
        const unsigned bit=1u<<plane;
        if (!(planes&bit)) continue;
        const double a=distance(clip[i],plane),b=distance(clip[j],plane);
        const double t=a/(a-b);
        if (outside[i]&bit) begin=std::max(begin,t);
        else end=std::min(end,t);
      }
      if (begin>end) continue;
      if (outside[i]) include(clip[i],clip[j],begin);
      if (outside[j]) include(clip[i],clip[j],end);
    }
  }
  if (bounds.x>=bounds.z || bounds.y>=bounds.w) return std::nullopt;
  return bounds;
}
}  // namespace

void DrawPanoramaOverlay(ImDrawList & draw, const PanoramaOverlay & overlay)
{
  const auto & view = overlay.viewport;
  const float scale = overlay.scale;
  const auto & panorama = overlay.view;
  if (panorama.four_views) DrawPanoramaSectors(draw,overlay);
  if (view.w <= 300 * scale || view.h <= 150 * scale) {
    DrawPanoramaDetections(draw,overlay);
    return;
  }
  const float right = view.x + view.w;
  const float bottom = view.y + view.h;
  const ImU32 text_color = ImGui::GetColorU32(ImGuiCol_Text);
  const ImU32 background = ImGui::ColorConvertFloat4ToU32(ui::OverlayBackground());
  draw.PushClipRect({view.x, view.y}, {right, bottom}, true);

  if (overlay.show_grid && !panorama.four_views) {
    const ImU32 grid = ImGui::ColorConvertFloat4ToU32(ui::GridColor());
    const float axis_y = bottom - 25 * scale;
    draw.AddRectFilled({view.x, axis_y}, {right, bottom}, background);
    const float half_width = panorama.horizontal_fov * .5f;
    const float hstep = PanoramaGridStep(panorama.horizontal_fov * 86 * scale / view.w);
    float last_label_end = view.x;
    for (float angle = std::ceil((panorama.center_deg - half_width) / hstep) * hstep;
         angle < panorama.center_deg + half_width; angle += hstep) {
      const float x = view.x + view.w * (.5f + (angle - panorama.center_deg) / panorama.horizontal_fov);
      draw.AddLine({x, view.y + 54 * scale}, {x, axis_y + 3 * scale}, grid);
      const float azimuth = -lidar_viewer::WrapDegrees(angle);
      char label[32];
      if (azimuth == 0) std::snprintf(label, sizeof(label), "Front");
      else if (azimuth == 90) std::snprintf(label, sizeof(label), "Left");
      else if (azimuth == -90) std::snprintf(label, sizeof(label), "Right");
      else if (std::abs(azimuth) == 180) std::snprintf(label, sizeof(label), "Rear");
      else std::snprintf(label, sizeof(label), "%+.3g°", azimuth);
      const float width = ImGui::CalcTextSize(label).x;
      const float label_x = std::clamp(x - width * .5f, view.x + 6 * scale, right - width - 6 * scale);
      if (label_x < last_label_end) continue;
      draw.AddText({label_x, axis_y + 5 * scale}, text_color, label);
      last_label_end = label_x + width + 8 * scale;
    }
    const float half_height = panorama.vertical_fov * .5f;
    const float vstep = PanoramaGridStep(panorama.vertical_fov * 52 * scale / view.h);
    for (float angle = std::ceil((panorama.elevation_deg - half_height) / vstep) * vstep;
         angle < panorama.elevation_deg + half_height; angle += vstep) {
      const float y = view.y + view.h * (.5f - (angle - panorama.elevation_deg) / panorama.vertical_fov);
      if (y < view.y + 64 * scale || y > axis_y - 18 * scale) continue;
      char label[32];
      std::snprintf(label, sizeof(label), "%+.3g°", angle == 0 ? 0.f : angle);
      const auto size = ImGui::CalcTextSize(label);
      const float label_right = view.x + size.x + 12 * scale;
      draw.AddLine({label_right, y}, {right, y}, grid);
      draw.AddRectFilled({view.x + 2 * scale, y - size.y * .5f - 2 * scale},
        {label_right, y + size.y * .5f + 2 * scale}, background, 3 * scale);
      draw.AddText({view.x + 6 * scale, y - size.y * .5f}, text_color, label);
    }
  }

  DrawPanoramaDetections(draw,overlay);

  if (panorama.color_mode == 0) {
    const float x = right - 198 * scale;
    const float y = view.w >= 475 * scale ? view.y + 12 * scale : bottom - 77 * scale;
    const float width = 180 * scale;
    draw.AddRectFilled({x - 7 * scale, y - 4 * scale}, {x + width + 7 * scale, y + 45 * scale},
      background, 4 * scale);
    draw.AddText({x, y}, text_color, "Distance (m)");
    const float step = width / (IM_ARRAYSIZE(kPanoramaRangeColors) - 1);
    for (int i = 0; i < IM_ARRAYSIZE(kPanoramaRangeColors) - 1; ++i) {
      const auto low = kPanoramaRangeColors[i], high = kPanoramaRangeColors[i + 1];
      draw.AddRectFilledMultiColor({x + i * step, y + 16 * scale}, {x + (i + 1) * step, y + 22 * scale},
        low, high, high, low);
    }
    for (const float fraction : {0.f, .25f, .5f, .75f, 1.f}) {
      // Distance uses a square-root scale in the point shader.
      char label[16];
      std::snprintf(label,sizeof(label),"%.3g",panorama.range_max*fraction*fraction);
      const float at = x + fraction*width;
      const float text_width = ImGui::CalcTextSize(label).x;
      draw.AddLine({at,y+22*scale},{at,y+26*scale},text_color);
      draw.AddText({std::clamp(at-text_width*.5f,x,x+width-text_width),y+27*scale},text_color,label);
    }
  }
  draw.PopClipRect();
}

void DrawDatasetBoxes(ImDrawList & draw, const UiRect & v, const Matrix4 & mvp, const DatasetAnnotations & labels)
{
  draw.PushClipRect({v.x,v.y},{v.x+v.w,v.y+v.h},true);
  for(const auto & annotation:labels.boxes) {
    lidar_viewer::RoiBox box{annotation.class_name,true,annotation.center,annotation.size,annotation.yaw_deg};
    const auto corners=lidar_viewer::RoiCorners(box);std::array<std::optional<ImVec2>,8> screen;
    float top=v.y+v.h,left=v.x+v.w,right=v.x;
    for(std::size_t i=0;i<corners.size();++i) {
      const auto p=corners[i];const auto & m=mvp;const float w=m[3]*p.x+m[7]*p.y+m[11]*p.z+m[15];if(w<=0) continue;
      const float z=(m[2]*p.x+m[6]*p.y+m[10]*p.z+m[14])/w;if(z < -1 || z>1) continue;
      screen[i]=ImVec2{v.x+((m[0]*p.x+m[4]*p.y+m[8]*p.z+m[12])/w+1)*v.w*.5f,
        v.y+(1-(m[1]*p.x+m[5]*p.y+m[9]*p.z+m[13])/w)*v.h*.5f};
      top=std::min(top,screen[i]->y);left=std::min(left,screen[i]->x);right=std::max(right,screen[i]->x);
    }
    const ImU32 color=ImGui::ColorConvertFloat4ToU32(ui::InfoColor());
    for(unsigned i=0;i<8;++i) for(unsigned bit:{1u,2u,4u}) if(!(i&bit) && screen[i] && screen[i|bit]) draw.AddLine(*screen[i],*screen[i|bit],color,1.5f);
    if(left<=right) draw.AddText({std::max(v.x+4,(left+right-ImGui::CalcTextSize(box.name.c_str()).x)*.5f),std::max(v.y+4,top-20)},color,box.name.c_str());
  }
  draw.PopClipRect();
}

void DrawDetectionLabels(ImDrawList & draw, const UiRect & canvas, float scale, const Matrix4 & mvp,
  const DetectionOverlay & objects)
{
  if (canvas.w<=0 || canvas.h<=0) return;
  // Scene labels belong below dialogs and panels, even when their 3D anchor
  // projects behind an open About/settings window.
  draw.PushClipRect({canvas.x,canvas.y},{canvas.x+canvas.w,canvas.y+canvas.h},true);
  std::vector<ImVec4> labels;
  for (std::size_t index=0;index<objects.detections.size();++index) {
    const auto & detection=objects.detections[index];
    const auto * track=index<objects.tracks.size() && objects.tracks[index].id ? &objects.tracks[index] : nullptr;
    if (track && objects.tracking.show_trails && track->trail.size()>1) {
      std::optional<ImVec2> previous;
      for (const auto & point:track->trail) {
        const auto & matrix=mvp;
        const float w=matrix[3]*point.x+matrix[7]*point.y+matrix[11]*point.z+matrix[15];
        const float depth=(matrix[2]*point.x+matrix[6]*point.y+matrix[10]*point.z+matrix[14])/std::max(w,1e-8f);
        if (w<=1e-5f || depth < -1 || depth>1) {previous.reset();continue;}
        const ImVec2 p{canvas.x+((matrix[0]*point.x+matrix[4]*point.y+matrix[8]*point.z+matrix[12])/w+1)*.5f*canvas.w,
          canvas.y+(1-(matrix[1]*point.x+matrix[5]*point.y+matrix[9]*point.z+matrix[13])/w)*.5f*canvas.h};
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || std::abs(p.x)>1e6f || std::abs(p.y)>1e6f) {previous.reset();continue;}
        if (previous) {const auto color=DetectionClassColors(detection.class_id).second;
          draw.AddLine(*previous,p,ImGui::ColorConvertFloat4ToU32({color.r,color.g,color.b,.65f}),1.5f);}
        previous=p;
      }
    }
    if (const auto bounds=VisibleDetectionBounds(detection,mvp,canvas))
      DrawDetectionBadge(draw,scale,objects.tracking.show_speed,detection,track,canvas,*bounds,labels);
  }
  draw.PopClipRect();
}
}  // namespace lidar_viewer::rendering
