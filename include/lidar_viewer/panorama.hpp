#pragma once

#include "lidar_viewer/data_io.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <optional>

namespace lidar_viewer
{
// At the fitted width, neighbouring headings overlap by 10 degrees. The
// shader can draw each return in the nearest sector and one adjacent sector.
inline constexpr float kDefaultPanoramaSectorFovDeg = 100.f;
inline constexpr float kMaxPanoramaSectorFovDeg = 180.f;

// Spherical range view: front in the middle, +Y to the left.
// Uses measured elevation, never an invented laser/ring ID. No sensor model
// or uniform vertical channel spacing is assumed.
struct PanoramaView
{
  float center_deg{0}, elevation_deg{-10}, horizontal_fov{360}, vertical_fov{40};
  float sector_horizontal_fov{kDefaultPanoramaSectorFovDeg};
  float range_max{80};
  int color_mode{0}; // Distance / existing point colors.
  bool initialized{false};
  bool four_views{false};

  float HorizontalFov() const {return four_views ? sector_horizontal_fov : horizontal_fov;}
};

struct PanoramaSector
{
  const char * name;
  float bearing_deg;
  bool right, lower;
};

// Bearing order matches the point shader's 90-degree heading assignment.
inline constexpr std::array<PanoramaSector, 4> kPanoramaSectors{{
  {"Front", 0, false, false}, {"Right", 90, true, true},
  {"Rear", 180, true, false}, {"Left", -90, false, true},
}};

struct PanoramaAngles {float bearing, elevation, range;};
inline float WrapDegrees(float angle) {return std::remainder(angle,360.f);}

// Positive Align yaw rotates +X toward +Y, decreasing screen bearing.
// Shift the view center the other way when projecting original sensor points.
inline PanoramaView PanoramaSensorView(PanoramaView view, float yaw_deg)
{
  view.center_deg = WrapDegrees(view.center_deg + yaw_deg);
  return view;
}

inline std::optional<PanoramaAngles> SensorAngles(Vec3 point)
{
  if(!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) return {};
  const float range=std::hypot(std::hypot(point.x,point.y),point.z);
  if(!std::isfinite(range) || range<=.05f) return {};
  return PanoramaAngles{-std::atan2(point.y,point.x)*180/kPi,
    std::atan2(point.z,std::hypot(point.x,point.y))*180/kPi,range};
}

// Screen fractions with Y down. Edges can extend outside the viewport.
struct PanoramaBoxRect { float left, top, right, bottom; };
struct PanoramaBoxProjection
{
  std::array<PanoramaBoxRect, 2> rects{};
  std::size_t count{};
};

struct PanoramaBoxAngles {float bearing, left, right, low, high;};

inline std::optional<PanoramaBoxAngles> MeasurePanoramaBox(
  const std::array<Vec3, 8> & sensor_corners, Vec3 sensor_center)
{
  const auto center = SensorAngles(sensor_center);
  if (!center || (sensor_center.x == 0 && sensor_center.y == 0)) return {};

  float left = 180, right = -180, low = 90, high = -90;
  for (const auto & corner : sensor_corners) {
    const auto angles = SensorAngles(corner);
    if (!angles || (corner.x == 0 && corner.y == 0)) return {};
    const float bearing = WrapDegrees(angles->bearing - center->bearing);
    left = std::min(left, bearing);
    right = std::max(right, bearing);
    low = std::min(low, angles->elevation);
    high = std::max(high, angles->elevation);
  }
  // A box surrounding the vertical sensor axis has no bounded bearing interval.
  if (left >= right || right - left >= 180) return {};

  // The elevation along a straight edge can peak between its corners. The
  // stationary point of atan2(z(t), hypot(x(t), y(t))) solves a linear equation.
  for (unsigned i = 0; i < sensor_corners.size(); ++i) {
    const auto & a = sensor_corners[i];
    for (const unsigned bit : {1u, 2u, 4u}) {
      if (i & bit) continue;
      const auto & b = sensor_corners[i | bit];
      const double dx = static_cast<double>(b.x) - a.x, dy = static_cast<double>(b.y) - a.y;
      const double dz = static_cast<double>(b.z) - a.z;
      const double dot = a.x*dx + a.y*dy;
      const double denominator = dz*dot - a.z*(dx*dx + dy*dy);
      if (denominator == 0) continue;
      const double xy_squared = static_cast<double>(a.x)*a.x + static_cast<double>(a.y)*a.y;
      const double t = (a.z*dot - dz*xy_squared) / denominator;
      if (t <= 0 || t >= 1) continue;
      const float elevation = static_cast<float>(
        std::atan2(a.z + t*dz, std::hypot(a.x + t*dx, a.y + t*dy)) * 180 / kPi);
      low = std::min(low, elevation);
      high = std::max(high, elevation);
    }
  }

  return PanoramaBoxAngles{center->bearing, left, right, low, high};
}

inline PanoramaBoxProjection ProjectPanoramaBox(const PanoramaView & view, const PanoramaBoxAngles & box)
{
  const float horizontal_fov = view.HorizontalFov();
  if (!std::isfinite(view.center_deg) || !std::isfinite(view.elevation_deg) ||
    !(horizontal_fov >= 2 && horizontal_fov <= 360) ||
    !(view.vertical_fov >= 2 && view.vertical_fov <= 180)) return {};
  const float top = .5f - (box.high - view.elevation_deg) / view.vertical_fov;
  const float bottom = .5f - (box.low - view.elevation_deg) / view.vertical_fov;
  if (top >= bottom || top >= 1 || bottom <= 0) return {};
  const float offset = WrapDegrees(box.bearing - view.center_deg);
  PanoramaBoxProjection result;
  for (const float turn : {-360.f, 0.f, 360.f}) {
    const float x_min = .5f + (box.left + offset + turn) / horizontal_fov;
    const float x_max = .5f + (box.right + offset + turn) / horizontal_fov;
    // A span below 180 degrees can intersect a 360-degree view at most twice.
    if (x_min < 1 && x_max > 0 && x_min < x_max) {
      result.rects[result.count++] = {x_min, top, x_max, bottom};
    }
  }
  return result;
}

inline PanoramaBoxProjection ProjectPanoramaBox(const PanoramaView & view,
  const std::array<Vec3, 8> & sensor_corners, Vec3 sensor_center)
{
  const auto box = MeasurePanoramaBox(sensor_corners, sensor_center);
  return box ? ProjectPanoramaBox(view, *box) : PanoramaBoxProjection{};
}

inline void ClampPanorama(PanoramaView & view)
{
  view.center_deg=WrapDegrees(view.center_deg);
  view.horizontal_fov=std::clamp(view.horizontal_fov,2.f,360.f);
  view.sector_horizontal_fov=std::clamp(view.sector_horizontal_fov,2.f,kMaxPanoramaSectorFovDeg);
  view.vertical_fov=std::clamp(view.vertical_fov,2.f,180.f);
  const float limit=90-view.vertical_fov*.5f;
  view.elevation_deg=std::clamp(view.elevation_deg,-limit,limit);
}
inline void FitPanorama(PanoramaView & view,const std::vector<KittiPoint> & points,float ground_offset=0)
{
  double lowest=1,highest=-1;
  constexpr double min_range=.05f,max_range=std::numeric_limits<float>::max();
  for(const auto & p:points) {
    const double x=p.x,y=p.y,z=p.z+ground_offset;
    const double squared_range=x*x+y*y+z*z;
    if(!(squared_range>min_range*min_range && squared_range<=max_range*max_range)) continue;
    // Elevation is monotonic in z/range. Find the two extrema before taking angles.
    const double sine=z/std::sqrt(squared_range);
    lowest=std::min(lowest,sine);
    highest=std::max(highest,sine);
  }
  if(lowest>highest) return;
  const float low=static_cast<float>(std::asin(std::clamp(lowest,-1.,1.))*180/kPi);
  const float high=static_cast<float>(std::asin(std::clamp(highest,-1.,1.))*180/kPi);
  if (view.four_views) view.sector_horizontal_fov=kDefaultPanoramaSectorFovDeg;
  else {view.center_deg=0;view.horizontal_fov=360;}
  view.elevation_deg=(low+high)*.5f;
  view.vertical_fov=std::clamp(high-low+4.f,6.f,180.f);
  view.initialized=true;ClampPanorama(view);
}
inline void PanPanorama(PanoramaView & view,float dx_fraction,float dy_fraction)
{
  if (!view.four_views) view.center_deg-=dx_fraction*view.horizontal_fov;
  view.elevation_deg+=dy_fraction*view.vertical_fov;ClampPanorama(view);
}
inline void ZoomPanorama(PanoramaView & view,float factor,float x_ndc,float y_ndc)
{
  const float v=view.vertical_fov;
  if (view.four_views) {
    const float h=view.sector_horizontal_fov;
    // Stop both axes at the first limit so even the last step preserves the ratio.
    factor=std::clamp(factor,std::max(2.f/h,2.f/v),std::min(kMaxPanoramaSectorFovDeg/h,180.f/v));
    view.sector_horizontal_fov=h*factor;
    view.vertical_fov=v*factor;
  } else {
    const float h=view.horizontal_fov;
    view.horizontal_fov=std::clamp(h*factor,2.f,360.f);
    view.vertical_fov=std::clamp(v*factor,2.f,180.f);
    view.center_deg+=x_ndc*(h-view.horizontal_fov)*.5f;
  }
  view.elevation_deg+=y_ndc*(v-view.vertical_fov)*.5f;ClampPanorama(view);
}
} // namespace lidar_viewer
