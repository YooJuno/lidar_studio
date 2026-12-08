#include "../odometry_internal.hpp"

#ifdef LIDAR_STUDIO_HAS_LOAM
#include <loam/loam.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <deque>
#include <map>
#endif

namespace lidar_viewer::mapping {

bool HasLoam()
{
#ifdef LIDAR_STUDIO_HAS_LOAM
  return true;
#else
  return false;
#endif
}

#ifdef LIDAR_STUDIO_HAS_LOAM
namespace {
using Point=Eigen::Vector3d;
using Features=loam::LoamFeatures<Point>;

Features FeaturesByRing(const FrameData & scan)
{
  std::map<std::uint16_t,std::vector<Point>> rings;
  for (std::size_t i=0;i<scan.points.size();++i) {
    const auto & p=scan.points[i];
    if (scan.point_rings[i]<256) rings[scan.point_rings[i]].emplace_back(p.x,p.y,p.z);
  }
  Features result;
  loam::FeatureExtractionParams options;
  options.edge_feat_threshold=.12;
  options.planar_feat_threshold=.08;
  for (auto & [ring,points]:rings) {
    (void)ring;
    if (points.size()<60) continue;
    const auto azimuth=[](const Point & p) {return std::atan2(p.y(),p.x());};
    std::sort(points.begin(),points.end(),[&](const Point & a,const Point & b) {return azimuth(a)<azimuth(b);});
    // Adjacent returns at the same angle would bias curvature and occlusion checks.
    points.erase(std::unique(points.begin(),points.end(),[&](const Point & a,const Point & b) {
      return std::abs(azimuth(a)-azimuth(b))<1e-5;
    }),points.end());
    if (points.size()<60) continue;
    const auto features=loam::extractFeatures<loam::ParenAccessor>(
      points,loam::LidarParams(1,points.size(),.2,100.),options);
    result.edge_points.insert(result.edge_points.end(),features.edge_points.begin(),features.edge_points.end());
    result.planar_points.insert(result.planar_points.end(),features.planar_points.begin(),features.planar_points.end());
  }
  return result;
}
}

MethodResult EstimateLoam(const std::vector<FrameHandle> & frames,std::size_t first_frame,
  const Options & options,Progress & progress)
{
  MethodResult result{};
  result.method=Method::Loam;
  PreviewPublisher preview(frames,options,progress);
  loam::Pose3d pose,delta;
  std::deque<Features> keyframes;
  Features target;
  loam::RegistrationParams registration;
  registration.max_iterations=std::min(10,options.iterations);
  registration.max_edge_neighbor_dist=options.match_distance_m;
  registration.max_plane_neighbor_dist=options.match_distance_m;
  registration.min_associations=45;
  const auto base=progress.completed.load();
  bool had_rings=false;
  for (std::size_t i=0;i<frames.size() && !progress.cancel.load();++i) {
    progress.completed.store(base+i);
    ScanResult row;
    row.frame=first_frame+i;
    const auto scan=LoadFramePoints(frames[i]);
    row.timestamp_ns=scan.acquisition_timestamp_ns ? scan.acquisition_timestamp_ns : scan.timestamp_ns;
    if (scan.point_rings.size()!=scan.points.size() || scan.point_rings.empty()) {
      row.status=Status::Unreadable;
      result.scans.push_back(std::move(row));
      continue;
    }
    had_rings=true;
    const auto started=std::chrono::steady_clock::now();
    auto features=FeaturesByRing(scan);
    if (features.edge_points.size()+features.planar_points.size()<60 || features.planar_points.size()<5) {
      row.status=Status::Sparse;
      result.scans.push_back(std::move(row));
      continue;
    }
    auto estimate=pose;
    row.status=Status::Seed;
    if (!keyframes.empty()) {
      const auto guess=pose.compose(delta);
      const auto detail=std::make_shared<loam::RegistrationDetail>();
      estimate=loam::registerFeatures<loam::ParenAccessor>(features,target,guess,registration,detail);
      const auto correction=guess.inverse().compose(estimate);
      if (detail->termination_type==loam::RegistrationDetail::INSUFFICIENT_ASSOCIATIONS ||
          !estimate.translation.allFinite() || !estimate.rotation.coeffs().allFinite())
        row.status=Status::LowOverlap;
      else if (correction.translation.norm()>2*options.match_distance_m ||
          Eigen::AngleAxisd(correction.rotation).angle()>.65)
        row.status=Status::ExcessMotion;
      else row.status=Status::Registered;
      row.registration_ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-started).count();
    }
    if (row.status==Status::Seed || row.status==Status::Registered) {
      row.pose=OdometryPose(estimate.translation,estimate.rotation);
      delta=pose.inverse().compose(estimate);
      pose=estimate;
      for (auto & p:features.edge_points) p=pose.rotation*p+pose.translation;
      for (auto & p:features.planar_points) p=pose.rotation*p+pose.translation;
      keyframes.push_back(std::move(features));
      if (keyframes.size()>4) keyframes.pop_front();
      target.edge_points.clear();
      target.planar_points.clear();
      for (const auto & f:keyframes) {
        target.edge_points.insert(target.edge_points.end(),f.edge_points.begin(),f.edge_points.end());
        target.planar_points.insert(target.planar_points.end(),f.planar_points.begin(),f.planar_points.end());
      }
    } else delta=loam::Pose3d{};
    result.scans.push_back(std::move(row));
    preview.Update(result,result.scans.size());
  }
  progress.completed.store(base+result.scans.size());
  if (!had_rings && !progress.cancel.load()) throw std::runtime_error("LOAM needs scan-line or ring IDs");
  return result;
}
#else
MethodResult EstimateLoam(const std::vector<FrameHandle> &,std::size_t,const Options &,Progress &)
{
  throw std::runtime_error("LOAM features are unavailable in this build");
}
#endif

}  // namespace lidar_viewer::mapping
