#include "../odometry_internal.hpp"

#ifdef LIDAR_STUDIO_HAS_KISS_ICP
#include <kiss_icp/pipeline/KissICP.hpp>
#include <tbb/task_arena.h>
#include <algorithm>
#include <chrono>
#include <cmath>
#endif

namespace lidar_viewer::mapping {

bool HasKissIcp()
{
#ifdef LIDAR_STUDIO_HAS_KISS_ICP
  return true;
#else
  return false;
#endif
}

#ifdef LIDAR_STUDIO_HAS_KISS_ICP
MethodResult EstimateKissIcp(const std::vector<FrameHandle> & frames, std::size_t first_frame,
  const Options & options, Progress & progress)
{
  kiss_icp::pipeline::KISSConfig config;
  config.voxel_size=frames.front().motion_profile==MotionProfile::Mid360Road ?
    std::max(1.,static_cast<double>(options.voxel_m)) : options.voxel_m;
  config.min_range=.1;
  config.initial_threshold=options.match_distance_m;
  config.max_num_iterations=options.iterations;
  kiss_icp::pipeline::KissICP tracker(config);
  tbb::task_arena arena(4);
  const auto initial_progress=progress.completed.load();
  MethodResult result{};
  result.method=Method::KissIcp;
  PreviewPublisher preview(frames,options,progress);
  bool lost=false,previous_pose=false;
  for (std::size_t i=0;i<frames.size() && !progress.cancel.load();++i) {
    progress.completed.store(initial_progress+i);
    ScanResult row;
    row.frame=first_frame+i;
    row.timestamp_ns=frames[i].scan_timestamp_ns;
    if (lost) {
      row.status=Status::OdometryLost;
      result.scans.push_back(std::move(row));
      continue;
    }
    FrameData scan;
    try {
      scan=LoadFramePoints(frames[i]);
    } catch (const std::runtime_error &) {
      tracker.delta()=Sophus::SE3d();
      result.scans.push_back(std::move(row));
      continue;
    }
    row.timestamp_ns=scan.acquisition_timestamp_ns ? scan.acquisition_timestamp_ns : scan.timestamp_ns;
    const auto started=std::chrono::steady_clock::now();
    const auto point_times=ScanPointTimes(frames[i],scan);
    std::vector<double> times;
    std::vector<Eigen::Vector3d> points;
    points.reserve(scan.points.size());
    for (std::size_t j=0;j<scan.points.size();++j) {
      const auto & p=scan.points[j];
      const double range_sq=double(p.x)*p.x+double(p.y)*p.y+double(p.z)*p.z;
      if (!(range_sq>.01 && range_sq<10000.)) continue;
      points.emplace_back(p.x,p.y,p.z);
      if (!point_times.empty()) times.push_back(point_times[j]);
    }
    if (!times.empty() && *std::min_element(times.begin(),times.end())==*std::max_element(times.begin(),times.end()))
      times.clear();
    if (points.size()<40) {
      tracker.delta()=Sophus::SE3d();
      row.status=Status::Sparse;
      result.scans.push_back(std::move(row));
      continue;
    }
    const auto predicted=tracker.pose()*tracker.delta();
    if (previous_pose) {
      // Measure support before ingesting the frame, so it cannot match itself.
      std::size_t tested=0,matches=0;
      const auto stride=std::max(std::size_t{1},points.size()/256);
      for (std::size_t j=0;j<points.size();j+=stride) {
        const auto neighbor=tracker.VoxelMap().GetClosestNeighbor(predicted*points[j]);
        if (std::get<1>(neighbor)<options.match_distance_m) ++matches;
        ++tested;
      }
      lost=matches*10<tested;
    }
    if (!lost) {
      arena.execute([&] {tracker.RegisterFrame(points,times);});
      const auto & pose=tracker.pose();
      const auto delta=predicted.inverse()*pose;
      lost=!pose.matrix().allFinite() || delta.translation().norm()>2.*options.match_distance_m ||
        delta.so3().log().norm()>.65;
      if (!lost) {
        const auto & p=pose.translation();
        const auto q=pose.unit_quaternion();
        row.pose=OdometryPose(p,q);
        row.status=previous_pose ? Status::Registered : Status::Seed;
        previous_pose=true;
      }
    }
    if (lost) row.status=Status::OdometryLost;
    row.registration_ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-started).count();
    result.scans.push_back(std::move(row));
    preview.Update(result,result.scans.size());
  }
  progress.completed.store(initial_progress+result.scans.size());
  return result;
}
#else
MethodResult EstimateKissIcp(const std::vector<FrameHandle> &,std::size_t,const Options &,Progress &)
{
  throw std::runtime_error("KISS-ICP is unavailable in this build");
}
#endif

}  // namespace lidar_viewer::mapping
