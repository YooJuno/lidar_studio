#include "odometry_internal.hpp"

#include "lidar_viewer/example_dataset.hpp"

#include <algorithm>
#include <cstring>
#include <fstream>

namespace lidar_viewer::mapping {

std::vector<double> ScanPointTimes(const FrameHandle & frame,const FrameData & scan)
{
  if (scan.points.empty()) return {};
  std::vector<double> times;
  if (!scan.point_times_ns.empty()) {
    if (scan.point_times_ns.size()!=scan.points.size()) return {};
    const auto range=std::minmax_element(scan.point_times_ns.begin(),scan.point_times_ns.end());
    if (*range.first<=0 || *range.second-*range.first>=1000000000) return {};
    times.reserve(scan.points.size());
    for (auto stamp:scan.point_times_ns) times.push_back((stamp-*range.first)*1e-9);
  } else if (frame.motion_profile!=MotionProfile::None) {
    auto sidecar=frame.path;
    sidecar.replace_extension(kLivoxTimingExtension);
    std::error_code error;
    if (fs::file_size(sidecar,error)!=8+scan.points.size()*6 || error) return {};
    std::ifstream stream(sidecar,std::ios::binary);
    stream.seekg(8);
    std::vector<std::array<char,6>> recorded(scan.points.size());
    if (!stream.read(reinterpret_cast<char *>(recorded.data()),static_cast<std::streamsize>(recorded.size()*6))) return {};
    times.reserve(scan.points.size());
    for (const auto & record:recorded) {
      std::uint32_t offset;
      std::memcpy(&offset,record.data(),sizeof(offset));
      if (offset>=1000000000u) return {};
      times.push_back(offset*1e-9);
    }
  }
  if (times.empty()) return {};
  const auto ends=std::minmax_element(times.begin(),times.end());
  if (*ends.first==*ends.second) return {};
  return times;
}

bool CanUseScanTiming(const FrameHandle & frame)
{
  if (frame.bag_fusion) return false;
  if (frame.motion_profile!=MotionProfile::None) return HasLioPointTiming(frame);
  return frame.format==InputFormat::LidarPcap || frame.format==InputFormat::Pcd || frame.format==InputFormat::Ros2Bag;
}

bool CanUseScanRings(const FrameHandle & frame)
{
  return !frame.bag_fusion && (frame.format==InputFormat::LidarPcap || frame.format==InputFormat::Pcd ||
    frame.format==InputFormat::NuScenesXyzir || frame.format==InputFormat::Ros2Bag);
}

Pose OdometryPose(const Eigen::Vector3d & p,const Eigen::Quaterniond & q)
{
  return {{float(p.x()),float(p.y()),float(p.z())},
    {float(q.x()),float(q.y()),float(q.z()),float(q.w())}};
}

}  // namespace lidar_viewer::mapping
