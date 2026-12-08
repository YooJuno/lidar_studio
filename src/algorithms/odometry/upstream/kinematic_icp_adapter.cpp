#include "../odometry_internal.hpp"

#ifdef LIDAR_STUDIO_HAS_KISS_ICP
#include <kinematic_icp/pipeline/KinematicICP.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <locale>
#include <map>
#include <sstream>
#endif

namespace lidar_viewer::mapping {

#ifdef LIDAR_STUDIO_HAS_KISS_ICP
namespace {
using Clock=std::chrono::steady_clock;
using Vec=Eigen::Vector3d;
using Quat=Eigen::Quaterniond;
constexpr double kDegrees=3.14159265358979323846/180.0;

struct WheelTrack {
  bool timestamped=false;
  std::map<std::int64_t,Sophus::SE3d> poses;

  std::optional<Sophus::SE3d> At(std::size_t frame,const FrameData & data) const {
    auto clock=data.acquisition_timestamp_ns;
    if (!clock && !data.point_times_ns.empty()) {
      const auto latest=*std::max_element(data.point_times_ns.begin(),data.point_times_ns.end());
      if (latest>0) clock=latest;
    }
    if (timestamped && !clock) return std::nullopt;
    const auto key=timestamped ? *clock : static_cast<std::int64_t>(frame+1);
    const auto next=poses.lower_bound(key);
    if (next!=poses.end() && next->first==key) return next->second;
    if (!timestamped || next==poses.begin() || next==poses.end()) return std::nullopt;
    const auto prev=std::prev(next);
    const auto gap=next->first-prev->first;
    if (gap>200000000) return std::nullopt;
    const double alpha=double(key-prev->first)/gap;
    const auto & a=prev->second;
    const auto & b=next->second;
    return Sophus::SE3d(a.unit_quaternion().slerp(alpha,b.unit_quaternion()),
      a.translation()*(1.-alpha)+b.translation()*alpha);
  }
};

WheelTrack WheelPoses(const fs::path & path)
{
  std::ifstream file(path);
  std::string line;
  if (!std::getline(file,line)) throw std::runtime_error("Open a wheel odometry CSV");
  if (!line.empty() && line.back()=='\r') line.pop_back();
  WheelTrack result;
  result.timestamped=line=="timestamp_ns,x_m,y_m,yaw_deg";
  if (!result.timestamped && line!="scan,x_m,y_m,yaw_deg")
    throw std::runtime_error("Expected wheel CSV starting with timestamp_ns or scan, then x_m,y_m,yaw_deg");
  while (std::getline(file,line)) {
    if (line.empty()) continue;
    if (std::count(line.begin(),line.end(),',')!=3) throw std::runtime_error("Invalid wheel odometry CSV row");
    std::replace(line.begin(),line.end(),',',' ');
    std::istringstream row(line);
    row.imbue(std::locale::classic());
    std::int64_t key{};
    double x{},y{},yaw{};
    std::string trailing;
    if (!(row>>key>>x>>y>>yaw) || row>>trailing || key<=0 || key>(result.timestamped ? 4000000000000000000ll : 10000000) ||
        !std::isfinite(x) || !std::isfinite(y) || !std::isfinite(yaw) ||
        std::abs(x)>1e6 || std::abs(y)>1e6 || result.poses.size()>=1000000)
      throw std::runtime_error("Invalid wheel odometry CSV pose");
    if (!result.poses.emplace(key,Sophus::SE3d(Quat(Eigen::AngleAxisd(yaw*kDegrees,Vec::UnitZ())),Vec(x,y,0))).second)
      throw std::runtime_error("Wheel odometry CSV contains a repeated scan");
  }
  if (!file.eof() || result.poses.size()<2) throw std::runtime_error("Wheel odometry CSV needs at least two poses");
  return result;
}
}

MethodResult EstimateKinematicIcp(const std::vector<FrameHandle> & frames,std::size_t first_frame,
  const Options & options,const WheelInput & input,Progress & progress)
{
  const auto wheel=WheelPoses(input.csv);
  const auto & p=input.lidar_origin_in_base_m;
  const auto & r=input.lidar_rpy_in_base_deg;
  const Vec origin(p.x,p.y,p.z),rpy(r.x,r.y,r.z);
  if (!origin.allFinite() || origin.norm()>100. || !rpy.allFinite() || rpy.cwiseAbs().maxCoeff()>3600.)
    throw std::invalid_argument("Invalid LiDAR-to-base calibration");
  const Quat q=Eigen::AngleAxisd(r.z*kDegrees,Vec::UnitZ())*Eigen::AngleAxisd(r.y*kDegrees,Vec::UnitY())*
    Eigen::AngleAxisd(r.x*kDegrees,Vec::UnitX());
  const Sophus::SE3d base_from_lidar(q,origin);
  kinematic_icp::pipeline::Config config;
  config.voxel_size=std::max(.5,double(options.voxel_m));
  config.max_num_iterations=std::min(20,options.iterations);
  config.min_range=.2;
  config.deskew=true;
  kinematic_icp::pipeline::KinematicICP tracker(config);
  MethodResult result{};
  result.method=Method::KinematicIcp;
  PreviewPublisher preview(frames,options,progress);
  std::optional<Sophus::SE3d> last_wheel;
  std::size_t previous_scan=0;
  const auto base_progress=progress.completed.load();
  for (std::size_t i=0;i<frames.size() && !progress.cancel.load();++i) {
    progress.completed.store(base_progress+i);
    ScanResult row;
    row.frame=first_frame+i;
    const auto frame=LoadFramePoints(frames[i]);
    const auto wheel_pose=wheel.At(row.frame,frame);
    if (!wheel_pose) {
      row.status=Status::Unreadable;
      result.scans.push_back(std::move(row));
      continue;
    }
    row.timestamp_ns=frame.acquisition_timestamp_ns ? frame.acquisition_timestamp_ns : frame.timestamp_ns;
    const auto started=Clock::now();
    const auto stamps=ScanPointTimes(frames[i],frame);
    std::vector<Vec> points;
    std::vector<double> times;
    points.reserve(frame.points.size());
    for (std::size_t j=0;j<frame.points.size();++j) {
      const auto & raw=frame.points[j];
      Vec point(raw.x,raw.y,raw.z);
      if (point.squaredNorm()<=.04 || point.squaredNorm()>=10000.) continue;
      points.push_back(point);
      if (!stamps.empty()) times.push_back(stamps[j]);
    }
    if (!times.empty()) {
      const auto bounds=std::minmax_element(times.begin(),times.end());
      if (*bounds.first==*bounds.second || (last_wheel && i>previous_scan+1)) times.clear();
    }
    if (points.size()<40) {
      row.status=Status::Sparse;
    } else {
      const auto odom_delta=last_wheel ? last_wheel->inverse()*wheel_pose.value() : Sophus::SE3d{};
      tracker.RegisterFrame(points,times,base_from_lidar,odom_delta);
      const auto pose=tracker.pose()*base_from_lidar;
      if (!pose.matrix().allFinite()) throw std::runtime_error("Kinematic-ICP produced an invalid pose");
      row.pose=OdometryPose(pose.translation(),pose.unit_quaternion());
      row.status=last_wheel ? Status::Registered : Status::Seed;
      last_wheel=*wheel_pose;
      previous_scan=i;
      row.registration_ms=std::chrono::duration<double,std::milli>(Clock::now()-started).count();
    }
    result.scans.push_back(std::move(row));
    preview.Update(result,result.scans.size());
  }
  progress.completed.store(base_progress+result.scans.size());
  if (!last_wheel && !progress.cancel.load()) throw std::runtime_error("No wheel poses match this scan range");
  return result;
}
#else
MethodResult EstimateKinematicIcp(const std::vector<FrameHandle> &,std::size_t,const Options &,
  const WheelInput &,Progress &)
{
  throw std::runtime_error("Kinematic-ICP is unavailable in this build");
}
#endif

}  // namespace lidar_viewer::mapping
