#include "mapping_motion_internal.hpp"

#include "lidar_viewer/example_dataset.hpp"

#include <Eigen/Cholesky>
#include <Eigen/Eigenvalues>
#include <pcl/filters/voxel_grid.h>
#include <pcl/kdtree/kdtree_flann.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <deque>
#include <fstream>
#include <locale>
#include <map>
#include <sstream>

#ifdef LIDAR_STUDIO_HAS_KISS_ICP
#include <kinematic_icp/pipeline/KinematicICP.hpp>
#endif

namespace lidar_viewer::mapping {

std::vector<double> ScanPointTimes(const FrameHandle & frame,const FrameData & scan)
{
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
    times.reserve(scan.points.size());
    for (std::size_t i=0;i<scan.points.size();++i) {
      std::uint32_t offset{};
      if (!stream.read(reinterpret_cast<char *>(&offset),4) || !stream.ignore(2) || offset>=1000000000) return {};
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

namespace {
using Point=pcl::PointXYZ;
using Cloud=pcl::PointCloud<Point>;
using Clock=std::chrono::steady_clock;
using Vec=Eigen::Vector3d;
using Quat=Eigen::Quaterniond;
using Matrix12=Eigen::Matrix<double,12,12>;
using Vector12=Eigen::Matrix<double,12,1>;
constexpr double kDegrees=3.14159265358979323846/180.0;
constexpr std::size_t kTimedPoints=3600;

struct TimedPoint {
  Vec p;
  double alpha;
};

struct Endpoint {
  Quat q=Quat::Identity();
  Vec p=Vec::Zero();
};

std::vector<TimedPoint> SampleTimedPoints(const FrameData & scan,const std::vector<double> & times)
{
  const auto bounds=std::minmax_element(times.begin(),times.end());
  const auto duration=*bounds.second-*bounds.first;
  std::vector<TimedPoint> out;
  const auto stride=std::max<std::size_t>(1,(times.size()+kTimedPoints-1)/kTimedPoints);
  out.reserve((times.size()+stride-1)/stride);
  for (std::size_t i=0;i<times.size();i+=stride) {
    const auto & p=scan.points[i];
    const Vec point(p.x,p.y,p.z);
    if (point.squaredNorm()>.04 && point.squaredNorm()<10000.)
      out.push_back({point,(times[i]-*bounds.first)/duration});
  }
  return out;
}

Vec WorldPoint(const TimedPoint & point,const Endpoint & start,const Endpoint & end)
{
  return start.q.slerp(point.alpha,end.q)*point.p + start.p*(1.-point.alpha)+end.p*point.alpha;
}

void UpdateEndpoint(Endpoint & pose,const Eigen::Matrix<double,6,1> & step)
{
  const auto rotation=step.head<3>();
  const double angle=rotation.norm();
  if (angle>1e-10) pose.q=(Quat(Eigen::AngleAxisd(angle,rotation/angle))*pose.q).normalized();
  pose.p+=step.tail<3>();
}

struct Plane {
  Vec anchor,normal;
};

std::optional<Plane> LocalPlane(const pcl::KdTreeFLANN<Point> & tree,const Cloud & map,
  const Vec & query,float radius)
{
  pcl::Indices indices;
  std::vector<float> distances;
  constexpr int neighbors=5;
  if (tree.nearestKSearch(Point(float(query.x()),float(query.y()),float(query.z())),neighbors,indices,distances)<neighbors ||
      distances.back()>radius*radius) return {};
  Vec center=Vec::Zero();
  for (auto i:indices) center+=map[i].getVector3fMap().cast<double>();
  center/=neighbors;
  Eigen::Matrix3d covariance=Eigen::Matrix3d::Zero();
  for (auto i:indices) {
    const Vec delta=map[i].getVector3fMap().cast<double>()-center;
    covariance.noalias()+=delta*delta.transpose();
  }
  const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> pca(covariance);
  const auto & v=pca.eigenvalues();
  if (v[1]<.001 || v[0]>.12*v[1]) return {};
  return Plane{center,pca.eigenvectors().col(0)};
}

std::pair<Status,MatchQuality> FitMotion(const std::vector<TimedPoint> & scan,const Cloud & map,
  const pcl::KdTreeFLANN<Point> & tree,const Options & options,Endpoint & start,Endpoint & end)
{
  const auto initial_start=start,initial_end=end;
  MatchQuality quality;
  for (int iteration=0;iteration<std::min(options.iterations,12);++iteration) {
    Matrix12 h=Matrix12::Zero();
    Vector12 gradient=Vector12::Zero();
    std::size_t used=0;
    double squared_residual=0.;
    for (const auto & p:scan) {
      const Vec world=WorldPoint(p,start,end);
      const auto plane=LocalPlane(tree,map,world,options.match_distance_m);
      if (!plane) continue;
      const double residual=plane->normal.dot(world-plane->anchor);
      const double huber=std::min(1.,.2/std::max(std::abs(residual),1e-9));
      const Vec rotated=world-((1.-p.alpha)*start.p+p.alpha*end.p);
      Eigen::Matrix<double,6,1> j;
      j<<rotated.cross(plane->normal),plane->normal;
      Vector12 jacobian;
      jacobian<<(1.-p.alpha)*j,p.alpha*j;
      h.noalias()+=huber*jacobian*jacobian.transpose();
      gradient.noalias()+=huber*residual*jacobian;
      squared_residual+=residual*residual;
      ++used;
    }
    quality.overlap=float(used)/scan.size();
    if (used<60 || quality.overlap<.15f) return {Status::LowOverlap,quality};
    quality.inlier_rmse_m=float(std::sqrt(squared_residual/used));
    // Keep the scan start close to the preceding pose. Damping also keeps
    // motion along underconstrained planes from dominating the solve.
    const Vec translation_error=start.p-initial_start.p;
    const Eigen::AngleAxisd rotation_error(start.q*initial_start.q.conjugate());
    Eigen::Matrix<double,6,1> anchor;
    anchor<<rotation_error.axis()*rotation_error.angle(),translation_error;
    const double anchor_weight=std::max(5.,used*.04);
    h.diagonal().head<6>().array()+=anchor_weight;
    gradient.head<6>()+=anchor_weight*anchor;
    h.diagonal().array()+=.1;
    const Vector12 step=h.ldlt().solve(-gradient);
    if (!step.allFinite() || step.norm()>4.) return {Status::NoConvergence,quality};
    UpdateEndpoint(start,step.head<6>());
    UpdateEndpoint(end,step.tail<6>());
    if (step.norm()<.0008) break;
  }
  if ((end.p-initial_end.p).norm()>2.*options.match_distance_m ||
      initial_end.q.angularDistance(end.q)>.65) return {Status::ExcessMotion,quality};
  return {Status::Registered,quality};
}
}

MethodResult EstimateContinuousIcp(const std::vector<FrameHandle> & frames,std::size_t first_frame,
  const Options & options,Progress & progress)
{
  MethodResult result{};
  result.method=Method::ContinuousIcp;
  Endpoint last,delta;
  Cloud::Ptr map(new Cloud);
  pcl::KdTreeFLANN<Point> search;
  std::deque<Cloud> recent;
  const auto base=progress.completed.load();
  bool had_timing=false;
  for (std::size_t i=0;i<frames.size() && !progress.cancel.load();++i) {
    progress.completed.store(base+i);
    ScanResult row;
    row.frame=first_frame+i;
    const auto scan=LoadFramePoints(frames[i]);
    row.timestamp_ns=scan.acquisition_timestamp_ns ? scan.acquisition_timestamp_ns : scan.timestamp_ns;
    const auto times=ScanPointTimes(frames[i],scan);
    if (times.empty()) {
      row.status=Status::Unreadable;
      delta={};
      result.scans.push_back(std::move(row));
      continue;
    }
    had_timing=true;
    const auto started=Clock::now();
    const auto points=SampleTimedPoints(scan,times);
    if (points.size()<60) {
      row.status=Status::Sparse;
      delta={};
      result.scans.push_back(std::move(row));
      continue;
    }
    Endpoint start=last,end{last.q*delta.q,last.p+last.q*delta.p};
    if (map->empty()) {
      row.status=Status::Seed;
    } else {
      const auto fit=FitMotion(points,*map,search,options,start,end);
      row.status=fit.first;
      row.overlap=fit.second.overlap;
      row.inlier_rmse_m=fit.second.inlier_rmse_m;
      row.registration_ms=std::chrono::duration<double,std::milli>(Clock::now()-started).count();
    }
    if (row.status==Status::Seed || row.status==Status::Registered) {
      row.pose=OdometryPose(end.p,end.q);
      delta={last.q.conjugate()*end.q,last.q.conjugate()*(end.p-last.p)};
      last=end;
      if (recent.size()==4) recent.pop_front();
      auto & warped=recent.emplace_back();
      for (const auto & point:points) {
        const auto p=WorldPoint(point,start,end);
        warped.emplace_back(float(p.x()),float(p.y()),float(p.z()));
      }
      Cloud::Ptr combined(new Cloud);
      for (const auto & cloud:recent) *combined+=cloud;
      auto next=pcl::make_shared<Cloud>();
      pcl::VoxelGrid<Point> filter;
      filter.setInputCloud(combined);
      const float leaf=options.voxel_m*.7f;
      filter.setLeafSize(leaf,leaf,leaf);
      filter.filter(*next);
      search.setInputCloud(next);
      map=std::move(next);
    } else delta={};
    result.scans.push_back(std::move(row));
  }
  progress.completed.store(base+result.scans.size());
  if (!had_timing && !progress.cancel.load()) throw std::runtime_error("Continuous-time ICP requires recorded per-point times");
  return result;
}

#ifdef LIDAR_STUDIO_HAS_KISS_ICP
namespace {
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
