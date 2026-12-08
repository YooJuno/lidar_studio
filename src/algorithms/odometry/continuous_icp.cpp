#include "odometry_internal.hpp"

#include <Eigen/Cholesky>
#include <Eigen/Eigenvalues>
#include <pcl/filters/voxel_grid.h>
#include <pcl/kdtree/kdtree_flann.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <deque>

namespace lidar_viewer::mapping {

namespace {
using Point=pcl::PointXYZ;
using Cloud=pcl::PointCloud<Point>;
using Clock=std::chrono::steady_clock;
using Vec=Eigen::Vector3d;
using Quat=Eigen::Quaterniond;
using Matrix12=Eigen::Matrix<double,12,12>;
using Vector12=Eigen::Matrix<double,12,1>;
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
  PreviewPublisher preview(frames,options,progress);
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
    preview.Update(result,result.scans.size());
  }
  progress.completed.store(base+result.scans.size());
  if (!had_timing && !progress.cancel.load()) throw std::runtime_error("Continuous-time ICP requires recorded per-point times");
  return result;
}

}  // namespace lidar_viewer::mapping
