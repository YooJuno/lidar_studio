#include "lidar_viewer/mapping.hpp"
#include "lidar_viewer/background_worker.hpp"

#include <Eigen/Geometry>
#include <pcl/filters/voxel_grid.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/registration/gicp.h>
#include <pcl/registration/icp.h>
#include <pcl/registration/ndt.h>
#include <pcl/search/kdtree.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <deque>
#include <fstream>
#include <iomanip>
#include <locale>
#include <stdexcept>
#include <type_traits>
#include <unordered_set>
#include <utility>

namespace lidar_viewer::mapping
{
namespace
{
using Point = pcl::PointXYZ;
using Cloud = pcl::PointCloud<Point>;
using Registration = pcl::Registration<Point, Point>;
using Transform = Eigen::Matrix4f;
using Clock = std::chrono::steady_clock;

constexpr std::size_t kMinScanPoints = 40;
constexpr std::size_t kMaxScanPoints = 12000;
constexpr std::size_t kMaxSubmapPoints = 30000;
constexpr std::size_t kSubmapKeyframes = 5;
constexpr std::size_t kMaxMapVoxels = 500000;
constexpr float kMaxRangeM = 100.f;
constexpr float kMinimumOverlap = .30f;

Cloud::Ptr Downsample(const Cloud::ConstPtr & input, float leaf, std::size_t limit)
{
  auto filtered = pcl::make_shared<Cloud>();
  pcl::VoxelGrid<Point> filter;
  filter.setInputCloud(input);
  filter.setLeafSize(leaf, leaf, leaf);
  filter.filter(*filtered);
  if (filtered->size() <= limit) return filtered;

  auto sampled = pcl::make_shared<Cloud>();
  sampled->reserve(limit);
  for (std::size_t i = 0; i < limit; ++i) {
    sampled->push_back((*filtered)[i * filtered->size() / limit]);
  }
  return sampled;
}

Cloud::Ptr PrepareScan(const FrameData & frame, const Options & options)
{
  auto input = pcl::make_shared<Cloud>();
  input->reserve(frame.points.size());
  for (const auto & point : frame.points) {
    const float range2 = point.x * point.x + point.y * point.y + point.z * point.z;
    // These comparisons also reject NaN, infinity and empty returns at the origin.
    if (range2 >= .01f && range2 <= kMaxRangeM * kMaxRangeM) {
      input->emplace_back(point.x, point.y, point.z);
    }
  }
  return input->size() < kMinScanPoints ? input : Downsample(input, options.voxel_m, kMaxScanPoints);
}

Registration::Ptr MakeRegistration(Method method, const Options & options)
{
  Registration::Ptr registration;
  switch (method) {
    case Method::Icp:
      registration = pcl::make_shared<pcl::IterativeClosestPoint<Point, Point>>();
      break;
    case Method::Gicp: {
      auto gicp = pcl::make_shared<pcl::GeneralizedIterativeClosestPoint<Point, Point>>();
      gicp->setCorrespondenceRandomness(15);
      registration = gicp;
      break;
    }
    case Method::Ndt: {
      auto ndt = pcl::make_shared<pcl::NormalDistributionsTransform<Point, Point>>();
      ndt->setResolution(options.ndt_cell_m);
      ndt->setStepSize(.25);
      registration = ndt;
      break;
    }
    case Method::Lio:
    case Method::ElevatorLio:
    case Method::RkoLio:
    case Method::KissIcp:
    case Method::Loam:
    case Method::ContinuousIcp:
    case Method::KinematicIcp:
      break;
  }
  if (!registration) throw std::invalid_argument("Unknown mapping method");
  registration->setMaximumIterations(options.iterations);
  registration->setMaxCorrespondenceDistance(options.match_distance_m);
  registration->setTransformationEpsilon(method == Method::Ndt ? .01 : 1e-5);
  return registration;
}

struct Voxel
{
  std::int32_t x, y, z;
  bool operator==(const Voxel & other) const {return x == other.x && y == other.y && z == other.z;}
};

struct VoxelHash
{
  std::size_t operator()(const Voxel & voxel) const
  {
    return (static_cast<std::uint64_t>(static_cast<std::uint32_t>(voxel.x)) * 73856093u) ^
      (static_cast<std::uint64_t>(static_cast<std::uint32_t>(voxel.y)) * 19349663u) ^
      (static_cast<std::uint64_t>(static_cast<std::uint32_t>(voxel.z)) * 83492791u);
  }
};

Pose ToPose(const Transform & transform)
{
  const Eigen::Quaternionf rotation = Eigen::Quaternionf(transform.block<3, 3>(0, 0)).normalized();
  return {{transform(0, 3), transform(1, 3), transform(2, 3)},
    {rotation.x(), rotation.y(), rotation.z(), rotation.w()}};
}

Transform FromPose(const Pose & pose)
{
  const auto & q = pose.orientation_xyzw;
  Transform transform = Transform::Identity();
  transform.block<3, 3>(0, 0) = Eigen::Quaternionf(q[3], q[0], q[1], q[2]).toRotationMatrix();
  transform.block<3, 1>(0, 3) = Eigen::Vector3f(pose.position.x, pose.position.y, pose.position.z);
  return transform;
}

float RotationAngle(const Transform & transform)
{
  return std::acos(std::clamp((transform.block<3, 3>(0, 0).trace() - 1.f) * .5f, -1.f, 1.f));
}

template<class Search>
MatchQuality MeasureOverlap(const Cloud & aligned, const Search & search, float distance)
{
  const float limit = distance * distance;
  const std::size_t step = std::max<std::size_t>(1, (aligned.size() + 1199) / 1200);
  pcl::Indices indices(1);
  std::vector<float> distances(1);
  std::size_t matches = 0, samples = 0;
  double squared_error = 0;
  for (std::size_t i = 0; i < aligned.size(); i += step) {
    ++samples;
    const auto & point = aligned[i];
    if (std::isfinite(point.x) && std::isfinite(point.y) && std::isfinite(point.z) &&
        search.nearestKSearch(point, 1, indices, distances) > 0 && distances[0] <= limit) {
      ++matches;
      squared_error += distances[0];
    }
  }
  MatchQuality quality;
  if (samples) quality.overlap = static_cast<float>(matches) / static_cast<float>(samples);
  if (matches) quality.inlier_rmse_m = static_cast<float>(std::sqrt(squared_error / matches));
  return quality;
}

void AddToMap(MethodResult & result, std::unordered_set<Voxel, VoxelHash> & voxels,
  const Cloud & cloud, float leaf)
{
  const auto voxel = [leaf](float value) {
    return static_cast<std::int32_t>(std::floor(value / leaf));
  };
  for (const auto & point : cloud.points) {
    if (result.map.size() == kMaxMapVoxels) {
      result.map_limit_reached = true;
      break;
    }
    if (!(std::abs(point.x) < 1e7f && std::abs(point.y) < 1e7f && std::abs(point.z) < 1e7f)) continue;
    if (voxels.insert({voxel(point.x), voxel(point.y), voxel(point.z)}).second) {
      result.map.push_back({point.x, point.y, point.z});
    }
  }
}

template<class Tree>
class SubmapSearch : public Tree
{
public:
  // PCL versions return either void or bool from setInputCloud.
  using UpdateResult = decltype(std::declval<Tree &>().setInputCloud(
    std::declval<const Cloud::ConstPtr &>(),std::declval<const pcl::IndicesConstPtr &>()));

  UpdateResult setInputCloud(const Cloud::ConstPtr & cloud, const pcl::IndicesConstPtr & indices = {}) override
  {
    // The mapper publishes a new immutable cloud for each submap. GICP can
    // submit the same target again while setting up its correspondence search.
    if (this->getInputCloud() != cloud || this->getIndices() != indices) {
      return Tree::setInputCloud(cloud,indices);
    }
    if constexpr (!std::is_void_v<UpdateResult>) return true;
  }
};

class ScanMapper
{
public:
  ScanMapper(Method method, const Options & options)
  : result{method, {}, {}, false, false, {}}, options_(options), registration_(MakeRegistration(method, options))
  {
    registration_->setSearchMethodTarget(search_,true);
  }

  void Process(const Cloud::ConstPtr & scan, ScanResult row)
  {
    if (!scan || scan->size() < kMinScanPoints) {
      row.status = scan ? Status::Sparse : Status::Unreadable;
    } else if (keyframes_.empty()) {
      row.status = Status::Seed;
      Accept(scan, Transform::Identity(), row);
    } else {
      Register(scan, row);
    }
    previous_accepted_ = row.pose.has_value();
    result.scans.push_back(std::move(row));
  }

  MethodResult result;

private:
  void Register(const Cloud::ConstPtr & scan, ScanResult & row)
  {
    const auto started = Clock::now();
    const Transform guess = previous_accepted_ ? (last_pose_ * last_motion_).eval() : last_pose_;
    auto aligned = pcl::make_shared<Cloud>();
    registration_->setInputSource(scan);
    registration_->align(*aligned, guess);
    const Transform estimate = registration_->getFinalTransformation();
    if (!registration_->hasConverged() || !estimate.allFinite() || aligned->empty()) {
      row.status = Status::NoConvergence;
    } else {
      const Transform correction = guess.inverse() * estimate;
      if (correction.block<3, 1>(0, 3).norm() > 2.f * options_.match_distance_m ||
          RotationAngle(correction) > .65f) {
        row.status = Status::ExcessMotion;
      } else {
        const auto quality = MeasureOverlap(*aligned, *search_, options_.match_distance_m);
        row.overlap = quality.overlap;
        row.inlier_rmse_m = quality.inlier_rmse_m;
        row.status = quality.overlap >= kMinimumOverlap ? Status::Registered : Status::LowOverlap;
      }
    }
    row.registration_ms = std::chrono::duration<double, std::milli>(Clock::now() - started).count();
    if (row.status == Status::Registered) Accept(aligned, estimate, row);
  }

  void Accept(const Cloud::ConstPtr & cloud, const Transform & pose, ScanResult & row)
  {
    row.pose = ToPose(pose);
    // After a gap, the delta spans several scans. Do not use it as a one-scan prediction.
    last_motion_ = previous_accepted_ ? (last_pose_.inverse() * pose).eval() : Transform::Identity().eval();
    last_pose_ = pose;

    AddToMap(result, voxels_, *cloud, options_.voxel_m);

    const Transform delta = last_keyframe_pose_.inverse() * pose;
    if (!keyframes_.empty() && delta.block<3, 1>(0, 3).norm() < options_.voxel_m &&
        RotationAngle(delta) < .06f) return;
    last_keyframe_pose_ = pose;
    keyframes_.push_back(cloud);
    if (keyframes_.size() > kSubmapKeyframes) keyframes_.pop_front();
    auto merged = pcl::make_shared<Cloud>();
    std::size_t size = 0;
    for (const auto & keyframe : keyframes_) size += keyframe->size();
    merged->reserve(size);
    for (const auto & keyframe : keyframes_) *merged += *keyframe;
    auto submap = Downsample(merged, options_.voxel_m, kMaxSubmapPoints);
    if (submap->size() < kMinScanPoints) submap = merged;
    search_->setInputCloud(submap);
    registration_->setInputTarget(submap);
  }

  Options options_;
  Registration::Ptr registration_;
  Registration::KdTreePtr search_ = pcl::make_shared<SubmapSearch<Registration::KdTree>>();
  std::deque<Cloud::ConstPtr> keyframes_;
  std::unordered_set<Voxel, VoxelHash> voxels_;
  Transform last_pose_{Transform::Identity()};
  Transform last_motion_{Transform::Identity()};
  Transform last_keyframe_pose_{Transform::Identity()};
  bool previous_accepted_{false};
};

void ValidateOptions(const Options & options)
{
  if (!(options.voxel_m >= .2f && options.voxel_m <= 2.f &&
        options.match_distance_m >= .25f && options.match_distance_m <= 10.f &&
        options.ndt_cell_m >= .5f && options.ndt_cell_m <= 8.f &&
        options.iterations >= 5 && options.iterations <= 100)) {
    throw std::invalid_argument("Mapping settings are out of range");
  }
}

std::pair<std::size_t, std::size_t> LoopIndices(const std::vector<FrameHandle> & frames,
  std::size_t first_frame, const MethodResult & original, std::size_t anchor, std::size_t revisit)
{
  if (anchor >= revisit || anchor < first_frame ||
      revisit - first_frame >= original.scans.size() || original.scans.size() > frames.size()) {
    throw std::invalid_argument("Choose an anchor and a later revisit from the completed run");
  }
  const auto anchor_index = anchor - first_frame;
  const auto revisit_index = revisit - first_frame;
  const auto & anchor_row = original.scans[anchor_index];
  const auto & revisit_row = original.scans[revisit_index];
  if (anchor_row.frame != anchor || revisit_row.frame != revisit || !anchor_row.pose || !revisit_row.pose) {
    throw std::invalid_argument("The two loop scans must both have accepted poses");
  }
  return {anchor_index, revisit_index};
}

Cloud::Ptr ReadScan(const FrameHandle & frame, const Options & options)
{
  return PrepareScan(LoadFramePoints(frame), options);
}

MatchQuality MeasureLoop(const Cloud & anchor, const pcl::KdTreeFLANN<Point> & search,
  const Cloud::ConstPtr & revisit, float distance)
{
  auto quality = MeasureOverlap(*revisit, search, distance);
  pcl::KdTreeFLANN<Point> reverse_search;
  reverse_search.setInputCloud(revisit);
  const auto reverse = MeasureOverlap(anchor, reverse_search, distance);
  // Require coverage in both directions. A small subset of the anchor can otherwise score 100%.
  quality.overlap = std::min(quality.overlap, reverse.overlap);
  if (quality.inlier_rmse_m && reverse.inlier_rmse_m) {
    quality.inlier_rmse_m = std::max(*quality.inlier_rmse_m, *reverse.inlier_rmse_m);
  } else {
    quality.inlier_rmse_m.reset();
  }
  return quality;
}

std::vector<Vec3> PreviewPoints(const Cloud & cloud)
{
  std::vector<Vec3> points;
  points.reserve(cloud.size());
  for (const auto & point : cloud) points.emplace_back(Vec3{point.x, point.y, point.z});
  return points;
}

std::ofstream OpenOutput(const fs::path & path)
{
  std::ofstream out;
  out.exceptions(std::ios::failbit | std::ios::badbit);
  out.imbue(std::locale::classic());
  out.open(path, std::ios::binary);
  return out;
}

void WriteMap(const fs::path & path, const std::vector<Vec3> & map)
{
  auto out = OpenOutput(path);
  out << "VERSION .7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nWIDTH " << map.size()
      << "\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS " << map.size() << "\nDATA binary\n";
  for (const auto & point : map) {
    const float xyz[3]{point.x, point.y, point.z};
    out.write(reinterpret_cast<const char *>(xyz), sizeof(xyz));
  }
  out.close();
}

void WriteTrajectory(const fs::path & path, const std::vector<ScanResult> & scans)
{
  auto out = OpenOutput(path);
  out << "frame,timestamp_ns,status,x_m,y_m,z_m,qx,qy,qz,qw,overlap,inlier_rmse_m,registration_ms,elevator_displacement_m\n";
  out << std::setprecision(9);
  for (const auto & scan : scans) {
    out << scan.frame + 1 << ',';
    if (scan.timestamp_ns) out << *scan.timestamp_ns;
    out << ',' << StatusName(scan.status);
    if (scan.pose) {
      const auto & pose = *scan.pose;
      out << ',' << pose.position.x << ',' << pose.position.y << ',' << pose.position.z;
      for (float q : pose.orientation_xyzw) out << ',' << q;
    } else {
      out << ",,,,,,,";
    }
    out << ',';
    if (scan.overlap) out << *scan.overlap;
    out << ',';
    if (scan.inlier_rmse_m) out << *scan.inlier_rmse_m;
    out << ',';
    if (scan.registration_ms) out << *scan.registration_ms;
    out << ',';
    if (scan.elevator_displacement_m) out << *scan.elevator_displacement_m;
    out << '\n';
  }
  out.close();
}
}  // namespace

const char * MethodName(Method method)
{
  switch (method) {
    case Method::Icp: return "ICP";
    case Method::Gicp: return "GICP";
    case Method::Ndt: return "NDT";
    case Method::Lio: return "ESKF-LIO";
    case Method::ElevatorLio: return "Elevator-LIO";
    case Method::RkoLio: return "RKO-LIO";
    case Method::KissIcp: return "KISS-ICP";
    case Method::Loam: return "LOAM features";
    case Method::ContinuousIcp: return "Continuous-time ICP";
    case Method::KinematicIcp: return "Kinematic-ICP";
  }
  return "Unknown";
}

const char * StatusName(Status status)
{
  switch (status) {
    case Status::Seed: return "Origin";
    case Status::Registered: return "Registered";
    case Status::Unreadable: return "Unreadable";
    case Status::Sparse: return "Too few points";
    case Status::NoConvergence: return "Did not converge";
    case Status::ExcessMotion: return "Pose jump";
    case Status::LowOverlap: return "Low overlap";
    case Status::LioPose: return "LIO pose";
    case Status::NoLioPose: return "No LIO pose";
    case Status::OdometryLost: return "Tracking lost";
  }
  return "Unknown";
}

ScanOverlay LoadScanOverlay(const FrameHandle & frame, const Options & options, const Pose & pose)
{
  ValidateOptions(options);
  const auto transform = FromPose(pose);
  const auto scan = ReadScan(frame, options);
  Cloud positioned;
  pcl::transformPointCloud(*scan, positioned, transform);
  ScanOverlay overlay{PreviewPoints(positioned), pose.position, {}};
  for (int axis = 0; axis < 3; ++axis) {
    overlay.axis_ends[axis] = pose.position + Vec3{transform(0, axis), transform(1, axis), transform(2, axis)};
  }
  return overlay;
}

Result Run(const std::vector<FrameHandle> & frames, std::size_t first_frame,
  const Options & options, const std::vector<Method> & methods, Progress & progress)
{
  ValidateOptions(options);
  if (frames.size() < 2 || methods.empty()) throw std::invalid_argument("Pick at least two scans and one method");
  std::vector<ScanMapper> engines;
  engines.reserve(methods.size());
  for (Method method : methods) engines.emplace_back(method, options);

  Result result;
  progress.completed.store(0);
  for (std::size_t index = 0; index < frames.size(); ++index) {
    if (progress.cancel.load()) {
      result.cancelled = true;
      break;
    }
    ScanResult row;
    row.frame = first_frame + index;
    std::optional<FrameData> frame;
    try {
      frame = LoadFramePoints(frames[index]);
    } catch (const std::runtime_error & error) {
      if (result.first_read_error.empty()) result.first_read_error = error.what();
    }
    Cloud::ConstPtr scan;
    if (frame) {
      row.timestamp_ns = frame->acquisition_timestamp_ns ? frame->acquisition_timestamp_ns : frame->timestamp_ns;
      scan = PrepareScan(*frame, options);
    }
    for (auto & engine : engines) engine.Process(scan, row);
    if (frame && engines.front().result.scans.back().status == Status::Seed) result.origin_imu = frame->imu;
    progress.completed.store(index + 1);
  }
  for (auto & engine : engines) result.methods.push_back(std::move(engine.result));
  return result;
}

void FuseTrajectoryMap(MethodResult & estimate, const std::vector<FrameHandle> & frames,
  const Options & options, const MethodResult * reference, Progress & progress)
{
  ValidateOptions(options);
  if (estimate.scans.size()!=frames.size() || (reference && reference->scans.size()!=frames.size()))
    throw std::invalid_argument("Trajectory and scan ranges differ");

  // Anchor all methods at an observed pose on the same scan. Do not mix
  // the IMU origin with the first raw scan or treat an unestimated pose as identity.
  std::optional<Transform> align;
  for (std::size_t i=0; i<frames.size(); ++i) {
    if (!estimate.scans[i].pose || (reference && !reference->scans[i].pose)) continue;
    const Transform anchor=reference ? FromPose(*reference->scans[i].pose) : Transform::Identity().eval();
    align=anchor*FromPose(*estimate.scans[i].pose).inverse();
    break;
  }
  if (!align) throw std::runtime_error(reference ? "No shared scan pose for comparing trajectories" :
    "No odometry poses in the selected scan range");
  const Eigen::Vector3f up=align->block<3,1>(0,2);
  if (IsLio(estimate.method)) estimate.gravity_up=Vec3{up.x(),up.y(),up.z()};
  estimate.map.clear();
  estimate.map_limit_reached=false;
  std::unordered_set<Voxel,VoxelHash> voxels;
  constexpr std::size_t batch_size=24;
  const auto read_batch=[&](std::size_t begin) {
    std::array<Cloud::Ptr,batch_size> scans{};
    const auto count=std::min(batch_size,frames.size()-begin);
    for (std::size_t j=0;j<count && !progress.cancel.load();++j) {
      const auto i=begin+j;
      if (estimate.scans[i].pose) scans[j]=ReadScan(frames[i],options);
    }
    return scans;
  };
  // Prepare a bounded batch ahead of the merger. The merger still visits
  // frames and points in order, so the first sample in each voxel is stable.
  std::optional<BackgroundWorker> prefetch;
  if (frames.size()>batch_size && std::thread::hardware_concurrency()>1) {
    try {prefetch.emplace();}
    catch (const std::system_error &) {} // Fall back to preparing each batch in place.
  }
  auto scans=read_batch(0);
  Cloud positioned;
  for (std::size_t begin=0;begin<frames.size();begin+=batch_size) {
    if (progress.cancel.load()) return;
    const auto count=std::min(batch_size,frames.size()-begin);
    const auto next=begin+count;
    std::future<decltype(scans)> pending;
    if (prefetch && next<frames.size()) pending=prefetch->Submit([&,next]{return read_batch(next);});
    for (std::size_t j=0;j<count;++j) {
      if (progress.cancel.load()) return;
      if (scans[j]) {
        auto & row=estimate.scans[begin+j];
        const Transform pose=*align*FromPose(*row.pose);
        row.pose=ToPose(pose);
        pcl::transformPointCloud(*scans[j],positioned,pose);
        AddToMap(estimate,voxels,positioned,options.voxel_m);
      }
      ++progress.completed;
    }
    if (next<frames.size()) scans=pending.valid() ? pending.get() : read_batch(next);
  }
}

std::optional<LoopPreview> PreviewLoop(const std::vector<FrameHandle> & frames, std::size_t first_frame,
  const Options & options, const MethodResult & original, const LoopOptions & loop, Progress & progress)
{
  ValidateOptions(options);
  const auto [anchor_index, revisit_index] =
    LoopIndices(frames, first_frame, original, loop.anchor_frame, loop.revisit_frame);
  if (!(std::abs(loop.seed_shift_m.x) <= 100.f && std::abs(loop.seed_shift_m.y) <= 100.f &&
        std::abs(loop.seed_shift_m.z) <= 100.f && std::abs(loop.seed_yaw_deg) <= 180.f)) {
    throw std::invalid_argument("Loop seed offsets are out of range");
  }
  progress.completed.store(0);
  if (progress.cancel.load()) return std::nullopt;
  const auto anchor = ReadScan(frames[anchor_index], options);
  if (progress.cancel.load()) return std::nullopt;
  const auto revisit = ReadScan(frames[revisit_index], options);
  if (anchor->size() < kMinScanPoints || revisit->size() < kMinScanPoints) {
    throw std::runtime_error("The selected loop scans have too few usable points");
  }

  const Transform previous_relative =
    FromPose(*original.scans[anchor_index].pose).inverse() * FromPose(*original.scans[revisit_index].pose);
  Transform guess = loop.seed_at_anchor ? Transform::Identity().eval() : previous_relative;
  guess.block<3, 1>(0, 3) += Eigen::Vector3f(loop.seed_shift_m.x, loop.seed_shift_m.y, loop.seed_shift_m.z);
  const Eigen::AngleAxisf yaw(loop.seed_yaw_deg * kPi / 180.f, Eigen::Vector3f::UnitZ());
  guess.block<3, 3>(0, 0) = (yaw.toRotationMatrix() * guess.block<3, 3>(0, 0)).eval();

  Options loop_registration = options;
  loop_registration.match_distance_m = std::min(options.match_distance_m, std::max(.6f, 3.f * options.voxel_m));
  auto matcher = MakeRegistration(Method::Gicp, loop_registration);
  matcher->setInputSource(revisit);
  matcher->setInputTarget(anchor);
  auto aligned = pcl::make_shared<Cloud>();
  matcher->align(*aligned, guess);
  const Transform relative = matcher->getFinalTransformation();
  if (progress.cancel.load()) return std::nullopt;
  if (!matcher->hasConverged() || !relative.allFinite() || aligned->empty()) {
    throw std::runtime_error("The two scans did not align. Adjust the seed or choose a closer revisit");
  }
  const Transform seed_correction = guess.inverse() * relative;
  if (seed_correction.block<3, 1>(0, 3).norm() > 2.f * loop_registration.match_distance_m ||
      RotationAngle(seed_correction) > .75f) {
    throw std::runtime_error("The loop match jumped away from its seed");
  }

  pcl::KdTreeFLANN<Point> search;
  search.setInputCloud(anchor);
  auto before = pcl::make_shared<Cloud>();
  pcl::transformPointCloud(*revisit, *before, previous_relative);
  LoopPreview preview{};
  preview.method = original.method;
  preview.anchor_frame = loop.anchor_frame;
  preview.revisit_frame = loop.revisit_frame;
  preview.original_relative = ToPose(previous_relative);
  preview.aligned_relative = ToPose(relative);
  preview.before = MeasureLoop(*anchor, search, before, loop_registration.match_distance_m);
  preview.after = MeasureLoop(*anchor, search, aligned, loop_registration.match_distance_m);
  const Transform pose_change = previous_relative.inverse() * relative;
  preview.translation_change_m = pose_change.block<3, 1>(0, 3).norm();
  preview.rotation_change_deg = RotationAngle(pose_change) * 180.f / kPi;
  preview.can_apply = preview.after.overlap >= .35f && preview.after.inlier_rmse_m &&
    *preview.after.inlier_rmse_m <= .65f * loop_registration.match_distance_m;
  preview.anchor = PreviewPoints(*anchor);
  preview.original_revisit = PreviewPoints(*before);
  preview.aligned_revisit = PreviewPoints(*aligned);
  if (progress.cancel.load()) return std::nullopt;
  return preview;
}

std::optional<MethodResult> ApplyLoop(const std::vector<FrameHandle> & frames, std::size_t first_frame,
  const Options & options, const MethodResult & original, const LoopPreview & preview, Progress & progress)
{
  ValidateOptions(options);
  const auto [anchor_index, revisit_index] =
    LoopIndices(frames, first_frame, original, preview.anchor_frame, preview.revisit_frame);
  const Transform anchor_pose = FromPose(*original.scans[anchor_index].pose);
  const Transform anchor_inverse = anchor_pose.inverse();
  const Transform previous_relative = anchor_inverse * FromPose(*original.scans[revisit_index].pose);
  const Transform relative = FromPose(preview.aligned_relative);
  if (preview.method != original.method || !previous_relative.isApprox(FromPose(preview.original_relative), 1e-4f)) {
    throw std::invalid_argument("Preview the loop again for this map");
  }
  if (!preview.can_apply || !relative.allFinite()) throw std::invalid_argument("The loop match quality is too low to apply");
  progress.completed.store(0);
  if (progress.cancel.load()) return std::nullopt;
  // The correction is expressed about the anchor, so the anchor stays fixed.
  // Blend it along the selected segment and carry the full correction past the revisit.
  const Transform correction = relative * previous_relative.inverse();
  const Eigen::Quaternionf rotation = Eigen::Quaternionf(correction.block<3, 3>(0, 0)).normalized();
  MethodResult result{original.method, original.scans, {}, false, true, original.gravity_up};
  std::unordered_set<Voxel, VoxelHash> voxels;
  for (std::size_t index = 0; index < result.scans.size(); ++index) {
    if (progress.cancel.load()) return std::nullopt;
    auto & row = result.scans[index];
    if (row.pose) {
      Transform world_pose = FromPose(*row.pose);
      if (index > anchor_index) {
        const float weight = static_cast<float>(std::min(index, revisit_index) - anchor_index) /
          static_cast<float>(revisit_index - anchor_index);
        Transform delta = Transform::Identity();
        delta.block<3, 3>(0, 0) = Eigen::Quaternionf::Identity().slerp(weight, rotation).toRotationMatrix();
        delta.block<3, 1>(0, 3) = weight * correction.block<3, 1>(0, 3);
        world_pose = (anchor_pose * delta * anchor_inverse * world_pose).eval();
        row.pose = ToPose(world_pose);
      }
      const auto scan = ReadScan(frames[index], options);
      if (scan->size() < kMinScanPoints) throw std::runtime_error("A source scan changed during loop rebuilding");
      Cloud positioned;
      pcl::transformPointCloud(*scan, positioned, world_pose);
      AddToMap(result, voxels, positioned, options.voxel_m);
    }
    progress.completed.store(index + 1);
  }
  if (progress.cancel.load()) return std::nullopt;
  return result;
}

fs::path Export(const MethodResult & result, const fs::path & parent, const std::optional<ObstacleLayer> & obstacles)
{
  if (result.map.empty()) throw std::runtime_error("The selected run has no map to export");
  if (!fs::is_directory(parent)) throw std::runtime_error("Choose an existing output folder");
  for (unsigned i = 1; ; ++i) {
    const auto directory = parent / (std::string("Mapping-") + MethodName(result.method) +
      (result.loop_corrected ? "-loop-" : "-") + std::to_string(i));
    if (!fs::create_directory(directory)) continue;
    const auto map_file = directory / "map.pcd";
    const auto pose_file = directory / "trajectory.csv";
    const auto obstacle_file = directory / "obstacles.pcd";
    try {
      WriteMap(map_file, result.map);
      WriteTrajectory(pose_file, result.scans);
      if (obstacles) {
        std::vector<Vec3> points;
        for (const auto & point : result.map) {
          if (obstacles->Contains(point)) points.push_back(point);
        }
        if (!points.empty()) WriteMap(obstacle_file, points);
      }
    } catch (...) {
      std::error_code ignored;
      fs::remove(map_file, ignored);
      fs::remove(pose_file, ignored);
      fs::remove(obstacle_file, ignored);
      fs::remove(directory, ignored);
      throw;
    }
    return directory;
  }
}
}  // namespace lidar_viewer::mapping
