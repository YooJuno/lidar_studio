#include "mapping_preview.hpp"

#include <Eigen/Geometry>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <unordered_set>

namespace lidar_viewer::mapping {
namespace {
using Clock = std::chrono::steady_clock;
constexpr std::size_t kPreviewPoints = 16000;
constexpr std::size_t kPreviewPoses = 2000;

Eigen::Isometry3f Transform(const Pose & pose)
{
  const auto & q = pose.orientation_xyzw;
  Eigen::Isometry3f value = Eigen::Isometry3f::Identity();
  value.linear() = Eigen::Quaternionf(q[3],q[0],q[1],q[2]).normalized().toRotationMatrix();
  value.translation() = Eigen::Vector3f(pose.position.x,pose.position.y,pose.position.z);
  return value;
}

Pose TransformPose(const Eigen::Isometry3f & basis, const Pose & pose)
{
  const Eigen::Isometry3f value = basis*Transform(pose);
  const Eigen::Quaternionf q(value.linear());
  return {{value.translation().x(),value.translation().y(),value.translation().z()},{q.x(),q.y(),q.z(),q.w()}};
}

struct CellHash
{
  std::size_t operator()(const std::array<int,3> & cell) const
  {
    return static_cast<std::size_t>(static_cast<unsigned>(cell[0])*73856093u ^
      static_cast<unsigned>(cell[1])*19349663u ^ static_cast<unsigned>(cell[2])*83492791u);
  }
};
}  // namespace

struct PreviewPublisher::Impl
{
  const std::vector<FrameHandle> & frames;
  const Options & options;
  Progress & progress;
  Clock::time_point next{};
  std::size_t consumed{};
  float leaf;
  std::optional<Eigen::Isometry3f> origin;
  std::unordered_set<std::array<int,3>,CellHash> cells;
  std::vector<Vec3> points;

  Impl(const std::vector<FrameHandle> & input, const Options & settings, Progress & state)
  : frames(input),options(settings),progress(state),leaf(std::max(.65f,settings.voxel_m)) {}

  void Add(Vec3 p)
  {
    if (!(std::abs(p.x)<1e7f && std::abs(p.y)<1e7f && std::abs(p.z)<1e7f)) return;
    for (;;) {
      const std::array<int,3> key{static_cast<int>(std::floor(p.x/leaf)),
        static_cast<int>(std::floor(p.y/leaf)),static_cast<int>(std::floor(p.z/leaf))};
      if (cells.count(key)) return;
      if (points.size()<kPreviewPoints) {
        cells.insert(key);
        points.push_back(p);
        return;
      }
      // Keep accepting new areas on long recordings by coarsening the preview.
      leaf *= 1.5f;
      auto old = std::move(points);
      points.clear();
      cells.clear();
      for (const auto & point : old) Add(point);
    }
  }

  void Sample(const MethodResult & estimate, std::size_t processed)
  {
    if (!origin) {
      const auto first = std::find_if(estimate.scans.begin(),estimate.scans.begin()+processed,
        [](const ScanResult & row) {return row.pose.has_value();});
      origin = Transform(*first->pose).inverse();
    }
    Options sampling = options;
    sampling.voxel_m = std::min(leaf,2.f);
    const auto count = std::min<std::size_t>(3,processed-consumed);
    for (std::size_t i=0;i<count && !progress.cancel.load();++i) {
      const auto index = consumed+(i+1)*(processed-consumed)/count-1;
      const auto & row = estimate.scans[index];
      if (!row.pose) continue;
      try {
        for (const auto & point : LoadScanOverlay(frames[index],sampling,TransformPose(*origin,*row.pose)).points) Add(point);
      } catch (const std::runtime_error &) {
        // Preview reads can fail independently of the estimator.
      }
    }
  }

  void Update(const MethodResult & estimate, std::size_t processed)
  {
    if (Clock::now() < next || progress.cancel.load()) return;
    while (processed>consumed && !estimate.scans[processed-1].pose) --processed;
    if (processed<=consumed) return;
    next = Clock::now()+std::chrono::milliseconds(200);

    auto snapshot = std::make_shared<MappingPreview>();
    snapshot->frame = estimate.scans[processed-1].frame;
    snapshot->map.method = estimate.method;
    if (estimate.map.empty()) {
      Sample(estimate,processed);
      snapshot->map.map = points;
    } else {
      const auto step = std::max<std::size_t>(1,(estimate.map.size()+kPreviewPoints-1)/kPreviewPoints);
      for (std::size_t i=0;i<estimate.map.size();i+=step) snapshot->map.map.push_back(estimate.map[i]);
    }
    consumed = processed;
    const auto step = std::max<std::size_t>(1,(processed+kPreviewPoses-1)/kPreviewPoses);
    for (std::size_t i=0;i<processed;i+=step) snapshot->map.scans.push_back(estimate.scans[i]);
    if (snapshot->map.scans.back().frame!=snapshot->frame) snapshot->map.scans.push_back(estimate.scans[processed-1]);
    if (origin) for (auto & row : snapshot->map.scans) if (row.pose) row.pose = TransformPose(*origin,*row.pose);
    if (!progress.cancel.load()) std::atomic_store(&progress.preview,std::shared_ptr<const MappingPreview>(std::move(snapshot)));
  }
};

PreviewPublisher::PreviewPublisher(const std::vector<FrameHandle> & frames, const Options & options,
  Progress & progress, bool foreground)
{
  if (foreground && progress.show_preview) impl_ = std::make_unique<Impl>(frames,options,progress);
}
PreviewPublisher::~PreviewPublisher() = default;

void PreviewPublisher::Update(const MethodResult & estimate, std::size_t processed)
{
  if (impl_) impl_->Update(estimate,processed);
}
}  // namespace lidar_viewer::mapping
