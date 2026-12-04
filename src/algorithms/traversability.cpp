#include "lidar_viewer/traversability.hpp"

#include <Eigen/Cholesky>
#include <Eigen/Geometry>

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <unordered_map>

namespace lidar_viewer::traversability
{
namespace
{
constexpr float kCellM = .20f;
constexpr float kVerticalCellM = .10f;
constexpr float kGroundSearchM = .65f;
constexpr float kRayRangeM = 14.f;
constexpr std::size_t kRayLimit = 24000;
constexpr std::size_t kVoxelLimit = 3000000;
constexpr std::size_t kObservationWindow = 12;
constexpr float kInfinity = std::numeric_limits<float>::infinity();
using Point = Eigen::Vector3f;
using Index = Eigen::Vector3i;

Point Vector(const Vec3 & p) {return {p.x, p.y, p.z};}
Vec3 Position(const Point & p) {return {p.x(), p.y(), p.z()};}

struct HorizontalFrame
{
  Eigen::Matrix3f basis;

  explicit HorizontalFrame(const Vec3 & up)
  {
    const Point axis = Vector(up);
    if (!axis.allFinite() || axis.norm() < .1f) throw std::invalid_argument("Set a valid vertical alignment");
    const Point z = axis.normalized();
    const Point reference = std::abs(z.x()) < .9f ? Point::UnitX() : Point::UnitY();
    const Point x = (reference - z * z.dot(reference)).normalized();
    basis.col(0) = x;
    basis.col(1) = z.cross(x);
    basis.col(2) = z;
  }

  Point Project(const Point & point) const {return basis.transpose() * point;}
  Vec3 ToMap(const Point & point) const {return Position(basis * point);}
};

struct CellKey
{
  int x, y;
  bool operator==(const CellKey & b) const {return x == b.x && y == b.y;}
};

struct CellHash
{
  std::size_t operator()(const CellKey & cell) const
  {
    return static_cast<std::uint64_t>(static_cast<std::uint32_t>(cell.x))*73856093u ^
      static_cast<std::uint64_t>(static_cast<std::uint32_t>(cell.y))*19349663u;
  }
};

int Bin(float position, float resolution) {return static_cast<int>(std::floor(position/resolution));}
float Middle(int index) {return (static_cast<float>(index)+.5f)*kCellM;}

struct Voxel
{
  float min_hit{kInfinity}, max_hit{-kInfinity};
  std::uint32_t hit_scan{}, free_scan{};
};

bool Recent(std::uint32_t observed, std::uint32_t current)
{
  return observed && current-observed < kObservationWindow;
}

struct Column
{
  int bottom{std::numeric_limits<int>::max()}, top{std::numeric_limits<int>::lowest()};
  std::vector<Voxel> voxels;

  const Voxel * At(int z) const
  {
    return z >= bottom && z <= top ? &voxels[static_cast<std::size_t>(z-bottom)] : nullptr;
  }
};

using Columns = std::unordered_map<CellKey, Column, CellHash>;

struct Footprint
{
  Eigen::Vector2f center, forward, left;
  float expected_ground{};
  Eigen::Matrix3f scan_rotation;
  Point sensor;
};

Footprint MakeFootprint(const mapping::Pose & pose, const HorizontalFrame & frame, const Robot & robot, float mount)
{
  const auto & q = pose.orientation_xyzw;
  const Eigen::Matrix3f rotation =
    frame.basis.transpose()*Eigen::Quaternionf(q[3], q[0], q[1], q[2]).normalized().toRotationMatrix();
  const float yaw = robot.lidar_yaw_deg*kPi/180.f;
  const Point direction = rotation*Point(std::cos(yaw), std::sin(yaw), 0);
  Eigen::Vector2f forward = direction.head<2>();
  if (forward.squaredNorm() < 1e-4f) forward = Eigen::Vector2f::UnitX();
  forward.normalize();
  const Eigen::Vector2f left(-forward.y(), forward.x());
  const Point sensor = frame.Project(Vector(pose.position));
  return {sensor.head<2>() + (robot.lookahead_m-robot.lidar_forward_m)*forward - robot.lidar_left_m*left,
    forward, left, sensor.z()-mount, rotation, sensor};
}

template<class Visit>
void FootprintCells(const Footprint & footprint, const Robot & robot, Visit visit)
{
  // Inspect every cell that could touch the rectangular footprint.
  const float padding = kCellM*.707107f;
  const float length = robot.length_m*.5f + padding, width = robot.width_m*.5f + padding;
  const auto extent = (footprint.forward.cwiseAbs()*length + footprint.left.cwiseAbs()*width).eval();
  for (int y = Bin(footprint.center.y()-extent.y(), kCellM); y <= Bin(footprint.center.y()+extent.y(), kCellM); ++y) {
    for (int x = Bin(footprint.center.x()-extent.x(), kCellM); x <= Bin(footprint.center.x()+extent.x(), kCellM); ++x) {
      const Eigen::Vector2f offset = Eigen::Vector2f(Middle(x), Middle(y))-footprint.center;
      if (std::abs(footprint.forward.dot(offset)) <= length && std::abs(footprint.left.dot(offset)) <= width) {
        visit(CellKey{x,y}, offset);
      }
    }
  }
}

void TraceRay(Columns & field, const Point & origin, const Point & endpoint, bool hit, std::uint32_t scan)
{
  const Point resolution(kCellM, kCellM, kVerticalCellM);
  const Point start = origin.cwiseQuotient(resolution);
  const Point end = endpoint.cwiseQuotient(resolution);
  Index cell = start.array().floor().cast<int>();
  const Index last = end.array().floor().cast<int>();
  const Point delta = end-start;
  Point boundary = Point::Constant(kInfinity), increment = boundary;
  Index step = Index::Zero();
  for (int axis = 0; axis < 3; ++axis) {
    if (delta[axis] == 0) continue;
    step[axis] = delta[axis] > 0 ? 1 : -1;
    increment[axis] = 1.f / std::abs(delta[axis]);
    boundary[axis] = (cell[axis]+(step[axis] > 0 ? 1 : 0)-start[axis])/delta[axis];
  }
  const Index origin_cell = cell;
  // Simultaneous boundary crossings skip cells that the ray only touches at an edge.
  for (;;) {
    const bool terminal = cell == last;
    const auto column = field.find({cell.x(), cell.y()});
    if (column != field.end() && cell.z() >= column->second.bottom && cell.z() <= column->second.top) {
      auto & voxel = column->second.voxels[static_cast<std::size_t>(cell.z()-column->second.bottom)];
      if (terminal && hit) {
        if (voxel.hit_scan != scan) {
          voxel.min_hit = kInfinity;
          voxel.max_hit = -kInfinity;
          voxel.hit_scan = scan;
        }
        voxel.min_hit = std::min(voxel.min_hit, endpoint.z());
        voxel.max_hit = std::max(voxel.max_hit, endpoint.z());
      } else if (!terminal && cell != origin_cell) {
        voxel.free_scan = scan;
      }
    }
    if (terminal) break;
    // Axes already in the terminal bin must not advance beyond it due to rounding.
    for (int axis = 0; axis < 3; ++axis) if (cell[axis] == last[axis]) boundary[axis] = kInfinity;
    const float next = boundary.minCoeff();
    for (int axis = 0; axis < 3; ++axis) {
      if (boundary[axis] <= next+1e-6f) {
        cell[axis] += step[axis];
        boundary[axis] += increment[axis];
      }
    }
  }
}

void Integrate(Columns & field, const FrameData & scan, const Footprint & footprint,
  std::uint32_t sequence, const mapping::Progress & progress)
{
  const auto count = std::min(scan.points.size(), kRayLimit);
  for (std::size_t i = 0; i < count; ++i) {
    if (i % 512 == 0 && progress.cancel.load()) break;
    const auto first = i*scan.points.size()/count;
    const auto last = (i+1)*scan.points.size()/count;
    // Vary the phase across packets so downsampling cannot repeatedly select the same laser channels.
    const auto phase = static_cast<std::uint32_t>(i)*2654435761u + sequence*2246822519u;
    const auto & raw = scan.points[first+phase%(last-first)];
    const Point local(raw.x, raw.y, raw.z);
    const float length = local.norm();
    if (!std::isfinite(length) || length < .1f) continue;
    const bool hit = length <= kRayRangeM;
    const Point endpoint = footprint.sensor + footprint.scan_rotation*(hit ? local : (local*(kRayRangeM/length)).eval());
    TraceRay(field, footprint.sensor, endpoint, hit, sequence);
  }
}

std::optional<float> GroundAt(const Column & column, float expected, std::uint32_t scan)
{
  const float low = expected-kGroundSearchM, high = expected+kGroundSearchM;
  for (int z = Bin(low, kVerticalCellM); z <= Bin(high, kVerticalCellM); ++z) {
    const auto * voxel = column.At(z);
    if (voxel && Recent(voxel->hit_scan,scan) && voxel->min_hit >= low && voxel->min_hit <= high) return voxel->min_hit;
  }
  return std::nullopt;
}

std::array<Vec3, 8> Body(const HorizontalFrame & frame, const Footprint & footprint, const Robot & robot,
  const Point & plane)
{
  std::array<Vec3, 8> body;
  for (unsigned i = 0; i < body.size(); ++i) {
    const auto offset = (footprint.forward*((i&1u ? .5f : -.5f)*robot.length_m) +
      footprint.left*((i&2u ? .5f : -.5f)*robot.width_m)).eval();
    const float floor = plane.dot(Point(offset.x(), offset.y(), 1));
    const auto point = (footprint.center + offset).eval();
    body[i] = frame.ToMap({point.x(), point.y(), floor + (i&4u ? robot.height_m : 0.f)});
  }
  return body;
}

Sample Evaluate(std::size_t frame_number, const Columns & field, const Footprint & footprint,
  const HorizontalFrame & frame, const Robot & robot, std::uint32_t scan)
{
  Sample result;
  result.frame = frame_number;
  result.center = frame.ToMap({footprint.center.x(), footprint.center.y(), footprint.expected_ground});
  result.body = Body(frame, footprint, robot, {0, 0, footprint.expected_ground});

  Eigen::Matrix3f normal = Eigen::Matrix3f::Zero();
  Point targets = Point::Zero();
  std::size_t footprint_cells = 0;
  std::array<bool, 4> support{};
  std::unordered_map<CellKey, float, CellHash> elevations;
  FootprintCells(footprint, robot, [&](CellKey key, const Eigen::Vector2f & offset) {
    ++footprint_cells;
    const auto height = GroundAt(field.at(key), footprint.expected_ground, scan);
    if (!height) return;
    elevations.emplace(key, *height);
    const unsigned side = (footprint.forward.dot(offset) >= 0 ? 1u : 0u) |
      (footprint.left.dot(offset) >= 0 ? 2u : 0u);
    support[side] = true;
    const Point row(offset.x(), offset.y(), 1);
    normal.noalias() += row*row.transpose();
    targets += row*(*height-footprint.expected_ground);
  });
  if (elevations.size()*2 < footprint_cells || !std::all_of(support.begin(), support.end(), [](bool on) {return on;})) {
    return result;
  }

  const Eigen::LDLT<Eigen::Matrix3f> fit(normal);
  if (fit.info() != Eigen::Success || fit.vectorD().minCoeff() < 1e-4f) return result;
  Point plane = fit.solve(targets);
  if (!plane.allFinite()) return result;
  result.slope_deg = std::atan(plane.head<2>().norm())*180.f/kPi;
  plane.z() += footprint.expected_ground;
  result.center = frame.ToMap({footprint.center.x(), footprint.center.y(), plane.z()});
  result.body = Body(frame, footprint, robot, plane);

  float step = 0;
  for (const auto & [key, height] : elevations) {
    for (const auto neighbor : {CellKey{key.x+1,key.y}, CellKey{key.x,key.y+1}}) {
      const auto adjacent = elevations.find(neighbor);
      if (adjacent != elevations.end()) step = std::max(step, std::abs(height-adjacent->second));
    }
  }
  result.step_m = step;
  const float slope_step = kCellM*std::tan(robot.max_slope_deg*kPi/180.f);
  if (step > std::max(robot.max_step_m, slope_step+.02f)) {
    result.status = Status::Step;
    return result;
  }
  if (*result.slope_deg > robot.max_slope_deg) {
    result.status = Status::Slope;
    return result;
  }

  std::size_t observed = 0, volume = 0;
  FootprintCells(footprint, robot, [&](CellKey key, const Eigen::Vector2f & offset) {
    const float floor = plane.dot(Point(offset.x(), offset.y(), 1));
    const float bottom = floor+robot.clearance_m, top = floor+robot.height_m;
    const auto & column = field.at(key);
    for (int z = Bin(bottom, kVerticalCellM); z <= Bin(top, kVerticalCellM); ++z) {
      ++volume;
      const auto * voxel = column.At(z);
      if (!voxel) continue;
      if (Recent(voxel->hit_scan,scan) && voxel->min_hit <= top && voxel->max_hit >= bottom) {
        if (!result.collision) {
          result.collision = frame.ToMap({Middle(key.x), Middle(key.y), std::max(bottom,voxel->min_hit)});
        }
      }
      observed += Recent(voxel->free_scan,scan);
    }
  });
  result.observed_fraction = volume ? static_cast<float>(observed)/volume : 0.f;
  if (result.collision) result.status = Status::Collision;
  else if (observed == volume && elevations.size() == footprint_cells) result.status = Status::Clear;
  return result;
}

void Validate(const Robot & robot, float mount)
{
  if (!(robot.length_m >= .4f && robot.length_m <= 8.f && robot.width_m >= .4f && robot.width_m <= 5.f &&
        robot.height_m >= .2f && robot.height_m <= 5.f && robot.clearance_m >= 0 && robot.clearance_m < robot.height_m &&
        robot.max_slope_deg >= 0 && robot.max_slope_deg <= 50.f && robot.max_step_m >= 0 && robot.max_step_m <= 1.f &&
        std::abs(robot.lidar_forward_m) <= 5.f && std::abs(robot.lidar_left_m) <= 5.f &&
        std::abs(robot.lidar_yaw_deg) <= 180.f && robot.lookahead_m >= 0 && robot.lookahead_m <= 8.f &&
        mount >= 0 && mount <= 20.f)) {
    throw std::invalid_argument("Robot dimensions, mounting or terrain limits are out of range");
  }
}
}  // namespace

const char * StatusName(Status status)
{
  switch (status) {
    case Status::Unknown: return "Unobserved";
    case Status::Clear: return "Clear";
    case Status::Slope: return "Slope limit";
    case Status::Step: return "Step limit";
    case Status::Collision: return "Body collision";
  }
  return "Unobserved";
}

std::optional<Result> Analyze(const std::vector<FrameHandle> & frames, std::size_t first_frame,
  const mapping::MethodResult & map, const Robot & robot, float mount_height_m,
  const Vec3 & map_up, mapping::Progress & progress)
{
  Validate(robot, mount_height_m);
  if (map.scans.size() > std::numeric_limits<std::uint32_t>::max()) throw std::invalid_argument("Scan range is too large");
  progress.completed.store(0);
  const HorizontalFrame horizontal(map_up);
  Columns field;
  std::vector<std::optional<Footprint>> footprints;
  footprints.reserve(map.scans.size());
  std::size_t voxel_count = 0;
  for (const auto & scan : map.scans) {
    if (progress.cancel.load()) return std::nullopt;
    if (scan.frame < first_frame || scan.frame-first_frame >= frames.size()) {
      throw std::invalid_argument("The trajectory does not match this recording");
    }
    auto & footprint = footprints.emplace_back();
    if (!scan.pose) continue;
    const auto point = Vector(scan.pose->position);
    if (!point.allFinite() || point.cwiseAbs().maxCoeff() > 1e6f) throw std::runtime_error("Trajectory is outside the local map");
    const auto & q = scan.pose->orientation_xyzw;
    const Eigen::Vector4f orientation(q[0],q[1],q[2],q[3]);
    if (!orientation.allFinite() || orientation.squaredNorm() < .1f) {
      throw std::runtime_error("Trajectory contains an invalid orientation");
    }
    footprint = MakeFootprint(*scan.pose, horizontal, robot, mount_height_m);
    const int low = Bin(footprint->expected_ground-kGroundSearchM-.2f, kVerticalCellM);
    const int high = Bin(footprint->expected_ground+kGroundSearchM+robot.height_m, kVerticalCellM);
    FootprintCells(*footprint, robot, [&](CellKey key, const Eigen::Vector2f &) {
      auto & column = field[key];
      if (column.bottom <= column.top) voxel_count -= static_cast<std::size_t>(column.top-column.bottom+1);
      column.bottom = std::min(column.bottom,low);
      column.top = std::max(column.top,high);
      voxel_count += static_cast<std::size_t>(column.top-column.bottom+1);
      if (voxel_count > kVoxelLimit) throw std::runtime_error("Route exceeds the terrain grid limit. Select a shorter scan range.");
    });
  }
  for (auto & [key, column] : field) column.voxels.resize(static_cast<std::size_t>(column.top-column.bottom+1));
  Result result;
  result.samples.reserve(map.scans.size());
  for (std::size_t i = 0; i < footprints.size(); ++i) {
    if (progress.cancel.load()) return std::nullopt;
    const auto sequence = static_cast<std::uint32_t>(i+1);
    if (footprints[i]) {
      try {
        const auto scan = LoadFrame(frames[map.scans[i].frame-first_frame], FrameIntensity::Original, FrameReadIsolation::Independent);
        Integrate(field, scan, *footprints[i], sequence, progress);
      } catch (const std::runtime_error &) {
        ++result.unreadable_scans;
      }
      if (progress.cancel.load()) return std::nullopt;
      result.samples.push_back(Evaluate(map.scans[i].frame, field, *footprints[i], horizontal, robot, sequence));
    } else {
      Sample unknown;
      unknown.frame = map.scans[i].frame;
      result.samples.push_back(unknown);
    }
    progress.completed.store(i+1);
  }
  return result;
}
}  // namespace lidar_viewer::traversability
