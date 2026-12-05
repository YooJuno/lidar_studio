#include "lidar_viewer/occupancy_grid.hpp"

#include <Eigen/Geometry>

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <limits>
#include <locale>
#include <stdexcept>

namespace lidar_viewer::mapping
{
namespace
{
constexpr double kRayRangeM = 25;
constexpr std::size_t kRaysPerScan = 8192;
constexpr int kMaxSide = 4096;
constexpr std::size_t kMaxCells = 4 * 1024 * 1024;
using Point = Eigen::Vector3d;

Point Vector(const Vec3 & value) {return {value.x, value.y, value.z};}

struct GridBuilder
{
  int width, height;
  double resolution;
  Point lower;
  std::vector<std::int8_t> evidence;
  std::vector<Occupancy> scan_evidence;
  std::vector<int> touched;

  GridBuilder(int w, int h, double cell_size, const Point & minimum)
  : width(w), height(h), resolution(cell_size), lower(minimum), evidence(static_cast<std::size_t>(w)*h),
    scan_evidence(evidence.size(), Occupancy::Unknown) {}

  void ObserveFree(int index)
  {
    auto & measured = scan_evidence[index];
    if (measured == Occupancy::Unknown) {
      touched.push_back(index);
      measured = Occupancy::Free;
    }
  }

  void FinishScan()
  {
    // One update per cell and scan. Repeated clear views can remove a transient return.
    for (const auto index : touched) {
      auto & value = evidence[index];
      value = static_cast<std::int8_t>(std::clamp(value+(scan_evidence[index] == Occupancy::Occupied ? 4 : -1),-12,12));
      scan_evidence[index] = Occupancy::Unknown;
    }
    touched.clear();
  }

  Occupancy At(int x, int y) const
  {
    const auto value = evidence[static_cast<std::size_t>(y)*width+x];
    if (value >= 3) return Occupancy::Occupied;
    if (value < 0) return Occupancy::Free;
    return Occupancy::Unknown;
  }

  void Trace(const Point & origin, const Point & endpoint, bool hit)
  {
    const double start_x = (origin.x()-lower.x())/resolution, start_y = (origin.y()-lower.y())/resolution;
    const double end_x = (endpoint.x()-lower.x())/resolution, end_y = (endpoint.y()-lower.y())/resolution;
    const int x = static_cast<int>(std::floor(start_x)), y = static_cast<int>(std::floor(start_y));
    const int last_x = static_cast<int>(std::floor(end_x)), last_y = static_cast<int>(std::floor(end_y));
    int remaining_x = std::abs(last_x-x), remaining_y = std::abs(last_y-y);
    const double dx = end_x-start_x, dy = end_y-start_y;
    const int step_x = dx > 0 ? 1 : -1;
    const int step_y = dy > 0 ? width : -width;
    constexpr auto infinity = std::numeric_limits<double>::infinity();
    const double advance_x = remaining_x ? 1./std::abs(dx) : infinity;
    const double advance_y = remaining_y ? 1./std::abs(dy) : infinity;
    double next_x = remaining_x ? (x+(step_x > 0 ? 1 : 0)-start_x)/dx : infinity;
    double next_y = remaining_y ? (y+(step_y > 0 ? 1 : 0)-start_y)/dy : infinity;
    const int last_index = last_y*width+last_x;
    for (int index = y*width+x; index != last_index;) {
      ObserveFree(index);
      // Advance both axes at a corner, leaving the cells that only touch it unobserved.
      const double crossing = std::min(next_x,next_y) + 1e-10;
      if (next_x <= crossing) {
        index += step_x;
        next_x = --remaining_x ? next_x+advance_x : infinity;
      }
      if (next_y <= crossing) {
        index += step_y;
        next_y = --remaining_y ? next_y+advance_y : infinity;
      }
    }
    ObserveFree(last_index);
    if (hit) scan_evidence[last_index] = Occupancy::Occupied;
  }

  OccupancyGrid Finish(std::size_t unreadable)
  {
    int left = width, bottom = height, right = -1, top = -1;
    for (int y = 0; y < height; ++y) {
      for (int x = 0; x < width; ++x) {
        if (At(x,y) == Occupancy::Unknown) continue;
        left = std::min(left,x);
        right = std::max(right,x);
        bottom = std::min(bottom,y);
        top = std::max(top,y);
      }
    }
    if (right < left) throw std::runtime_error("No LiDAR rays intersect the selected height band.");
    // Keep a small unobserved border around the evidence.
    left = std::max(0,left-2); right = std::min(width-1,right+2);
    bottom = std::max(0,bottom-2); top = std::min(height-1,top+2);
    OccupancyGrid grid{static_cast<float>(resolution), lower.x()+left*resolution, lower.y()+bottom*resolution,
      right-left+1, top-bottom+1, unreadable, {}};
    grid.cells.reserve(static_cast<std::size_t>(grid.width)*grid.height);
    for (int y = top; y >= bottom; --y) {
      for (int x = left; x <= right; ++x) grid.cells.push_back(At(x,y));
    }
    return grid;
  }
};

void Integrate(GridBuilder & grid, const FrameData & frame, const Point & sensor, const Eigen::Matrix3d & rotation,
  double floor, const ObstacleHeightRange & heights, std::size_t sequence, const Progress & progress)
{
  const double low = floor+heights.minimum_m, high = floor+heights.maximum_m;
  const double to_low = low-sensor.z(), to_high = high-sensor.z();
  const auto count = std::min(frame.points.size(), kRaysPerScan);
  for (std::size_t i = 0; i < count; ++i) {
    if (i % 512 == 0 && progress.cancel.load()) return;
    const auto first = i*frame.points.size()/count, last = (i+1)*frame.points.size()/count;
    const auto & raw = frame.points[first+(i*2654435761u+sequence*2246822519u)%(last-first)];
    const Point local(raw.x,raw.y,raw.z);
    const double distance = local.norm();
    if (!std::isfinite(distance) || distance < .10) continue;
    const Point ray = rotation*local;
    const double ray_end = distance <= kRayRangeM ? 1. : kRayRangeM/distance;
    const bool hit = ray_end == 1. && sensor.z()+ray.z() >= low && sensor.z()+ray.z() <= high;
    double begin = 0, end = ray_end;
    if (std::abs(ray.z()) < 1e-10) {
      if (sensor.z() < low || sensor.z() > high) continue;
    } else {
      const double a = to_low/ray.z(), b = to_high/ray.z();
      begin = std::max(begin,std::min(a,b));
      end = std::min(end,std::max(a,b));
    }
    if (begin < end || (hit && begin == end)) {
      grid.Trace(sensor+begin*ray, sensor+end*ray, hit);
    }
  }
}
}  // namespace

std::optional<OccupancyGrid> BuildOccupancyGrid(const std::vector<FrameHandle> & frames,
  std::size_t first_frame, const MethodResult & map, const GridOptions & options, Progress & progress)
{
  const auto & heights = options.heights;
  const double resolution = options.resolution_m;
  Point up = Vector(heights.up);
  if (!heights.range.Valid() || heights.range.minimum_m == heights.range.maximum_m ||
    !(heights.mount_height_m >= 0 && heights.mount_height_m <= 20) ||
    !(resolution >= .05f && resolution <= .5f) || !up.allFinite() || up.norm() < .1) {
    throw std::invalid_argument("Check the occupancy grid resolution and height band.");
  }
  up.normalize();
  const Point reference = std::abs(up.x()) < .9 ? Point::UnitX() : Point::UnitY();
  const Point east = (reference-up*up.dot(reference)).normalized();
  Eigen::Matrix3d projection;
  projection.row(0) = east.transpose();
  projection.row(1) = up.cross(east).transpose();
  projection.row(2) = up.transpose();

  std::optional<double> floor;
  Point minimum = Point::Constant(std::numeric_limits<double>::infinity()), maximum = -minimum;
  progress.completed.store(0);
  for (const auto & scan : map.scans) {
    if (progress.cancel.load()) return std::nullopt;
    if (scan.frame < first_frame || scan.frame-first_frame >= frames.size()) {
      throw std::invalid_argument("The trajectory does not match this recording.");
    }
    if (!scan.pose) continue;
    const Point sensor = projection*Vector(scan.pose->position);
    if (!sensor.allFinite() || sensor.cwiseAbs().maxCoeff() > 1e6) {
      throw std::runtime_error("Trajectory is outside the local map.");
    }
    if (!floor) floor = sensor.z()-heights.mount_height_m;
    minimum = minimum.cwiseMin(sensor);
    maximum = maximum.cwiseMax(sensor);
  }
  if (!floor) throw std::runtime_error("The selected run has no registered scans.");
  const Point lower = ((minimum.array()-kRayRangeM)/resolution).floor()*resolution-resolution;
  const Point upper = ((maximum.array()+kRayRangeM)/resolution).ceil()*resolution+resolution;
  const Point size = ((upper-lower)/resolution).array().round();
  if (size.x() > kMaxSide || size.y() > kMaxSide || size.x()*size.y() > kMaxCells) {
    throw std::runtime_error("Occupancy grid is too large. Increase cell size or map a shorter range.");
  }
  GridBuilder grid(static_cast<int>(size.x()),static_cast<int>(size.y()),resolution,lower);
  std::size_t unreadable = 0;
  for (std::size_t index = 0; index < map.scans.size(); ++index) {
    if (progress.cancel.load()) return std::nullopt;
    const auto & scan = map.scans[index];
    if (scan.pose) {
      const auto & q = scan.pose->orientation_xyzw;
      const Eigen::Quaterniond orientation(q[3],q[0],q[1],q[2]);
      if (!orientation.coeffs().allFinite() || orientation.squaredNorm() < .1) {
        throw std::runtime_error("Trajectory contains an invalid orientation.");
      }
      try {
        const auto frame = LoadFramePoints(frames[scan.frame-first_frame]);
        Integrate(grid, frame, projection*Vector(scan.pose->position), projection*orientation.normalized().toRotationMatrix(),
          *floor, heights.range, index, progress);
        grid.FinishScan();
      } catch (const std::runtime_error &) {
        ++unreadable;
      }
    }
    progress.completed.store(index+1);
  }
  if (progress.cancel.load()) return std::nullopt;
  return grid.Finish(unreadable);
}

fs::path ExportOccupancyGrid(const OccupancyGrid & grid, const fs::path & parent)
{
  if (grid.width < 1 || grid.height < 1 || grid.cells.size() != static_cast<std::size_t>(grid.width)*grid.height) {
    throw std::invalid_argument("Build a 2D map before exporting.");
  }
  if (!fs::is_directory(parent)) throw std::runtime_error("Choose an existing output folder.");
  for (unsigned i = 1; ; ++i) {
    const auto directory = parent / ("Occupancy-" + std::to_string(i));
    if (!fs::create_directory(directory)) continue;
    const auto image = directory/"map.pgm", metadata = directory/"map.yaml";
    try {
      std::ofstream pgm(image, std::ios::binary);
      pgm.imbue(std::locale::classic());
      pgm << "P5\n" << grid.width << ' ' << grid.height << "\n255\n";
      pgm.write(reinterpret_cast<const char *>(grid.cells.data()), static_cast<std::streamsize>(grid.cells.size()));
      pgm.close();
      if (!pgm) throw std::runtime_error("Could not write map.pgm.");
      std::ofstream yaml(metadata);
      yaml.imbue(std::locale::classic());
      yaml << std::setprecision(9) << "image: map.pgm\nmode: trinary\nresolution: " << grid.resolution_m
        << "\norigin: [" << grid.origin_x_m << ", " << grid.origin_y_m
        << ", 0.0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n";
      yaml.close();
      if (!yaml) throw std::runtime_error("Could not write map.yaml.");
    } catch (...) {
      std::error_code ignored;
      fs::remove(image, ignored);
      fs::remove(metadata, ignored);
      fs::remove(directory, ignored);
      throw;
    }
    return directory;
  }
}
}  // namespace lidar_viewer::mapping
