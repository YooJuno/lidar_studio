#include "lidar_viewer/occupancy_grid.hpp"
#include "lidar_viewer/roi.hpp"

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
constexpr std::size_t kMaxRaysPerScan = 65536;
constexpr int kMaxSide = 4096;
constexpr std::size_t kMaxCells = 4 * 1024 * 1024;
constexpr double kGroundPatchM = .35;
constexpr float kGroundBandM = .10f;
constexpr float kTerrainNoiseM = .025f;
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

  template<class Visit>
  void WalkRay(const Point & origin, const Point & endpoint, Visit visit) const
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
    double entered = 0.;
    for (int index = y*width+x;;) {
      const bool terminal = index == last_index;
      const double leaving = terminal ? 1. : std::clamp(std::min(next_x,next_y),entered,1.);
      visit(index,entered,leaving,terminal);
      if (terminal) break;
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
      entered = leaving;
    }
  }

  void ObserveHit(int index)
  {
    ObserveFree(index);
    scan_evidence[index] = Occupancy::Occupied;
  }

  void Trace(const Point & origin, const Point & endpoint, bool hit)
  {
    WalkRay(origin,endpoint,[&](int index, double, double, bool terminal) {
      if (terminal && hit) ObserveHit(index);
      else ObserveFree(index);
    });
  }

  OccupancyGrid Finish(std::size_t unreadable, bool allow_unobserved)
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
    if (right < left) {
      if (!allow_unobserved) throw std::runtime_error("No LiDAR rays intersect the selected height band.");
      left = 0; bottom = 0; right = width-1; top = height-1;
    }
    // Keep a small unobserved border around the evidence.
    left = std::max(0,left-2); right = std::min(width-1,right+2);
    bottom = std::max(0,bottom-2); top = std::min(height-1,top+2);
    OccupancyGrid grid{static_cast<float>(resolution), lower.x()+left*resolution, lower.y()+bottom*resolution,
      right-left+1, top-bottom+1, unreadable, {}, std::nullopt};
    grid.cells.reserve(static_cast<std::size_t>(grid.width)*grid.height);
    for (int y = top; y >= bottom; --y) {
      for (int x = left; x <= right; ++x) grid.cells.push_back(At(x,y));
    }
    return grid;
  }
};

struct RaySampling
{
  std::size_t limit;
  const PreparedRoi * sensor_roi;
};

template<class Visit>
void SampleRays(const FrameData & frame, const Eigen::Matrix3d & rotation, std::size_t sequence,
  const Progress & progress, const RaySampling & sampling, Visit visit)
{
  const auto count = std::min(frame.points.size(),sampling.limit);
  for (std::size_t i = 0; i < count; ++i) {
    if (i % 512 == 0 && progress.cancel.load()) return;
    const auto first = i*frame.points.size()/count, last = (i+1)*frame.points.size()/count;
    const auto & raw = frame.points[first+(i*2654435761u+sequence*2246822519u)%(last-first)];
    if (sampling.sensor_roi && !sampling.sensor_roi->Contains({raw.x,raw.y,raw.z})) continue;
    const Point local(raw.x,raw.y,raw.z);
    const double distance = local.norm();
    if (!std::isfinite(distance) || distance < .10) continue;
    const Point ray = rotation*local;
    visit(ray,distance <= kRayRangeM ? 1. : kRayRangeM/distance);
  }
}

void Integrate(GridBuilder & grid, const FrameData & frame, const Point & sensor, const Eigen::Matrix3d & rotation,
  double floor, const ObstacleHeightRange & heights, std::size_t sequence, const Progress & progress,
  const RaySampling & sampling)
{
  const double low = floor+heights.minimum_m, high = floor+heights.maximum_m;
  const double to_low = low-sensor.z(), to_high = high-sensor.z();
  SampleRays(frame,rotation,sequence,progress,sampling,[&](const Point & ray, double ray_end) {
    const bool hit = ray_end == 1. && sensor.z()+ray.z() >= low && sensor.z()+ray.z() <= high;
    double begin = 0, end = ray_end;
    if (std::abs(ray.z()) < 1e-10) {
      if (sensor.z() < low || sensor.z() > high) return;
    } else {
      const double a = to_low/ray.z(), b = to_high/ray.z();
      begin = std::max(begin,std::min(a,b));
      end = std::min(end,std::max(a,b));
    }
    if (begin < end || (hit && begin == end)) {
      grid.Trace(sensor+begin*ray, sensor+end*ray, hit);
    }
  });
}

struct GroundPatch
{
  float lowest{std::numeric_limits<float>::infinity()};
  float x{}, y{}, z{}, dx{}, dy{};
  unsigned count{}, quadrants{};
  bool anchor{false}, connected{false}, blocked{false};

  bool Supported() const {return count >= 3 && (quadrants & (quadrants-1u)) != 0;}

  void Observe(float sx, float sy, float height, unsigned quadrant, bool close_to_pose)
  {
    if (height > lowest+kGroundBandM) return;
    if (height < lowest-kGroundBandM) *this = {};
    lowest = std::min(lowest,height);
    const float weight = 1.f/static_cast<float>(++count);
    x += (sx-x)*weight;
    y += (sy-y)*weight;
    z += (height-z)*weight;
    quadrants |= quadrant;
    anchor |= close_to_pose;
  }
};

struct TerrainField
{
  int stride, width, height;
  float cell_size;
  std::vector<GroundPatch> patches;

  explicit TerrainField(const GridBuilder & grid)
  : stride(static_cast<int>(std::ceil(kGroundPatchM/grid.resolution))),
    width((grid.width+stride-1)/stride), height((grid.height+stride-1)/stride),
    cell_size(static_cast<float>(stride*grid.resolution)), patches(static_cast<std::size_t>(width)*height) {}

  const GroundPatch & At(int index, int grid_width) const
  {
    return patches[(index/grid_width/stride)*width+(index%grid_width/stride)];
  }

  void Observe(const GridBuilder & grid, const Point & point, const Point & sensor, float mount)
  {
    const double relative_x = point.x()-grid.lower.x(), relative_y = point.y()-grid.lower.y();
    const auto x = static_cast<int>(std::floor(relative_x/(stride*grid.resolution)));
    const auto y = static_cast<int>(std::floor(relative_y/(stride*grid.resolution)));
    if (x < 0 || x >= width || y < 0 || y >= height) return;
    const double distance = (point-sensor).head<2>().norm();
    const double from_ground = point.z()-(sensor.z()-mount);
    // Use the registered sensor height as a prior. Return support and connectivity
    // below decide whether a patch can actually supply ground evidence.
    if (std::abs(from_ground) > std::min(2.5,.30+.70*distance)) return;
    const unsigned quadrant = (relative_x >= (x+.5)*stride*grid.resolution ? 1u : 0u) |
      (relative_y >= (y+.5)*stride*grid.resolution ? 2u : 0u);
    // Taller mounts have a larger blind area below the lowest laser beam.
    const double anchor_range = std::clamp(2.*mount+.75,2.5,kRayRangeM);
    patches[y*width+x].Observe(static_cast<float>(relative_x),static_cast<float>(relative_y),
      static_cast<float>(point.z()-grid.lower.z()),1u<<quadrant,distance <= anchor_range && std::abs(from_ground) <= .25);
  }

  int Neighbor(int index, int dx, int dy) const
  {
    const int x = index%width+dx, y = index/width+dy;
    return x >= 0 && x < width && y >= 0 && y < height ? y*width+x : -1;
  }

  float Separation(const GroundPatch & a, const GroundPatch & b, bool x_axis) const
  {
    return std::max(.65f*cell_size,std::abs(x_axis ? b.x-a.x : b.y-a.y));
  }

  void ConnectGround(const GridTerrainOptions & settings, const Progress & progress)
  {
    std::vector<int> connected;
    for (int i=0; i<static_cast<int>(patches.size()); ++i) {
      auto & patch = patches[i];
      if (patch.anchor && patch.Supported()) {
        patch.connected = true;
        connected.push_back(i);
      }
    }
    constexpr std::array<std::pair<int,int>,4> directions{{{-1,0},{1,0},{0,-1},{0,1}}};
    const float limit = std::tan(settings.max_slope_deg*kPi/180.f);
    for (std::size_t i=0; i<connected.size(); ++i) {
      if (i%1024 == 0 && progress.cancel.load()) return;
      const int index = connected[i];
      auto & patch = patches[index];
      for (const auto & [dx,dy] : directions) {
        const int adjacent = Neighbor(index,dx,dy);
        if (adjacent < 0 || !patches[adjacent].Supported()) continue;
        auto & other = patches[adjacent];
        const float delta = std::abs(patch.z-other.z);
        // A large jump is a discontinuity, not support for the other surface.
        if (delta > std::max({.45f, settings.max_step_m+kTerrainNoiseM, cell_size*.9f})) continue;
        if (!other.connected) {
          other.connected = true;
          connected.push_back(adjacent);
        }
      }
    }
    for (const int index : connected) {
      if (progress.cancel.load()) return;
      auto & patch = patches[index];
      std::array<std::optional<float>,4> derivatives;
      for (std::size_t i=0; i<directions.size(); ++i) {
        const auto [dx,dy] = directions[i];
        const int adjacent = Neighbor(index,dx,dy);
        if (adjacent < 0 || !patches[adjacent].Supported()) continue;
        const auto & other = patches[adjacent];
        const float distance = Separation(patch,other,dx != 0);
        const float delta = other.z-patch.z;
        if (other.connected) derivatives[i] = delta*static_cast<float>(dx+dy)/distance;
      }
      // Opposite neighbors distinguish a sustained grade from a single change in level.
      const auto grade = [](std::optional<float> before, std::optional<float> after) {
        return before && after && *before * *after > 0 ?
          std::copysign(std::min(std::abs(*before),std::abs(*after)),*before) : 0.f;
      };
      patch.dx = grade(derivatives[0],derivatives[1]);
      patch.dy = grade(derivatives[2],derivatives[3]);
      patch.blocked |= std::hypot(patch.dx,patch.dy) > limit+kTerrainNoiseM/cell_size;
    }
    for (const int index : connected) {
      if (progress.cancel.load()) return;
      auto & patch = patches[index];
      for (const auto & [dx,dy] : directions) {
        const int adjacent = Neighbor(index,dx,dy);
        if (adjacent < 0 || !patches[adjacent].Supported()) continue;
        const auto & other = patches[adjacent];
        const float rise = other.z-patch.z;
        if (std::abs(rise) <= settings.max_step_m+kTerrainNoiseM) continue;
        const bool x_axis = dx != 0;
        const float direction = static_cast<float>(dx+dy);
        const float distance = Separation(patch,other,x_axis);
        const auto continuous = [&](const GroundPatch & candidate) {
          const float grade = (x_axis ? candidate.dx : candidate.dy)*direction;
          return candidate.connected && std::abs(grade) <= limit+kTerrainNoiseM/cell_size &&
            std::abs(rise-grade*distance) <= 2*kTerrainNoiseM;
        };
        // A permissive ramp setting must not also permit an abrupt step.
        if (!continuous(patch) && !continuous(other)) patch.blocked = true;
      }
    }
  }
};

void IntegrateTerrain(GridBuilder & grid, const TerrainField & terrain, const FrameData & frame,
  const Point & sensor, const Eigen::Matrix3d & rotation, const ObstacleHeightRange & heights,
  std::size_t sequence, const Progress & progress, const RaySampling & sampling)
{
  const float low = std::max(heights.minimum_m,kTerrainNoiseM);
  SampleRays(frame,rotation,sequence,progress,sampling,[&](const Point & ray, double ray_end) {
    const Point start = sensor-grid.lower, direction = ray_end*ray;
    grid.WalkRay(sensor,sensor+direction,[&](int index, double entry, double exit, bool terminal) {
      const auto & patch = terrain.At(index,grid.width);
      if (!patch.connected) return;
      const double z0 = start.z()-(patch.z+patch.dx*(start.x()-patch.x)+patch.dy*(start.y()-patch.y));
      const double dz = direction.z()-patch.dx*direction.x()-patch.dy*direction.y();
      const double a = z0+entry*dz, b = z0+exit*dz;
      if (terminal && ray_end == 1. && b >= low && b <= heights.maximum_m) grid.ObserveHit(index);
      else if (exit > entry && std::max(a,b) >= low && std::min(a,b) <= heights.maximum_m) grid.ObserveFree(index);
    });
  });
}

bool ExpandFootprint(OccupancyGrid & grid, float radius, const Progress & progress)
{
  if (radius <= 0) return true;
  const int extent = static_cast<int>(std::ceil(radius/grid.resolution_m));
  static constexpr unsigned occupied = 1, unknown = 2;
  std::vector<unsigned char> rows(grid.cells.size());
  const auto pixel = [&](int x, int y) {return static_cast<std::size_t>(y)*grid.width+x;};
  // Separable square window, conservative for a body at any heading.
  const auto sweep = [extent](int length, auto read, auto write) {
    int obstacles = 0, gaps = 0;
    const auto count = [&](int index, int sign) {
      const unsigned value = index >= 0 && index < length ? read(index) : unknown;
      if (value & occupied) obstacles += sign;
      if (value & unknown) gaps += sign;
    };
    for (int i=-extent; i<=extent; ++i) count(i,1);
    for (int i=0; i<length; ++i) {
      write(i,(obstacles ? occupied : 0u) | (gaps ? unknown : 0u));
      count(i-extent,-1);
      count(i+extent+1,1);
    }
  };
  for (int y=0; y<grid.height; ++y) {
    if (progress.cancel.load()) return false;
    sweep(grid.width,[&](int x) {
      const auto cell = grid.cells[pixel(x,y)];
      return cell == Occupancy::Occupied ? occupied : cell == Occupancy::Unknown ? unknown : 0u;
    },[&](int x,unsigned flags) {rows[pixel(x,y)] = static_cast<unsigned char>(flags);});
  }
  for (int x=0; x<grid.width; ++x) {
    if (progress.cancel.load()) return false;
    sweep(grid.height,[&](int y) {return rows[pixel(x,y)];},[&](int y,unsigned flags) {
      auto & cell = grid.cells[pixel(x,y)];
      if (cell != Occupancy::Free) return;
      if (flags & occupied) cell = Occupancy::Occupied;
      else if (flags & unknown) cell = Occupancy::Unknown;
    });
  }
  return true;
}
}  // namespace

std::optional<OccupancyGrid> BuildOccupancyGrid(const std::vector<FrameHandle> & frames,
  std::size_t first_frame, const MethodResult & map, const GridOptions & options, Progress & progress,
  const PreparedRoi * sensor_roi)
{
  const auto & heights = options.heights;
  const RaySampling sampling{std::clamp<std::size_t>(options.rays_per_scan,1,kMaxRaysPerScan),sensor_roi};
  const double resolution = options.resolution_m;
  Point up = Vector(heights.up);
  if (!heights.range.Valid() || heights.range.minimum_m == heights.range.maximum_m ||
    !(heights.mount_height_m >= 0 && heights.mount_height_m <= 20) ||
    !(resolution >= .05f && resolution <= .5f) || !up.allFinite() || up.norm() < .1) {
    throw std::invalid_argument("Check the occupancy grid resolution and height band.");
  }
  if (options.terrain && !(
      options.terrain->max_slope_deg >= 0 && options.terrain->max_slope_deg <= 50 &&
      options.terrain->max_step_m >= 0 && options.terrain->max_step_m <= 1 &&
      options.terrain->footprint_radius_m >= 0 && options.terrain->footprint_radius_m <= 5)) {
    throw std::invalid_argument("Check the robot footprint, maximum slope and maximum step.");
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
  const auto read_scans = [&](std::size_t already_completed, auto visit) {
    std::size_t unreadable = 0;
    for (std::size_t index = 0; index < map.scans.size() && !progress.cancel.load(); ++index) {
      const auto & scan = map.scans[index];
      if (scan.pose) {
        const auto & q = scan.pose->orientation_xyzw;
        const Eigen::Quaterniond orientation(q[3],q[0],q[1],q[2]);
        if (!orientation.coeffs().allFinite() || orientation.squaredNorm() < .1) {
          throw std::runtime_error("Trajectory contains an invalid orientation.");
        }
        try {
          const auto frame = LoadFramePoints(frames[scan.frame-first_frame]);
          visit(frame,projection*Vector(scan.pose->position),projection*orientation.normalized().toRotationMatrix(),index);
        } catch (const std::runtime_error &) {
          ++unreadable;
        }
      }
      progress.completed.store(already_completed+index+1);
    }
    return unreadable;
  };
  std::optional<TerrainField> terrain;
  if (options.terrain) {
    terrain.emplace(grid);
    read_scans(0,[&](const FrameData & frame, const Point & sensor, const Eigen::Matrix3d & rotation, std::size_t index) {
      SampleRays(frame,rotation,index,progress,sampling,[&](const Point & ray, double end) {
        if (end == 1.) terrain->Observe(grid,sensor+ray,sensor,heights.mount_height_m);
      });
    });
    if (progress.cancel.load()) return std::nullopt;
    terrain->ConnectGround(*options.terrain,progress);
    if (progress.cancel.load()) return std::nullopt;
    if (!options.allow_unobserved &&
        std::none_of(terrain->patches.begin(),terrain->patches.end(),[](const auto & patch) {return patch.connected;})) {
      throw std::runtime_error("No measured ground near the registered poses. Check LiDAR mount height.");
    }
  }
  const auto unreadable = read_scans(terrain ? map.scans.size() : 0,
    [&](const FrameData & frame, const Point & sensor, const Eigen::Matrix3d & rotation, std::size_t index) {
      if (terrain) IntegrateTerrain(grid,*terrain,frame,sensor,rotation,heights.range,index,progress,sampling);
      else Integrate(grid,frame,sensor,rotation,*floor,heights.range,index,progress,sampling);
    grid.FinishScan();
  });
  if (progress.cancel.load()) return std::nullopt;
  if (terrain) {
    for (int index=0; index<static_cast<int>(grid.evidence.size()); ++index) {
      if (index%4096 == 0 && progress.cancel.load()) return std::nullopt;
      if (terrain->At(index,grid.width).blocked) grid.evidence[index] = 12;
    }
  }
  auto result = grid.Finish(unreadable,options.allow_unobserved);
  result.terrain = options.terrain;
  if (terrain && !ExpandFootprint(result,options.terrain->footprint_radius_m,progress)) return std::nullopt;
  if (progress.cancel.load()) return std::nullopt;
  return result;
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
      if (grid.terrain) {
        yaml << "# ground_reference: local\n# max_slope_deg: " << grid.terrain->max_slope_deg
          << "\n# max_step_m: " << grid.terrain->max_step_m
          << "\n# footprint_margin_m: " << grid.terrain->footprint_radius_m << '\n';
      }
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
