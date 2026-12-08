#include "lidar_viewer/local_driving.hpp"
#include "lidar_viewer/roi.hpp"

#include <Eigen/Geometry>

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace lidar_viewer::local_driving
{
namespace
{
using mapping::Occupancy;

void Validate(const traversability::Robot & robot, const Options & options)
{
  if (!(options.recent_scans >= 1 && options.recent_scans <= 12 &&
        options.horizon_m >= 2 && options.horizon_m <= 20 &&
        options.min_turn_radius_m >= 1 && options.min_turn_radius_m <= 40 &&
        options.speed_mps >= 0 && options.speed_mps <= 30 &&
        options.braking_mps2 >= .5f && options.braking_mps2 <= 8 &&
        robot.length_m >= .4f && robot.length_m <= 8 &&
        robot.width_m >= .4f && robot.width_m <= 5 &&
        robot.height_m >= .2f && robot.height_m <= 5 &&
        robot.clearance_m >= 0 && robot.clearance_m < robot.height_m)) {
    throw std::invalid_argument("Check the path horizon, turning radius, speed and robot dimensions.");
  }
}

Start AlongArc(const Start & start, double curvature, double distance)
{
  const auto angle = curvature*distance;
  const double offset = angle*.5;
  const double chord = distance*(offset == 0 ? 1 : std::sin(offset)/offset);
  return {start.x+chord*std::cos(start.heading+offset), start.y+chord*std::sin(start.heading+offset),
    start.heading+angle};
}

// Separating axes for overlap between an oriented footprint and one grid cell.
struct Footprint
{
  Start pose;
  double half_length, half_width, cosine, sine;

  Footprint(const Start & p, const traversability::Robot & robot, double padding = 0)
  : pose(p), half_length(robot.length_m*.5+padding), half_width(robot.width_m*.5+padding),
    cosine(std::cos(p.heading)), sine(std::sin(p.heading)) {}

  double ExtentX() const {return half_length*std::abs(cosine)+half_width*std::abs(sine);}
  double ExtentY() const {return half_length*std::abs(sine)+half_width*std::abs(cosine);}

  bool Overlaps(double x, double y, double half_cell) const
  {
    const double dx = x-pose.x, dy = y-pose.y;
    const double reach = half_cell*(std::abs(cosine)+std::abs(sine));
    return std::abs(dx) <= ExtentX()+half_cell && std::abs(dy) <= ExtentY()+half_cell &&
      std::abs(dx*cosine+dy*sine) <= half_length+reach &&
      std::abs(dy*cosine-dx*sine) <= half_width+reach;
  }
};

Status Check(const mapping::OccupancyGrid & grid, const Footprint & body, const Footprint & initial,
  bool & observed_new_space)
{
  const double cell = grid.resolution_m;
  const auto index = [cell](double p, double origin) {return static_cast<int>(std::floor((p-origin)/cell));};
  const int min_x = index(body.pose.x-body.ExtentX(),grid.origin_x_m);
  const int max_x = index(body.pose.x+body.ExtentX(),grid.origin_x_m);
  const int min_y = index(body.pose.y-body.ExtentY(),grid.origin_y_m);
  const int max_y = index(body.pose.y+body.ExtentY(),grid.origin_y_m);
  auto result = Status::Observed;
  for (int y = min_y; y <= max_y; ++y) {
    for (int x = min_x; x <= max_x; ++x) {
      const double px = grid.origin_x_m+(x+.5)*cell, py = grid.origin_y_m+(y+.5)*cell;
      if (!body.Overlaps(px,py,cell*.5)) continue;
      const auto occupancy = (x >= 0 && x < grid.width && y >= 0 && y < grid.height)
        ? grid.cells[static_cast<std::size_t>(grid.height-1-y)*grid.width+x] : Occupancy::Unknown;
      if (occupancy == Occupancy::Occupied) return Status::Blocked;
      // Do not ask LiDAR to observe through the robot's current blind footprint.
      if (initial.Overlaps(px,py,cell*.5)) continue;
      if (occupancy == Occupancy::Unknown) result = Status::Unobserved;
      else observed_new_space = true;
    }
  }
  return result;
}

Start ProjectStart(const mapping::Pose & pose, const traversability::Robot & robot, const Vec3 & up)
{
  Eigen::Vector3d vertical(up.x,up.y,up.z), origin(pose.position.x,pose.position.y,pose.position.z);
  const auto & q = pose.orientation_xyzw;
  const Eigen::Quaterniond rotation(q[3],q[0],q[1],q[2]);
  if (!vertical.allFinite() || vertical.norm() < .1 || !origin.allFinite() ||
      !rotation.coeffs().allFinite() || rotation.squaredNorm() < .1 ||
      !(std::abs(robot.lidar_forward_m) <= 5 && std::abs(robot.lidar_left_m) <= 5 &&
        std::abs(robot.lidar_yaw_deg) <= 180)) {
    throw std::invalid_argument("Check the registered pose, vertical alignment and LiDAR offsets.");
  }
  vertical.normalize();
  const Eigen::Vector3d reference = std::abs(vertical.x()) < .9 ? Eigen::Vector3d::UnitX() : Eigen::Vector3d::UnitY();
  const Eigen::Vector3d east = (reference-vertical*vertical.dot(reference)).normalized();
  const Eigen::Vector3d north = vertical.cross(east);
  const double yaw = robot.lidar_yaw_deg*kPi/180.;
  const Eigen::Vector3d forward = rotation.normalized()*Eigen::Vector3d(std::cos(yaw),std::sin(yaw),0.);
  const double x = east.dot(forward), y = north.dot(forward);
  if (std::hypot(x,y) < .01) throw std::runtime_error("No horizontal heading at this scan.");
  const double heading = std::atan2(y,x), cosine = std::cos(heading), sine = std::sin(heading);
  return {east.dot(origin)-robot.lidar_forward_m*cosine+robot.lidar_left_m*sine,
    north.dot(origin)-robot.lidar_forward_m*sine-robot.lidar_left_m*cosine, heading};
}
}  // namespace

std::vector<Candidate> EvaluateCandidates(const mapping::OccupancyGrid & grid, const Start & ego,
  const traversability::Robot & robot, const Options & options, const mapping::Progress & progress)
{
  Validate(robot, options);
  if (grid.width < 1 || grid.height < 1 || grid.cells.size() != static_cast<std::size_t>(grid.width)*grid.height ||
      !(grid.resolution_m >= .05f && grid.resolution_m <= .5f) ||
      !(std::abs(ego.x-grid.origin_x_m) <= 1000 && std::abs(ego.y-grid.origin_y_m) <= 1000) ||
      !std::isfinite(ego.heading)) {
    throw std::invalid_argument("Missing or invalid local occupancy grid.");
  }
  const Footprint initial(ego,robot);
  const auto radius = .5*std::hypot(robot.length_m,robot.width_m);
  std::vector<Candidate> candidates;
  for (const float steering : {0.f, .5f, -.5f, 1.f, -1.f}) {
    if (progress.cancel.load()) return {};
    const double curvature = steering/options.min_turn_radius_m;
    // Bound corner displacement so a thin obstacle cannot fall between poses.
    const auto segments = static_cast<int>(std::ceil(options.horizon_m*(1+std::abs(curvature)*radius)
      /(.5*grid.resolution_m)));
    const double step = options.horizon_m/segments;
    auto & path = candidates.emplace_back();
    path.curvature_per_m = static_cast<float>(curvature);
    path.status = Status::Observed;
    path.path.reserve(static_cast<std::size_t>(segments)+1);
    path.segments.reserve(static_cast<std::size_t>(segments));
    path.path.push_back(ego);
    bool observed_ahead = false;
    for (int segment = 1; segment <= segments; ++segment) {
      if (progress.cancel.load()) return {};
      const auto pose = AlongArc(ego,curvature,segment*step);
      path.path.push_back(pose);
      const auto midpoint = AlongArc(ego,curvature,(segment-.5)*step);
      const auto footprint = Footprint(midpoint,robot,.5*step*(1+std::abs(curvature)*radius));
      const auto status = Check(grid,footprint,initial,observed_ahead);
      path.segments.push_back(status == Status::Observed && !observed_ahead ? Status::Unobserved : status);
      // Keep the diagnostic colors beyond the first gap. Only the continuous
      // prefix with observations can count toward the braking distance.
      if (!path.limit) {
        path.status = status;
        if (status != Status::Observed) path.limit = midpoint;
        else if (observed_ahead) path.observed_m = static_cast<float>(segment*step);
      }
    }
  }
  return candidates;
}

std::optional<Snapshot> EvaluateScan(const std::vector<FrameHandle> & frames, std::size_t first_frame,
  const mapping::MethodResult & odometry, std::size_t frame, const traversability::Robot & robot,
  float mount_height_m, const Vec3 & up, const Options & options, mapping::Progress & progress)
{
  Validate(robot,options);
  if (progress.cancel.load()) return std::nullopt;
  if (!(mount_height_m >= 0 && mount_height_m <= 20)) throw std::invalid_argument("Check the LiDAR mount height.");
  if (odometry.loop_corrected) throw std::invalid_argument("Choose the original odometry for local replay.");
  const auto selected = std::lower_bound(odometry.scans.begin(),odometry.scans.end(),frame,
    [](const mapping::ScanResult & row,std::size_t value) {return row.frame < value;});
  if (selected == odometry.scans.end() || selected->frame != frame || !selected->pose) {
    throw std::invalid_argument("This scan has no registered pose.");
  }
  const auto count = std::min<std::size_t>(static_cast<std::size_t>(options.recent_scans),
    static_cast<std::size_t>(selected-odometry.scans.begin())+1);
  mapping::MethodResult window{odometry.method,{selected+1-count,selected+1},{}};
  const auto ego = ProjectStart(*selected->pose,robot,up);
  mapping::GridOptions grid_options{{{robot.clearance_m,robot.height_m},mount_height_m,up},.20f,std::nullopt,true};
  // A short replay window has fewer chances to observe each footprint cell.
  grid_options.rays_per_scan = 32768;
  if (options.local_ground)
    grid_options.terrain = mapping::GridTerrainOptions{robot.max_slope_deg,robot.max_step_m,0};
  const float yaw = robot.lidar_yaw_deg*kPi/180.f;
  const float cosine = std::cos(yaw), sine = std::sin(yaw);
  const Vec3 body_center{-robot.lidar_forward_m*cosine+robot.lidar_left_m*sine,
    -robot.lidar_forward_m*sine-robot.lidar_left_m*cosine,
    .5f*(robot.height_m+robot.clearance_m)-mount_height_m};
  const RoiBox body{"Vehicle body",true,body_center,{robot.length_m,robot.width_m,
    robot.height_m-robot.clearance_m},robot.lidar_yaw_deg,RoiBoxMode::Exclude};
  const PreparedRoi sensor_roi({true,false,{body}});
  auto grid = mapping::BuildOccupancyGrid(frames,first_frame,window,grid_options,progress,&sensor_roi);
  if (!grid) return std::nullopt;
  auto candidates = EvaluateCandidates(*grid,ego,robot,options,progress);
  if (progress.cancel.load()) return std::nullopt;
  const auto posed = std::count_if(window.scans.begin(),window.scans.end(),[](const auto & row) {return row.pose.has_value();});
  const float braking = options.speed_mps*options.speed_mps/(2*options.braking_mps2);
  Snapshot snapshot{frame,static_cast<std::size_t>(posed)-grid->unreadable_scans,std::move(*grid),
    ego,std::move(candidates),braking,{}};
  for (std::size_t i = 0; i < snapshot.candidates.size(); ++i) {
    const float distance = snapshot.candidates[i].observed_m;
    if (distance > 0 && distance >= braking &&
        (!snapshot.preferred || distance > snapshot.candidates[*snapshot.preferred].observed_m+.05f)) {
      snapshot.preferred = i;
    }
  }
  return snapshot;
}
}  // namespace lidar_viewer::local_driving
