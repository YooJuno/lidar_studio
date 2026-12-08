#include "lidar_viewer/lio_mapping.hpp"
#include "lidar_viewer/local_driving.hpp"
#include "lidar_viewer/occupancy_grid.hpp"
#include "lidar_viewer/traversability.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iostream>
#include <random>
#include <stdexcept>

namespace m = lidar_viewer::mapping;
namespace t = lidar_viewer::traversability;

namespace
{
struct Fixture
{
  fs::path directory = fs::temp_directory_path() / ("lidar-studio-mapping-" +
    std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
  Fixture() {if (!fs::create_directory(directory)) throw std::runtime_error("Cannot create fixture");}
  ~Fixture() {std::error_code ignored; fs::remove_all(directory, ignored);}
};

void Require(bool condition, const std::string & reason)
{
  if (!condition) throw std::runtime_error(reason);
}

FrameHandle WriteScan(const fs::path & path, const std::vector<KittiPoint> & world, float dx, float yaw)
{
  std::ofstream file(path, std::ios::binary);
  const auto c = std::cos(yaw), s = std::sin(yaw);
  for (const auto & p : world) {
    const KittiPoint scanner{c*(p.x - dx) + s*p.y, -s*(p.x - dx) + c*p.y, p.z, p.intensity};
    file.write(reinterpret_cast<const char *>(&scanner), sizeof(scanner));
  }
  file.close();
  Require(file.good(), "Cannot write scan fixture");
  FrameHandle handle;
  handle.path = path;
  handle.format = InputFormat::KittiXyzi;
  return handle;
}

m::Occupancy GridCell(const m::OccupancyGrid & image, double x, double y)
{
  const auto ix = static_cast<int>(std::floor((x-image.origin_x_m)/image.resolution_m));
  const auto iy = static_cast<int>(std::floor((y-image.origin_y_m)/image.resolution_m));
  if (ix < 0 || ix >= image.width || iy < 0 || iy >= image.height) return m::Occupancy::Unknown;
  return image.cells.at(static_cast<std::size_t>(image.height-1-iy)*image.width+ix);
}

void CheckLioAlignment(const fs::path & directory)
{
  const auto scan=WriteScan(directory/"lio-alignment.bin",{{1,2,3,1}},0,0);
  const std::vector<FrameHandle> frames{scan,scan,scan};
  m::MethodResult estimate{m::Method::ElevatorLio,{},{}};
  m::MethodResult reference{m::Method::Gicp,{},{}};
  estimate.scans.resize(frames.size());
  reference.scans.resize(frames.size());
  reference.scans[0].pose=m::Pose{};
  reference.scans[1].pose=m::Pose{{2,3,1}};
  estimate.scans[0].status=m::Status::NoLioPose;
  estimate.scans[1].pose=m::Pose{{100,0,4}};
  estimate.scans[2].pose=m::Pose{{100,0,7}};
  estimate.scans[2].elevator_displacement_m=3.f;

  m::Progress progress;
  m::FuseTrajectoryMap(estimate,frames,{},&reference,progress);
  Require(!estimate.scans[0].pose,"Invented a pose during IMU initialization");
  Require(estimate.scans[1].pose && estimate.scans[2].pose &&
    estimate.scans[1].pose->position.x==2.f && estimate.scans[2].pose->position.z==4.f,
    "The common-scan anchor moved or the vertical motion was lost");
  Require(estimate.gravity_up && estimate.gravity_up->z==1.f && estimate.map.size()==2 &&
    progress.completed.load()==frames.size(),"The estimated trajectory did not produce a full map");
  Require(estimate.scans[2].elevator_displacement_m==3.f,"Fusion discarded elevator telemetry");

  for (auto & row:reference.scans) row.pose.reset();
  bool rejected=false;
  try {m::FuseTrajectoryMap(estimate,frames,{},&reference,progress);}
  catch(const std::runtime_error &) {rejected=true;}
  Require(rejected,"Overlaid two trajectories with no common pose");

  std::vector<FrameHandle> long_run(61,scan);
  m::MethodResult ordered{};
  ordered.method=m::Method::ElevatorLio;
  ordered.scans.resize(long_run.size());
  for (std::size_t i=0;i<long_run.size();++i) ordered.scans[i].pose=m::Pose{{static_cast<float>(i),0,0}};
  long_run[24].path=directory/"unregistered-unreadable.bin";
  ordered.scans[24].pose.reset();
  progress.completed.store(0);
  m::FuseTrajectoryMap(ordered,long_run,{},nullptr,progress);
  Require(progress.completed.load()==long_run.size() && ordered.map.size()==long_run.size()-1 &&
    ordered.map[23].x==24.f && ordered.map[24].x==26.f && ordered.map.back().x==61.f,
    "Prefetched fusion must publish points in scan order and skip unregistered scans");
}

void CheckOccupancyGrid(const fs::path & directory)
{
  const std::vector<FrameHandle> frames{
    WriteScan(directory/"grid.bin", {{2.24f,.02f,0,1}, {0,2.24f,-.89f,1}, {-1.74f,0,2.7f,1},
      {0,-2.24f,0,1}, {-1.25f,-1.25f,0,1}}, 0,0),
    WriteScan(directory/"grid-rejected.bin", {{.02f,2.24f,0,1}}, 0,0),
  };
  m::MethodResult map{m::Method::Gicp, {}, {}};
  m::ScanResult scan;
  scan.frame = 10;
  scan.pose = m::Pose{};
  map.scans.push_back(scan);
  m::ScanResult rejected;
  rejected.frame = 11;
  map.scans.push_back(rejected);
  m::GridOptions settings{{{.15f,1.f},.8f,{0,0,1}},.1f};
  m::Progress progress;
  const auto grid = m::BuildOccupancyGrid(frames,10,map,settings,progress);
  Require(grid && progress.completed.load() == frames.size(), "Incomplete occupancy grid");
  const auto cell = GridCell;
  Require(cell(*grid,1.05,.02) == m::Occupancy::Free && cell(*grid,2.24,.02) == m::Occupancy::Occupied,
    "Ray did not clear the cells up to its obstacle");
  Require(cell(*grid,2.37,.02) == m::Occupancy::Unknown && cell(*grid,1.05,.52) == m::Occupancy::Unknown,
    "Occluded or unobserved cells were cleared");
  Require(cell(*grid,.02,1.05) == m::Occupancy::Free && cell(*grid,.02,2.24) == m::Occupancy::Unknown &&
    cell(*grid,-1.74,.02) == m::Occupancy::Unknown, "Ground, overhang or rejected scan became an obstacle");
  Require(cell(*grid,.02,-2.24) == m::Occupancy::Occupied && cell(*grid,-1.25,-1.25) == m::Occupancy::Occupied,
    "Negative or diagonal ray placement is incorrect");
  const auto background = WriteScan(directory/"grid-background.bin", {{3.24f,.02f,0,1}}, 0,0);
  auto repeated_frames = frames;
  while (repeated_frames.size() < 8) {
    scan.frame = 10+repeated_frames.size();
    repeated_frames.push_back(background);
    map.scans.push_back(scan);
  }
  const auto updated = m::BuildOccupancyGrid(repeated_frames,10,map,settings,progress);
  Require(updated && cell(*updated,2.24,.02) == m::Occupancy::Free &&
    cell(*updated,3.24,.02) == m::Occupancy::Occupied, "Recent observations did not clear a transient obstacle");
  const auto exported = m::ExportOccupancyGrid(*grid,directory);
  const auto repeated = m::ExportOccupancyGrid(*grid,directory);
  Require(exported != repeated, "Export reused an existing directory");
  std::ifstream pgm(exported/"map.pgm",std::ios::binary);
  std::string magic, dimensions, maximum;
  std::getline(pgm,magic);
  std::getline(pgm,dimensions);
  std::getline(pgm,maximum);
  std::vector<m::Occupancy> pixels(grid->cells.size());
  pgm.read(reinterpret_cast<char *>(pixels.data()),static_cast<std::streamsize>(pixels.size()));
  Require(pgm && magic == "P5" && maximum == "255" && pixels == grid->cells &&
    dimensions == std::to_string(grid->width) + " " + std::to_string(grid->height), "Invalid binary PGM export");
  Require(fs::is_regular_file(exported/"map.yaml"), "Missing grid metadata");
  progress.cancel.store(true);
  Require(!m::BuildOccupancyGrid(repeated_frames,10,map,settings,progress), "Cancelled grid generation returned a result");
}

void CheckLocalGroundGrid(const fs::path & directory)
{
  const auto ground = [](float x) {return .22f*std::clamp(x-.6f,0.f,3.f)+(x >= 4.4f ? .28f : 0.f);};
  std::vector<KittiPoint> points;
  for (int ix=-30; ix<108; ++ix) {
    for (int iy=-39; iy<=39; ++iy) {
      const float x = .07f*ix+.013f, y = .07f*iy+.021f;
      if (x > 1.4f && x < 3.4f && y > .85f && y < 2.3f) continue;
      points.push_back({x,y,ground(x),1});
    }
  }
  // A low obstacle and a high overhang above measured ground on the ramp.
  for (int i=0; i<26; ++i) {
    const float x = 2.82f+.002f*i, y = -.81f+.003f*i;
    points.push_back({x,y,ground(x)+.55f,1});
    points.push_back({x,y-.8f,ground(x)+1.6f,1});
  }
  std::vector<FrameHandle> frames;
  m::MethodResult map{m::Method::Icp,{},{}};
  for (const float x : {-1.2f,-.48f,.42f,1.32f,2.4f,3.32f,4.03f,5.2f,6.55f}) {
    const Vec3 pose{x,-.30f,ground(x)+.80f};
    auto scan = points;
    for (auto & point : scan) {
      point.x -= pose.x;
      point.y -= pose.y;
      point.z -= pose.z;
    }
    m::ScanResult estimate;
    estimate.frame = frames.size();
    estimate.pose = m::Pose{pose};
    frames.push_back(WriteScan(directory/("terrain-"+std::to_string(estimate.frame)+".bin"),scan,0,0));
    map.scans.push_back(estimate);
  }
  m::Progress progress;
  m::GridOptions options{{{.10f,1.f},.80f,{0,0,1}},.10f};
  const auto flat = m::BuildOccupancyGrid(frames,0,map,options,progress);
  options.terrain = m::GridTerrainOptions{};
  const auto local = m::BuildOccupancyGrid(frames,0,map,options,progress);
  Require(flat && local && progress.completed.load() == 2*frames.size(),"Local grid did not finish both passes");
  Require(GridCell(*local,-.45,.10) == m::Occupancy::Free, "Measured level floor was not clear");
  Require(GridCell(*flat,2.06,.11) == m::Occupancy::Occupied &&
    GridCell(*local,2.06,.11) == m::Occupancy::Free,"The local floor did not clear the allowed ramp");
  Require(GridCell(*local,4.42,.16) == m::Occupancy::Occupied,"Observed step exceeded the robot limit but was not blocked");
  Require(GridCell(*local,2.35,1.5) == m::Occupancy::Unknown,"A gap in ground observations was cleared");
  Require(GridCell(*local,2.86,-.77) == m::Occupancy::Occupied &&
    GridCell(*local,2.86,-1.57) != m::Occupancy::Occupied,"Local obstacle height did not distinguish a low obstacle from an overhang");
  options.terrain->max_slope_deg = 5.f;
  const auto steep = m::BuildOccupancyGrid(frames,0,map,options,progress);
  Require(steep && GridCell(*steep,2.06,.11) == m::Occupancy::Occupied,"Sustained slope did not respect the robot limit");
  options.resolution_m = .50f;
  options.terrain->max_slope_deg = 50.f;
  const auto coarse = m::BuildOccupancyGrid(frames,0,map,options,progress);
  Require(coarse && GridCell(*coarse,4.42,.16) == m::Occupancy::Occupied,
    "Permissive slope settings on a coarse grid hid a step above the robot limit");
  options.resolution_m = .10f;
  options.terrain->max_slope_deg = 20.f;
  options.terrain->footprint_radius_m = .30f;
  const auto body = m::BuildOccupancyGrid(frames,0,map,options,progress);
  Require(body && GridCell(*local,2.63,-.77) == m::Occupancy::Free &&
    GridCell(*body,2.63,-.77) == m::Occupancy::Occupied &&
    GridCell(*body,2.35,1.5) == m::Occupancy::Unknown,"Footprint did not preserve unknowns and block body collisions");
  const auto output = m::ExportOccupancyGrid(*body,directory);
  std::ifstream yaml(output/"map.yaml");
  const std::string description((std::istreambuf_iterator<char>(yaml)),{});
  Require(description.find("# ground_reference: local") != std::string::npos &&
    description.find("# footprint_margin_m: ") != std::string::npos,"Export lost the terrain mode");

  progress.cancel.store(true);
  Require(!m::BuildOccupancyGrid(frames,0,map,options,progress),"Cancelled terrain build returned a result");
}

void CheckTerrainSensorBlindArea(const fs::path & directory)
{
  std::vector<KittiPoint> points;
  for (int y=-60; y<=60; ++y) {
    for (int x=-60; x<=60; ++x) {
      const float xx = .08f*x+.01f, yy = .08f*y+.015f;
      if (std::hypot(xx,yy) >= 2.9f) points.push_back({xx,yy,-2.04f,1});
    }
  }
  const std::vector<FrameHandle> frames{WriteScan(directory/"terrain-blind-area.bin",points,0,0)};
  m::ScanResult scan;
  scan.pose = m::Pose{{0,0,2.04f}};
  const m::MethodResult map{m::Method::Icp,{scan},{}};
  const m::GridOptions options{{{.10f,1.f},2.04f,{0,0,1}},.10f,m::GridTerrainOptions{}};
  m::Progress progress;
  const auto grid = m::BuildOccupancyGrid(frames,0,map,options,progress);
  Require(grid && GridCell(*grid,3.35,.06) == m::Occupancy::Free &&
    GridCell(*grid,1.05,.06) == m::Occupancy::Unknown,
    "A tall mount should seed ground beyond the sensor blind area without clearing it");
}

void CheckTraversability(const fs::path & directory)
{
  const auto analyze = [&](const char * name, auto ground, bool ceiling, bool surround,
    float height, float max_slope, float max_step, float lookahead = 0.f) {
    std::vector<KittiPoint> points;
    for (int y = -35; y <= 35; ++y) {
      for (int x = -35; x <= 35; ++x) {
        const float xx = .047f*x+.006f, yy = .049f*y+.006f;
        points.push_back({xx,yy,ground(xx),1});
      }
    }
    if (surround) {
      // Include background returns that traverse the full body volume from the surrounding poses.
      for (int a = -35; a <= 35; ++a) {
        for (int z = 0; z <= 23; ++z) {
          const float axis = a*.085f+.008f, height_m = z*.05f+.01f;
          for (float edge : {-3.f,3.f}) {
            points.push_back({edge,axis,height_m,1});
            points.push_back({axis,edge,height_m,1});
          }
        }
      }
    }
    if (ceiling) {
      for (int i = -8; i <= 8; ++i) {
        points.push_back({.19f, i*.037f,.65f,1});
      }
    }
    const Vec3 probe{0,0,.80f+ground(0)};
    const std::vector<Vec3> positions{probe, {1.6f,0,.80f+ground(1.6f)},
      {-1.6f,0,.80f+ground(-1.6f)}, {0,1.6f,.80f+ground(0)}, {0,-1.6f,.80f+ground(0)}, probe};
    std::vector<FrameHandle> frames;
    m::MethodResult map{m::Method::Icp, {}, {}};
    for (const auto & position : positions) {
      const auto index = frames.size();
      std::vector<KittiPoint> scan;
      for (const auto & point : points) {
        scan.push_back({point.x-position.x,point.y-position.y,point.z-position.z,point.intensity});
        if (index == 0 && scan.size() == 5) break;
      }
      frames.push_back(WriteScan(directory/(std::string(name)+std::to_string(index)+".bin"), scan,0,0));
      m::ScanResult registered;
      registered.frame = index;
      registered.pose = m::Pose{position};
      map.scans.push_back(registered);
    }
    t::Robot robot;
    robot.length_m = .8f;
    robot.width_m = .8f;
    robot.height_m = height;
    robot.max_slope_deg = max_slope;
    robot.max_step_m = max_step;
    robot.lookahead_m = lookahead;
    m::Progress progress;
    const auto result = t::Analyze(frames,0,map,robot,.8f,{0,0,1},progress);
    Require(result && result->samples.size() == frames.size(), "Incomplete route analysis");
    Require(result->samples.front().status == t::Status::Unknown, "Route used observations from future scans");
    progress.cancel.store(true);
    Require(!t::Analyze(frames,0,map,robot,.8f,{0,0,1},progress), "Cancelled analysis returned a result");
    return result->samples.back();
  };
  const auto flat = [](float) {return 0.f;};
  const auto observed = analyze("route-flat",flat,false,true,.55f,20,.15f);
  Require(observed.status == t::Status::Clear && observed.body && observed.observed_fraction == 1.f,
    std::string("Observed flat route was ") + t::StatusName(observed.status) +
    " with coverage " + std::to_string(observed.observed_fraction));
  const auto unseen = analyze("route-unseen",flat,false,false,1.15f,20,.15f);
  Require(unseen.status == t::Status::Unknown && unseen.body && unseen.observed_fraction < 1.f,
    "Scan without ray coverage was treated as clear");

  const auto slope = analyze("route-slope",[](float x) {return x*.57f;},false,false,.55f,20,.2f);
  Require(slope.status == t::Status::Slope && slope.slope_deg && *slope.slope_deg > 22.f,
    "Above-limit ramp was not classified as a slope");
  const auto step = analyze("route-step",[](float x) {return x >= 0 ? .26f : 0.f;},false,false,.55f,30,.15f);
  Require(step.status == t::Status::Step && step.step_m && *step.step_m > .23f,
    "Step edge was smoothed into traversable ground");
  const auto short_body = analyze("route-short",flat,true,true,.55f,20,.15f);
  const auto tall_body = analyze("route-tall",flat,true,true,.85f,20,.15f);
  Require(short_body.status == t::Status::Clear && tall_body.status == t::Status::Collision && tall_body.collision,
    "The same overhang did not distinguish short and tall robots");
  const auto ahead = analyze("route-ahead",flat,true,true,.85f,20,.15f,1.f);
  Require(std::abs(ahead.center.x - 1.f) < .01f && !ahead.collision,
    "The lookahead volume was not placed ahead of the recorded pose");
}

void CheckLocalDriving(const fs::path & directory)
{
  namespace l = lidar_viewer::local_driving;
  m::OccupancyGrid grid{.10f,-5,-6,140,120,0,std::vector<m::Occupancy>(140*120,m::Occupancy::Free),{}};
  t::Robot robot;
  l::Options options;
  options.horizon_m = 6;
  options.min_turn_radius_m = 3;
  m::Progress progress;
  auto paths = l::EvaluateCandidates(grid,{},robot,options,progress);
  Require(paths.size()==5,"Open terrain did not return all five curves");
  for (const auto & path : paths)
    Require(path.status==l::Status::Observed && std::abs(path.observed_m-6.f)<1e-4f,
      "Open terrain stopped curvature " + std::to_string(path.curvature_per_m) + " at " + std::to_string(path.observed_m));

  const auto paint = [&](int x, int y, m::Occupancy state) {
    grid.cells[static_cast<std::size_t>(grid.height-1-y)*grid.width+x]=state;
  };
  // A small obstacle in the straight corridor and on the left of the sensor.
  for (int y = 60; y <= 63; ++y) paint(80,y,m::Occupancy::Occupied);
  paths = l::EvaluateCandidates(grid,{},robot,options,progress);
  Require(paths.front().status==l::Status::Blocked && paths.front().limit &&
    paths.front().observed_m>2 && paths.front().observed_m<3 && paths[4].status==l::Status::Observed,
    "Footprint did not block the straight path while preserving the right turn");
  for (int y = 55; y <= 65; ++y) paint(68,y,m::Occupancy::Unknown);
  paths = l::EvaluateCandidates(grid,{},robot,options,progress);
  const auto & straight = paths.front();
  Require(straight.status==l::Status::Unobserved && straight.observed_m<1.8f &&
    std::find(straight.segments.begin(),straight.segments.end(),l::Status::Blocked)!=straight.segments.end(),
    "A distant obstacle was hidden or an unobserved gap was counted toward braking distance");
  std::fill(grid.cells.begin(),grid.cells.end(),m::Occupancy::Unknown);
  paths = l::EvaluateCandidates(grid,{},robot,options,progress);
  Require(std::all_of(paths.begin(),paths.end(),[](const auto & path) {
    return path.status==l::Status::Unobserved && path.observed_m==0 && path.limit;
  }),"Unseen terrain was cleared beyond the ego footprint");

  const auto empty = WriteScan(directory/"local-sparse.bin",{{2,0,0,1}},0,0);
  const auto future = WriteScan(directory/"local-future.bin",{{2,0,-1,1}},0,0);
  m::MethodResult odometry{m::Method::Icp,{}, {}};
  for (std::size_t i=0;i<2;++i) {
    m::ScanResult row;
    row.frame = i+12;
    row.pose = m::Pose{{0,0,1}};
    odometry.scans.push_back(row);
  }
  const auto snapshot = l::EvaluateScan({empty,future},12,odometry,12,robot,1,{0,0,1},options,progress);
  const auto without_future = l::EvaluateScan({empty},12,odometry,12,robot,1,{0,0,1},options,progress);
  Require(snapshot && without_future && snapshot->scans_used==1 && !snapshot->preferred &&
    snapshot->grid.cells==without_future->grid.cells &&
    std::all_of(snapshot->grid.cells.begin(),snapshot->grid.cells.end(),[](m::Occupancy cell) {
      return cell == m::Occupancy::Unknown;
    }),"Sparse scan used future data or invented free space");
  options.local_ground = false;
  const auto self = WriteScan(directory/"local-ego-return.bin",{{.3f,0,-.5f,1}},0,0);
  const auto obstacle = WriteScan(directory/"local-obstacle-return.bin",{{1.2f,0,-.5f,1}},0,0);
  const auto masked = l::EvaluateScan({self},12,odometry,12,robot,1,{0,0,1},options,progress);
  const auto visible = l::EvaluateScan({obstacle},12,odometry,12,robot,1,{0,0,1},options,progress);
  const auto occupied = [](const l::Snapshot & shot) {
    return std::find(shot.grid.cells.begin(),shot.grid.cells.end(),m::Occupancy::Occupied) != shot.grid.cells.end();
  };
  Require(masked && !occupied(*masked) && visible && occupied(*visible),
    "The sensor-space body mask leaked self returns or hid an external obstacle");
  progress.cancel.store(true);
  Require(!l::EvaluateScan({empty,future},12,odometry,12,robot,1,{0,0,1},options,progress),
    "Cancelled local replay returned a result");
}
}  // namespace

int main()
{
  try {
    Fixture fixture;
    std::mt19937 rng(2012);
    std::uniform_real_distribution<float> unit(0.f, 1.f);
    std::vector<KittiPoint> world;
    for (int i = 0; i < 3500; ++i) {
      const auto a = unit(rng), b = unit(rng), c = unit(rng);
      // Offset structures provide constraints in all axes, without symmetric copies.
      if (i % 4 == 0) world.push_back({6.f + .18f*c, -5.f + 8.f*a, -1.f + 4.f*b, 1});
      else if (i % 4 == 1) world.push_back({-3.f + 8.f*a, 5.f + .18f*c, -1.f + 3.f*b, 1});
      else if (i % 4 == 2) world.push_back({-4.f + 10.f*a, -5.f + 10.f*b, -1.7f + .16f*c, 1});
      else world.push_back({1.7f + 2.f*a, -2.4f + 1.2f*b, -.9f + 1.8f*c, 1});
    }
    const std::vector<FrameHandle> frames{
      WriteScan(fixture.directory/"000.bin", world, 0.f, 0.f),
      WriteScan(fixture.directory/"001.bin", world, .26f, .028f),
      WriteScan(fixture.directory/"002.bin", {{45, 70, 2, 1}, {42, 64, 5, 1}}, 0.f, 0.f),
      WriteScan(fixture.directory/"003.bin", world, .33f, .038f),
      WriteScan(fixture.directory/"004.bin", world, 0.f, 0.f),
    };

    m::Options opts;
    opts.voxel_m = .22f;
    opts.match_distance_m = 1.15f;
    opts.ndt_cell_m = 2.50f;
    m::Progress progress;
    progress.show_preview = true;
    const auto result = m::Run(frames, 10, opts, {m::Method::Icp, m::Method::Gicp, m::Method::Ndt}, progress);
    const auto live = std::atomic_load(&progress.preview);
    Require(live && live->frame>=10 && live->frame<15 && live->map.method==m::Method::Icp &&
      !live->map.map.empty() && live->map.scans.back().pose,
      "Mapping did not publish a preview of registered points and trajectory");
    progress.show_preview = false;
    Require(progress.completed.load() == frames.size() && result.methods.size() == 3, "Incomplete comparison");
    Require(result.methods[0].method == m::Method::Icp && result.methods[1].method == m::Method::Gicp &&
      result.methods[2].method == m::Method::Ndt, "Comparison changed the requested method order");
    for (const auto & method : result.methods) {
      const std::string name = m::MethodName(method.method);
      Require(method.scans[0].status == m::Status::Seed && method.scans[0].frame == 10, name + " incorrect origin");
      Require(method.scans[1].pose.has_value(), name + " failed a small motion");
      const float tolerance = method.method == m::Method::Ndt ? .16f : .10f;
      Require(std::abs(method.scans[1].pose->position.x - .26f) < tolerance,
        name + " estimated x = " + std::to_string(method.scans[1].pose->position.x) + " m for a 0.26 m shift");
      Require(method.scans[2].status == m::Status::Sparse && !method.scans[2].pose, name + " accepted a sparse scan");
      Require(method.scans[3].pose.has_value() && method.scans[4].pose.has_value(), name + " did not recover");
      const float drift_bound = method.method == m::Method::Ndt ? .35f : tolerance;
      Require(std::abs(method.scans[4].pose->position.x) < drift_bound, name + " excessive drift on a short revisit");
      Require(method.map.size() > 100 && method.map.size() < world.size()*4, name + " map is not downsampled");
      for (const auto & point : method.map) Require(point.x < 10 && point.y < 10, name + " fused a rejected scan");

      const auto standalone = m::Run(frames, 10, opts, {method.method}, progress);
      const auto & expected = standalone.methods.front().scans;
      for (std::size_t i = 0; i < expected.size(); ++i) {
        const auto & scan = method.scans[i];
        Require(scan.status == expected[i].status && scan.pose.has_value() == expected[i].pose.has_value(),
          name + " changed the accepted scans when comparing methods");
        if (scan.pose) {
          const auto offset = scan.pose->position - expected[i].pose->position;
          Require(offset.x*offset.x + offset.y*offset.y + offset.z*offset.z < 1e-8f,
            name + " changed the estimated pose when comparing methods");
        }
      }
    }

    if (m::HasKissIcp()) {
      const auto comparison=m::RunComparison(frames,10,opts,{m::Method::Gicp,m::Method::KissIcp},{},progress);
      Require(comparison.methods.size()==2 && comparison.odometry_error.empty(),"KISS-ICP comparison failed");
      const auto & kiss=comparison.methods.back();
      Require(kiss.method==m::Method::KissIcp && !kiss.map.empty() && !kiss.gravity_up,
        "KISS-ICP did not produce its LiDAR-only map");
      Require(kiss.scans[1].pose && std::abs(kiss.scans[1].pose->position.x-.26f)<.15f &&
        !kiss.scans[2].pose && kiss.scans[3].pose,"KISS-ICP failed the sparse-frame recovery");
    }

    {
      const auto untimed=m::RunComparison(frames,10,opts,{m::Method::ContinuousIcp},{},progress);
      Require(untimed.methods.empty() && untimed.odometry_error.find("per-point times")!=std::string::npos,
        "Continuous-time ICP silently accepted missing point times");
      auto timed_frames=frames;
      for (std::size_t i=0;i<timed_frames.size();++i) {
        auto & handle=timed_frames[i];
        handle.motion_profile=MotionProfile::Mid360Indoor;
        auto sidecar=handle.path;
        sidecar.replace_extension(".livox");
        std::ofstream timing(sidecar,std::ios::binary);
        const auto count=fs::file_size(handle.path)/sizeof(KittiPoint);
        const std::int64_t base=10000000000ll+static_cast<std::int64_t>(i)*100000000;
        timing.write(reinterpret_cast<const char *>(&base),sizeof(base));
        for (std::uint64_t j=0;j<count;++j) {
          const auto offset=static_cast<std::uint32_t>(j*90000000/count);
          timing.write(reinterpret_cast<const char *>(&offset),sizeof(offset));
          timing.write("\0\0",2);
        }
      }
      const auto timed=m::RunComparison(timed_frames,10,opts,{m::Method::ContinuousIcp},{},progress);
      Require(timed.methods.size()==1 && timed.odometry_error.empty(),"Continuous-time ICP replay failed");
      const auto & estimate=timed.methods.front();
      Require(estimate.scans[1].pose && std::abs(estimate.scans[1].pose->position.x-.26f)<.20f &&
        !estimate.scans[2].pose && !estimate.map.empty(),"Timed ICP failed motion recovery");
    }
    if (m::HasKissIcp()) {
      m::LioInput input;
      input.wheel.csv=fixture.directory/"wheel.csv";
      {
        std::ofstream wheel(input.wheel.csv);
        wheel<<"scan,x_m,y_m,yaw_deg\n11,0,0,0\n12,0.26,0,1.604\n14,0.33,0,2.177\n15,0,0,0\n";
      }
      progress.completed.store(0);
      const auto comparison=m::RunComparison(frames,10,opts,{m::Method::KinematicIcp},input,progress);
      Require(comparison.methods.size()==1 && comparison.odometry_error.empty(),"Kinematic-ICP replay failed");
      const auto & estimate=comparison.methods.front();
      Require(!estimate.scans[2].pose && estimate.scans[3].pose && !estimate.map.empty(),
        "Kinematic-ICP invented a wheel pose or lost a matched scan");
    }

    const float quarter_turn = std::sqrt(.5f);
    const m::Pose playback_pose{{2.f,3.f,4.f}, {0,0,quarter_turn,quarter_turn}};
    const auto overlay = m::LoadScanOverlay(frames[2], opts, playback_pose);
    Require(overlay.points.size() == 2 && std::abs(overlay.points.front().x+68.f) < .01f &&
      std::abs(overlay.points.front().y-48.f) < .01f && std::abs(overlay.points.front().z-6.f) < .01f,
      "Playback scan was not transformed into the fixed map frame");
    Require(overlay.origin.x==2.f && std::abs(overlay.axis_ends[0].y-4.f) < .01f,
      "LiDAR axis does not follow the registered pose");

    auto drifted = result.methods.front();
    for (std::size_t i = 0; i < drifted.scans.size(); ++i) {
      if (drifted.scans[i].pose) drifted.scans[i].pose->position.x += .25f * static_cast<float>(i);
    }
    const m::LoopOptions loop_options{10,14,true,{},0};
    const auto preview = m::PreviewLoop(frames, 10, opts, drifted, loop_options, progress);
    Require(preview && preview->can_apply && progress.completed.load() == 0, "Preview rebuilt the map or rejected a valid match");
    Require(!preview->anchor.empty() && preview->original_revisit.size() == preview->aligned_revisit.size(),
      "Preview did not retain both revisit point sets");
    Require(preview->after.overlap > .9f && preview->after.overlap > preview->before.overlap &&
      preview->before.inlier_rmse_m && preview->after.inlier_rmse_m &&
      *preview->after.inlier_rmse_m < *preview->before.inlier_rmse_m && preview->translation_change_m > .8f,
      "Preview did not report improved alignment");
    Require(drifted.scans.back().pose->position.x > .8f, "Preview changed the original trajectory");

    auto stale = drifted;
    stale.scans.back().pose->position.x += .5f;
    bool rejected_stale = false;
    try {
      m::ApplyLoop(frames, 10, opts, stale, *preview, progress);
    } catch (const std::invalid_argument &) {
      rejected_stale = true;
    }
    Require(rejected_stale, "Applied a preview after the source poses changed");

    const auto loop = m::ApplyLoop(frames, 10, opts, drifted, *preview, progress);
    Require(loop && loop->loop_corrected, "Manual loop was not applied");
    Require(drifted.scans.back().pose->position.x > .8f, "Original run was overwritten");
    Require(std::abs(loop->scans.back().pose->position.x) < .08f, "Loop did not close at the revisit");
    Require(std::abs(loop->scans.front().pose->position.x) < .01f, "Anchor moved during correction");
    Require(std::abs(loop->scans[1].pose->position.x - .26f) < .13f, "Correction did not blend along path");
    Require(!loop->scans[2].pose, "Correction changed a rejected pose");

    std::vector<KittiPoint> partial_cloud;
    for (std::size_t i = 3; i < world.size(); i += 4) partial_cloud.push_back(world[i]);
    auto partial_frames = frames;
    partial_frames.back() = WriteScan(fixture.directory/"partial.bin", partial_cloud, 0.f, 0.f);
    const auto partial = m::PreviewLoop(partial_frames, 10, opts, drifted, loop_options, progress);
    Require(partial && !partial->can_apply && partial->after.overlap < .35f,
      "A small subset of the anchor passed the overlap check");
    bool rejected_partial = false;
    try {
      m::ApplyLoop(partial_frames, 10, opts, drifted, *partial, progress);
    } catch (const std::invalid_argument &) {
      rejected_partial = true;
    }
    Require(rejected_partial, "Applied a low-overlap preview");

    const auto first_export = m::Export(*loop, fixture.directory);
    const auto second_export = m::Export(*loop, fixture.directory);
    Require(first_export != second_export && fs::is_regular_file(first_export/"trajectory.csv"), "Export overwrote a previous run");
    FrameHandle pcd;
    pcd.path = first_export/"map.pcd";
    pcd.format = InputFormat::Pcd;
    Require(LoadFrame(pcd).points.size() == loop->map.size(), "Exported PCD did not load back");

    // A pitched origin uses the calibrated up vector.
    const m::ObstacleLayer obstacle_layer{{.25f, 1.25f}, 1.75f, {0, .6f, .8f}};
    Require(obstacle_layer.range.Contains(.25f) && obstacle_layer.range.Contains(1.25f),
      "Obstacle height limits were not inclusive");
    const m::MethodResult obstacle_fixture{m::Method::Gicp, {},
      {{1, -2.4f, 0}, {2, 0, 0}, {3, 0, -1}, {4, -4, 0}}};
    const auto obstacle_export = m::Export(obstacle_fixture, fixture.directory, obstacle_layer);
    pcd.path = obstacle_export/"obstacles.pcd";
    const auto obstacles = LoadFrame(pcd);
    Require(obstacles.points.size() == 2 && obstacles.points[0].x == 1.f && obstacles.points[1].x == 3.f,
      "Obstacle export did not use mount height and leveled coordinates");
    pcd.path = obstacle_export/"map.pcd";
    Require(LoadFrame(pcd).points.size() == obstacle_fixture.map.size(), "Obstacle export changed the full map");

    CheckTraversability(fixture.directory);
    CheckLocalDriving(fixture.directory);
    CheckLioAlignment(fixture.directory);
    CheckOccupancyGrid(fixture.directory);
    CheckLocalGroundGrid(fixture.directory);
    CheckTerrainSensorBlindArea(fixture.directory);

    progress.cancel.store(true);
    Require(!m::PreviewLoop(frames, 10, opts, drifted, loop_options, progress), "Cancelled loop returned a preview");
    Require(!m::ApplyLoop(frames, 10, opts, drifted, *preview, progress), "Cancelled loop returned a modified map");
    const auto cancelled = m::Run(frames, 10, opts, {m::Method::Icp}, progress);
    Require(cancelled.cancelled && cancelled.methods.front().scans.empty(), "Cancelled run processed pending scans");
    std::cout << "ICP, GICP and NDT map comparison, manual loop closure and PCD export passed\n";
    return 0;
  } catch (const std::exception & error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
