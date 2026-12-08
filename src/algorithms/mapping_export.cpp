#include "lidar_viewer/mapping.hpp"

#include <fstream>
#include <iomanip>
#include <locale>
#include <stdexcept>

namespace lidar_viewer::mapping
{
namespace
{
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
