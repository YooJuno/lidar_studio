#include <rko_lio/core/error.hpp>
#include <rko_lio/core/lio.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <locale>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace fs = std::filesystem;
namespace rko = rko_lio::core;

namespace {
template<typename T> T Read(std::istream & stream)
{
  T value{};
  if (!stream.read(reinterpret_cast<char *>(&value),sizeof(T)))
    throw std::runtime_error("Incomplete MID-360 scan");
  return value;
}

struct Scan {
  rko::Vector3sVector points;
  rko::Timestamps times{};
};

Scan ReadScan(const fs::path & path)
{
  auto timing_path=path;
  timing_path.replace_extension(".livox");
  std::ifstream points(path,std::ios::binary),timing(timing_path,std::ios::binary);
  const auto base=Read<std::int64_t>(timing);
  const auto bytes=fs::file_size(path);
  if (base<=0 || base>4000000000000000000ll || bytes%16 || bytes>1600000 ||
      fs::file_size(timing_path)!=8+bytes/16*6)
    throw std::runtime_error("Invalid MID-360 scan timing");
  Scan scan;
  scan.points.reserve(bytes/16);
  scan.times.per_point.reserve(bytes/16);
  scan.times.min=scan.times.max=rko::Nsec(base);
  for (std::size_t i=0;i<bytes/16;++i) {
    const auto point=Read<std::array<float,4>>(points);
    const auto offset=Read<std::uint32_t>(timing);
    const auto tag=Read<std::uint8_t>(timing);
    const auto line=Read<std::uint8_t>(timing);
    if (offset>=1000000000u) throw std::runtime_error("Invalid MID-360 point timestamp");
    const rko::Nsec t(base+offset);
    scan.times.max=std::max(scan.times.max,t);
    if (line>=6 || ((tag&0x30)!=0 && (tag&0x30)!=0x10)) continue;
    Eigen::Vector3s p(point[0],point[1],point[2]);
    if (!p.allFinite()) throw std::runtime_error("Invalid MID-360 point coordinate");
    if (p.squaredNorm()<.09 || p.squaredNorm()>10000) continue;
    scan.points.push_back(p);
    scan.times.per_point.push_back(t);
  }
  return scan;
}

std::vector<rko::ImuControl> ReadImu(const fs::path & path)
{
  std::ifstream input(path);
  if (!input) throw std::runtime_error("Cannot open raw IMU samples");
  std::vector<rko::ImuControl> imu;
  for (std::string line;std::getline(input,line);) {
    std::istringstream row(line);
    row.imbue(std::locale::classic());
    std::int64_t stamp{};
    rko::ImuControl sample;
    auto & a=sample.acceleration;
    auto & g=sample.angular_velocity;
    std::string trailing;
    if (!(row>>stamp>>a.x()>>a.y()>>a.z()>>g.x()>>g.y()>>g.z()) ||
        row>>trailing || !a.allFinite() || !g.allFinite() ||
        stamp<=0 || stamp>4000000000000000000ll || imu.size()>=1000000)
      throw std::runtime_error("Invalid raw IMU sample");
    sample.time=rko::Nsec(stamp);
    imu.push_back(sample);
  }
  std::stable_sort(imu.begin(),imu.end(),[](const auto & a,const auto & b) {return a.time<b.time;});
  imu.erase(std::unique(imu.begin(),imu.end(),[](const auto & a,const auto & b) {return a.time==b.time;}),imu.end());
  if (!input.eof() || imu.size()<200) throw std::runtime_error("RKO-LIO requires at least 200 IMU samples");
  std::vector<double> initial_acceleration;
  initial_acceleration.reserve(200);
  for (std::size_t i=0;i<200;++i) initial_acceleration.push_back(imu[i].acceleration.norm());
  const auto median=initial_acceleration.begin()+100;
  std::nth_element(initial_acceleration.begin(),median,initial_acceleration.end());
  if (*median>=.5 && *median<2.) {
    for (auto & sample:imu) sample.acceleration*=rko::GRAVITY_MAG;
  } else if (*median<5. || *median>20.) {
    throw std::runtime_error("Unrecognized MID-360 IMU acceleration units");
  }
  return imu;
}

void Replay(const fs::path & manifest,const fs::path & trajectory,bool road)
{
  std::ifstream request(manifest);
  std::string protocol,imu_file;
  if (!(request>>protocol>>std::quoted(imu_file)) || protocol!="lidar-studio-lio-v1")
    throw std::runtime_error("Invalid replay request");
  const auto imu=ReadImu(fs::path(std::u8string(imu_file.begin(),imu_file.end())));
  std::ofstream output(trajectory);
  if (!output) throw std::runtime_error("Cannot write RKO-LIO trajectory");
  output.imbue(std::locale::classic());
  output<<"lidar-studio-lio-v1\n"<<std::setprecision(17);

  rko::LIO::Config settings;
  settings.initialization_phase=true;
  settings.voxel_size=road ? 1.0 : .5;
  settings.max_correspondence_distance=road ? 1.0 : .5;
  settings.max_num_threads=2;
  rko::LIO odometry(settings);
  // MID-360 internal extrinsics, LiDAR origin expressed in IMU axes.
  const Sophus::SE3s imu_from_lidar(Eigen::Matrix3s::Identity(),Eigen::Vector3s(-.011,-.02329,.04412));
  std::size_t cursor=0,index=0,accepted=0;
  rko::Nsec last_scan{},last_pose_time{};
  Eigen::Vector3s last_position=Eigen::Vector3s::Zero();
  std::string path;
  while (request>>std::quoted(path)) {
    const auto scan_index=index++;
    const auto started=std::chrono::steady_clock::now();
    auto scan=ReadScan(fs::path(std::u8string(path.begin(),path.end())));
    if (scan.times.max<=last_scan) throw std::runtime_error("Unordered MID-360 scan times");
    last_scan=scan.times.max;
    if (scan.times.min<imu.front().time || scan.times.max>imu.back().time || scan.points.size()<40) continue;
    while (cursor<imu.size() && imu[cursor].time<=scan.times.max) {
      if (cursor>0 && imu[cursor].time-imu[cursor-1].time>std::chrono::milliseconds(100)) {
        if (!accepted) throw std::runtime_error("IMU gap during RKO-LIO initialization");
        output<<"lost "<<scan_index<<'\n';
        return;
      }
      odometry.add_imu_measurement(imu[cursor++]);
    }
    try {
      odometry.register_scan(imu_from_lidar,std::move(scan.points),scan.times);
    } catch (const rko::InputError &) {
      continue;
    } catch (const rko::RegistrationError &) {
      if (!accepted) throw;
      output<<"lost "<<scan_index<<'\n';
      return;
    }
    if (odometry.poses_with_timestamps.empty() ||
        odometry.poses_with_timestamps.back().first!=scan.times.max) continue;
    const Sophus::SE3s pose=odometry.poses_with_timestamps.back().second*imu_from_lidar;
    const Eigen::Vector3s p=pose.translation();
    const auto q=pose.unit_quaternion();
    const double dt=std::chrono::duration<double>(scan.times.max-last_pose_time).count();
    if (!p.allFinite() || !q.coeffs().allFinite() ||
        (accepted && (p-last_position).norm()>.35+(road ? 55. : 15.)*dt)) {
      if (!accepted) throw std::runtime_error("Invalid initial RKO-LIO pose");
      output<<"lost "<<scan_index<<'\n';
      return;
    }
    const double elapsed=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-started).count();
    output<<scan_index<<' '<<p.x()<<' '<<p.y()<<' '<<p.z()<<' '<<q.x()<<' '<<q.y()<<' '<<q.z()<<' '<<q.w()
      <<' '<<elapsed<<" 0 0\n";
    ++accepted;
    last_pose_time=scan.times.max;
    last_position=p;
  }
  output.close();
  if (!request.eof() || !output || !accepted) throw std::runtime_error("RKO-LIO could not estimate poses");
}
}

#ifdef _WIN32
int wmain(int argc,wchar_t ** argv)
#else
int main(int argc,char ** argv)
#endif
{
  if (argc!=4) return 2;
  const fs::path mode(argv[1]);
  if (mode!="indoor" && mode!="road") return 2;
  try {
    Replay(fs::path(argv[2]),fs::path(argv[3]),mode=="road");
    return 0;
  } catch (const std::exception & error) {
    std::cerr<<error.what()<<'\n';
    return 1;
  }
}
