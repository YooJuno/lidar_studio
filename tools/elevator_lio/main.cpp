// SPDX-License-Identifier: GPL-2.0-or-later
// Drives the Elevator-LIO replay pipeline using recorded scan and IMU files.

#include "support/LIONode.h"
#include "estimator/IMUProcess.h"
#include "elevator/ElevatorSelfExit.h"
#include "node/LidarPipeline.h"
#include "../common/livox_replay_scan.hpp"

#include <cstdint>
#include <stdexcept>

namespace fs = std::filesystem;
FSM::State FSM::current_state = FSM::State::Waitting;
std::shared_ptr<EskfEstimator> p_eskf_estimator;
KD_TREE<PointType> ikdtree;
std::shared_ptr<IkdMap<PointType>> ikd_map;
vector<BoxPointType> cub_needrm;
PointCloudXYZI::Ptr down_effect_cloud_lidar(new PointCloudXYZI);
PointCloudXYZI::Ptr down_reject_cloud_lidar(new PointCloudXYZI);
PointCloudXYZI::Ptr map_world(new PointCloudXYZI);
vector<string> incremental_paths;
double lidar_end_time = 0;
double min_filter_size = 0;
bool G_SCALE_UP = false;
bool EXIT_FROM_ELEVATOR = false;
bool ELEVATOR_TRIGGER = false;
string current_tempdir_log;
string package_share_path;

namespace {
SharedBuffers::LidarFrame DecodeScan(const lidar_studio::replay::LivoxScan & scan,std::int64_t time_origin) {
  const double base = (scan.start_ns - time_origin) * 1e-9;
  const auto count = scan.points.size();
  if (!count) throw std::runtime_error("Empty MID-360 scan");
  const auto stride=std::max(1,point_filter_num);
  auto cloud = std::make_shared<PointCloudXYZI>();
  cloud->reserve(count / stride);
  std::uint32_t end_offset = 0;
  std::size_t valid_returns = 0;
  for (std::size_t i = 0; i < count; ++i) {
    const auto offset=scan.Offset(i);
    const auto tag=scan.timing[i][4],line=scan.timing[i][5];
    end_offset = std::max(end_offset, offset);
    if (line >= 6 || ((tag & 0x30) != 0x10 && (tag & 0x30) != 0)) continue;
    const auto & raw=scan.points[i];
    if (++valid_returns % stride || !keepLidarPoint(raw[0],raw[1],raw[2])) continue;
    PointType p{};
    p.x=raw[0];p.y=raw[1];p.z=raw[2];p.intensity=raw[3];
    p.curvature = offset * 1e-6f;
    cloud->push_back(p);
  }
  return {cloud, base, base + end_offset * 1e-9};
}

struct TimedImu {
  std::int64_t stamp;
  ImuMsgConst message;
};

std::vector<TimedImu> ReadImu(const fs::path & file, std::int64_t & origin) {
  std::ifstream input(file);
  if (!input) throw std::runtime_error("Cannot open raw IMU samples");
  std::vector<TimedImu> samples;
  for (std::string line; std::getline(input, line);) {
    std::istringstream row(line);
    std::int64_t stamp{};
    auto msg = std::make_shared<ImuMsg>();
    auto & a = msg->linear_acceleration;
    auto & g = msg->angular_velocity;
    std::string trailing;
    if (!(row >> stamp >> a.x >> a.y >> a.z >> g.x >> g.y >> g.z) || row >> trailing ||
        !std::isfinite(a.x) || !std::isfinite(a.y) || !std::isfinite(a.z) ||
        !std::isfinite(g.x) || !std::isfinite(g.y) || !std::isfinite(g.z) || stamp <= 0 || stamp > 4000000000000000000ll || samples.size() >= 1000000)
      throw std::runtime_error("Invalid raw IMU sample");
    samples.push_back({stamp, msg});
  }
  if (!input.eof() || samples.size() < 200) throw std::runtime_error("Need 200 raw IMU samples");
  std::stable_sort(samples.begin(), samples.end(), [](const auto & a, const auto & b) {return a.stamp < b.stamp;});
  samples.erase(std::unique(samples.begin(), samples.end(),
    [](const auto & a, const auto & b) {return a.stamp == b.stamp;}), samples.end());
  origin = samples.front().stamp - 1000000000;
  for (auto & sample : samples) {
    auto msg = std::make_shared<ImuMsg>(*sample.message);
    msg->header.stamp = (sample.stamp - origin) * 1e-9;
    sample.message = std::move(msg);
  }
  return samples;
}

void Replay(const fs::path & manifest, const fs::path & result, bool elevator) {
  // The official Livox config supplies the exact extrinsics published for this dataset.
  load_root_yaml("root_config.yaml");
  elevator_enable = elevator;
  log_save_enable = CovMatrix_vis = EleState_vis = wheel_enable = false;
  auto logging = runtimeLogger().config();
  logging.file.enabled = false;
  runtimeLogger().configure(logging);
  global_map_pub_enable = false;
  min_filter_size = filter_size;
  p_eskf_estimator = std::make_shared<EskfEstimator>();
  init_ikd_map();

  std::ifstream request(manifest);
  std::string protocol, imu_path;
  if (!(request >> protocol >> std::quoted(imu_path)) || protocol != "lidar-studio-lio-v1")
    throw std::runtime_error("Invalid replay request");
  const auto sensor_mount=fs::u8path(imu_path).parent_path()/"imu-from-lidar-translation.txt";
  if(fs::exists(sensor_mount)) {
    std::ifstream calibration(sensor_mount);
    Eigen::Vector3d translation;
    std::string trailing;
    if(!(calibration>>translation.x()>>translation.y()>>translation.z()) || calibration>>trailing ||
        !translation.allFinite() || translation.norm()>2.)
      throw std::runtime_error("Invalid recording LiDAR-to-IMU calibration");
    imu_R_lidar.setIdentity();
    imu_t_lidar=translation;
  }
  std::int64_t clock_origin{};
  const auto imu = ReadImu(fs::u8path(imu_path), clock_origin);
  auto buffers = std::make_shared<SharedBuffers>();
  lio_ros::Node node;
  IMUProcess motion;
  ElevatorSelfExit self_exit(motion.elev_process, p_eskf_estimator);
  LidarPipeline pipeline(node, buffers, p_eskf_estimator, motion, self_exit, ikd_map);

  Eigen::Vector3d mean_acc{}, mean_gyro{};
  std::size_t cursor = 0, initialized = 0;
  for (; cursor < imu.size(); ++cursor) {
    State state;
    auto msg = imu[cursor].message;
    if (motion.init(msg, 200, mean_acc, mean_gyro, state)) {
      p_eskf_estimator->mean_acc_ = mean_acc;
      p_eskf_estimator->mean_gyr_ = mean_gyro;
      p_eskf_estimator->set_cur_state(state);
      motion.set_init_state(state, msg->header.stamp);
      initialized = cursor++;
      break;
    }
  }
  if (cursor >= imu.size()) throw std::runtime_error("IMU initialization did not converge");

  std::ofstream output(result);
  if (!output) throw std::runtime_error("Cannot write LIO trajectory");
  output << "lidar-studio-lio-v1\n" << std::setprecision(17);
  double last_imu = imu[initialized].message->header.stamp;
  double previous_time = -std::numeric_limits<double>::infinity();
  double last_pose_time = 0;
  Eigen::Vector3d last_pose{};
  std::size_t accepted = 0, sequence = 0;
  std::string scan_path;
  lidar_studio::replay::LivoxScan raw_scan;
  while (request >> std::quoted(scan_path)) {
    const auto index = sequence++;
    raw_scan.Read(fs::u8path(scan_path));
    auto frame = DecodeScan(raw_scan,clock_origin);
    const double end_time = frame.end_time;
    if (end_time <= previous_time) throw std::runtime_error("Unordered scan end times");
    previous_time = end_time;
    if (frame.cloud->size() < 10 || frame.base_time < imu[initialized].message->header.stamp ||
        end_time > imu.back().message->header.stamp) continue;
    const auto started = std::chrono::steady_clock::now();
    while (last_imu < end_time && cursor < imu.size()) {
      auto msg = imu[cursor++].message;
      if (msg->header.stamp-last_imu>.1) throw std::runtime_error("IMU gap exceeds 100 ms");
      last_imu = msg->header.stamp;
      motion.integration(msg, mean_acc);
      if (!elevator_enable) continue;
      State state;
      motion.get_state_at_t(state, last_imu);
      const auto & a = msg->linear_acceleration;
      const Eigen::Vector3d raw(a.x, a.y, a.z);
      const Eigen::Vector3d acc = state.q * ((G_SCALE_UP ? raw * G_m_s2 : raw) - state.ba) + state.g;
      const auto outcome = self_exit.process({last_imu, acc.z(), state.vz, state.in_elevator}, state);
      if (outcome.apply_waiting_zupt) {
        motion.elev_process.applyZeroVelocityUpdateZ(state);
        motion.set_state_at_t(state, last_imu);
        p_eskf_estimator->set_cur_state(state);
      }
    }
    lidar_end_time = end_time;
    buffers->pushLidarFrame(std::move(frame));
    FSM::current_state = FSM::State::LidarProcess;
    const auto scan = pipeline.process();
    if (!scan.processed) continue;
    const auto & state = scan.post_state;
    Eigen::Vector3d t = state.p + state.q * imu_t_lidar;
    t.z() += state.z;
    const Eigen::Quaterniond q = state.q * Eigen::Quaterniond(imu_R_lidar);
    // These indoor robot examples cannot move this fast. Keep the usable
    // prefix when the filter diverges instead of accumulating a spurious map.
    constexpr double maximum_speed_mps = 15.;
    constexpr double position_slack_m = .35;
    const bool invalid_pose = !t.allFinite() || !q.coeffs().allFinite() || std::abs(q.norm()-1)>.01;
    if (invalid_pose || (accepted && (t-last_pose).norm() >
        position_slack_m+maximum_speed_mps*(end_time-last_pose_time))) {
      output << "lost " << index << '\n';
      break;
    }
    last_pose = t;
    last_pose_time = end_time;
    const auto elapsed = std::chrono::duration<double, std::milli>(
      std::chrono::steady_clock::now() - started).count();
    output << index << ' ' << t.x() << ' ' << t.y() << ' ' << t.z() << ' '
           << q.x() << ' ' << q.y() << ' ' << q.z() << ' ' << q.w() << ' '
           << elapsed << ' ' << state.in_elevator << ' ' << state.z << '\n';
    ++accepted;
    if (accepted==1 || accepted%12==0) output.flush();
  }
  if (!request && !request.eof()) throw std::runtime_error("Invalid scan manifest");
  output.close();
  if (!output || !accepted) throw std::runtime_error("No LIO poses. Check IMU coverage and initial stationary interval.");
}
}

#ifdef _WIN32
int wmain(int argc, wchar_t ** argv) {
#else
int main(int argc, char ** argv) {
#endif
  const auto mode=argc>1 ? fs::path(argv[1]).u8string() : std::string{};
  if (argc != 5 || (mode != "lio" && mode != "elevator")) {
    std::cerr << "Usage: lidar_studio_lio lio|elevator CONFIG_DIR MANIFEST TRAJECTORY\n";
    return 2;
  }
  try {
    package_share_path=fs::path(argv[2]).u8string();
    Replay(fs::path(argv[3]),fs::path(argv[4]),mode=="elevator");
    return 0;
  } catch (const std::exception & e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
