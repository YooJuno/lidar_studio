#include "odometry/odometry_internal.hpp"
#include "mapping_preview.hpp"

#include "lidar_viewer/example_dataset.hpp"
#include "lidar_viewer/platform.hpp"
#include "lidar_viewer/training_job.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <future>
#include <iomanip>
#include <locale>
#include <sstream>
#include <thread>

namespace lidar_viewer::mapping {
namespace {
constexpr auto kProtocol="lidar-studio-lio-v1";

struct ReplayFiles {
  fs::path root=TemporaryDirectory("lidar-studio-lio-");
  ~ReplayFiles() {std::error_code error;fs::remove_all(root,error);}
};

class LioTrajectory
{
public:
  LioTrajectory(const fs::path & path, Method method, const std::vector<FrameHandle> & frames,
    std::size_t first_frame, const LioInput & lio)
  : path_(path),lio_(lio)
  {
    estimate.method=method;
    estimate.scans.resize(frames.size());
    for (std::size_t i=0;i<frames.size();++i) {
      auto & row=estimate.scans[i];
      row.frame=first_frame+i;
      row.timestamp_ns=frames[i].scan_timestamp_ns;
      row.status=Status::NoLioPose;
    }
  }

  std::size_t Read(bool finished)
  {
    std::ifstream input(path_,std::ios::binary);
    input.seekg(offset_);
    std::string line;
    while (std::getline(input,line)) {
      // During replay, the writer may be partway through the last line.
      if (!finished && input.eof()) break;
      if (offset_==0) {
        if (line!=kProtocol && line!=std::string(kProtocol)+"\r")
          throw std::runtime_error("Unsupported LIO trajectory format");
      } else {
        ReadRow(line);
      }
      offset_+=static_cast<std::streamoff>(line.size()+1);
    }
    if (finished && offset_==0) throw std::runtime_error("Unsupported LIO trajectory format");
    if (finished && !input.eof()) throw std::runtime_error("Incomplete LIO trajectory");
    return accepted_;
  }

  MethodResult estimate{};

private:
  void ReadRow(const std::string & line)
  {
    if (lost_) throw std::runtime_error("Invalid LIO loss marker");
    std::istringstream record(line);
    record.imbue(std::locale::classic());
    std::size_t frame_index{};
    const auto valid_frame=[&] {
      return frame_index<lio_.scan_paths.size() && (!previous_ || frame_index>*previous_);
    };
    if (line.rfind("lost ",0)==0) {
      std::string marker,trailing;
      if (!(record>>marker>>frame_index) || record>>trailing || !valid_frame())
        throw std::runtime_error("Invalid LIO loss marker");
      const auto start=std::max(frame_index,lio_.before_range)-lio_.before_range;
      for (auto i=start;i<estimate.scans.size();++i) estimate.scans[i].status=Status::OdometryLost;
      lost_=true;
      return;
    }
    Pose pose;
    auto & p=pose.position;
    auto & q=pose.orientation_xyzw;
    double elapsed{};
    int in_elevator{};
    float elevator_z{};
    std::string trailing;
    if (!(record>>frame_index>>p.x>>p.y>>p.z>>q[0]>>q[1]>>q[2]>>q[3]>>elapsed>>in_elevator>>elevator_z) ||
        record>>trailing || !valid_frame() ||
        !std::isfinite(elapsed) || elapsed<0 || (in_elevator!=0 && in_elevator!=1) ||
        !std::isfinite(elevator_z) || !std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
        std::abs(p.x)>1e6f || std::abs(p.y)>1e6f || std::abs(p.z)>1e6f ||
        !(std::abs(q[0]*q[0]+q[1]*q[1]+q[2]*q[2]+q[3]*q[3]-1.f)<.01f))
      throw std::runtime_error("Invalid LIO pose");
    previous_=frame_index;
    if (frame_index<lio_.before_range) return;
    accepted_=frame_index-lio_.before_range+1;
    auto & row=estimate.scans[accepted_-1];
    row.pose=pose;
    row.registration_ms=elapsed;
    row.status=Status::LioPose;
    if (in_elevator) row.elevator_displacement_m=elevator_z;
  }

  const fs::path & path_;
  const LioInput & lio_;
  std::streamoff offset_{};
  std::optional<std::size_t> previous_;
  std::size_t accepted_{};
  bool lost_{false};
};

std::optional<MethodResult> RunLio(Method method, const std::vector<FrameHandle> & frames,
  std::size_t first_frame, const LioInput & lio, const Options & options, Progress & progress, bool foreground)
{
  const bool rko=method==Method::RkoLio;
  const auto & worker=rko ? lio.rko_worker : lio.worker;
  if (worker.empty() || lio.before_range>lio.scan_paths.size() ||
      lio.scan_paths.size()-lio.before_range!=frames.size() || !HasLioPointTiming(frames.front()) ||
      (!rko && frames.front().motion_profile!=MotionProfile::Mid360Indoor))
    throw std::runtime_error("This method requires its engine and a supported timed LiDAR + IMU recording");
  const auto origin=lio.scan_paths.front().parent_path();
  if (std::any_of(lio.scan_paths.begin(),lio.scan_paths.end(),[&](const fs::path & path) {
        return !path.is_absolute() || path.parent_path()!=origin;
      })) throw std::runtime_error("LIO requires scans from one calibrated recording");

  const ReplayFiles files;
  const auto input=files.root/"input.txt";
  const auto trajectory=files.root/"trajectory.txt";
  const auto log=files.root/"worker.log";
  std::ofstream request(input);
  request<<kProtocol<<'\n'<<std::quoted((origin/kMid360ImuFile).u8string())<<'\n';
  for (const auto & path:lio.scan_paths) {
    if (progress.cancel.load()) return std::nullopt;
    request<<std::quoted(path.u8string())<<'\n';
  }
  request.close();
  if (!request) throw std::runtime_error("Cannot save LIO replay request");
  if (progress.cancel.load()) return std::nullopt;

  TrainingJob replay;
  try {
    std::vector<std::string> args{worker.u8string()};
    if (rko) {
      args.push_back(frames.front().motion_profile==MotionProfile::Mid360Road ? "road" : "indoor");
    } else {
      args.push_back(method==Method::Lio ? "lio" : "elevator");
      args.push_back((worker.parent_path()/"lio-config").u8string());
    }
    args.push_back(input.u8string());
    args.push_back(trajectory.u8string());
    replay.StartCommand(args,log);
  } catch (const std::runtime_error &) {
    throw std::runtime_error("Cannot launch the LIO engine");
  }
  LioTrajectory poses(trajectory,method,frames,first_frame,lio);
  PreviewPublisher preview(frames,options,progress,foreground);
  auto next_update=std::chrono::steady_clock::now();
  while (replay.Running()) {
    if (progress.cancel.load()) replay.Cancel();
    replay.Poll();
    if (foreground && progress.show_preview && !progress.cancel.load() &&
        std::chrono::steady_clock::now()>=next_update) {
      preview.Update(poses.estimate,poses.Read(false));
      next_update=std::chrono::steady_clock::now()+std::chrono::milliseconds(200);
    }
    if (replay.Running()) std::this_thread::sleep_for(std::chrono::milliseconds(25));
  }
  if (progress.cancel.load()) return std::nullopt;
  if (replay.ExitCode().value_or(1)!=0) {
    auto detail=replay.LogTail(1024);
    if (const auto last=detail.find_last_not_of("\r\n");last!=std::string::npos) {
      const auto start=detail.rfind('\n',last);
      detail=detail.substr(start==std::string::npos ? 0 : start+1,
        start==std::string::npos ? last+1 : last-start);
    }
    throw std::runtime_error(detail.empty() ? "LIO replay failed" : detail);
  }
  preview.Update(poses.estimate,poses.Read(true));
  return std::move(poses.estimate);
}
}

fs::path FindLioWorker(Method method)
{
  std::error_code error;
  const auto beside_app=ExecutablePath().parent_path();
#ifdef _WIN32
  const auto name=method==Method::RkoLio ? "lidar_studio_rko_lio.exe" : "lidar_studio_lio.exe";
#else
  const auto name=method==Method::RkoLio ? "lidar_studio_rko_lio" : "lidar_studio_lio";
#endif
  const auto * override_path=std::getenv(method==Method::RkoLio ? "LIDAR_STUDIO_RKO_LIO_WORKER" : "LIDAR_STUDIO_LIO_WORKER");
  const auto worker=override_path && *override_path ? fs::u8path(override_path) : beside_app/name;
  if (!worker.is_absolute() || !fs::is_regular_file(worker,error) ||
      (method!=Method::RkoLio && !fs::is_regular_file(worker.parent_path()/"lio-config/yaml/root_config.yaml",error))) return {};
  return worker;
}

bool HasLioPointTiming(const FrameHandle & frame)
{
  if (frame.motion_profile==MotionProfile::None || !frame.imu_timeline) return false;
  auto sidecar=frame.path;
  sidecar.replace_extension(kLivoxTimingExtension);
  std::error_code error;
  return fs::is_regular_file(sidecar,error);
}

Result RunComparison(const std::vector<FrameHandle> & frames, std::size_t first_frame,
  const Options & options, const std::vector<Method> & methods, const LioInput & lio, Progress & progress)
{
  if (frames.size()<2 || methods.empty()) throw std::invalid_argument("Pick at least two scans and one method");
  std::vector<Method> baseline;
  for (auto method:methods) if (!IsLio(method) && !IsNativeOdometry(method)) baseline.push_back(method);
  auto result=baseline.empty() ? Result{} : Run(frames,first_frame,options,baseline,progress);
  const auto reported_error=[&](Method method,const std::exception & e) {
    if (!result.odometry_error.empty()) result.odometry_error+='\n';
    result.odometry_error+=std::string(MethodName(method))+" — "+e.what();
  };
  std::future<std::optional<MethodResult>> rko_replay;
  const auto rko=std::find(methods.begin(),methods.end(),Method::RkoLio);
  const auto can_overlap=[](Method method) {return IsNativeOdometry(method) || IsLio(method);};
  // Let RKO replay while the earlier methods work. Export and alignment still
  // follow the user's method order and each replay owns its scratch directory.
  if (rko!=methods.end() && std::any_of(methods.begin(),rko,can_overlap) &&
      !progress.cancel.load() && std::thread::hardware_concurrency()>=4) {
    try {
      rko_replay=std::async(std::launch::async,[&] {
        return RunLio(Method::RkoLio,frames,first_frame,lio,options,progress,false);
      });
    } catch (const std::system_error &) {
      // If a worker thread is unavailable, replay in the normal order.
    }
  }
  for (auto method:methods) {
    if (progress.cancel.load()) break;
    if (!IsLio(method) && !IsNativeOdometry(method)) continue;
    const auto complete=progress.completed.load()+frames.size()*(IsNativeOdometry(method) ? 2 : 1);
    try {
      std::optional<MethodResult> estimate;
      if (IsNativeOdometry(method)) {
        progress.active_odometry.store(static_cast<int>(method));
        switch (method) {
          case Method::KissIcp: estimate=EstimateKissIcp(frames,first_frame,options,progress);break;
          case Method::Loam: estimate=EstimateLoam(frames,first_frame,options,progress);break;
          case Method::ContinuousIcp: estimate=EstimateContinuousIcp(frames,first_frame,options,progress);break;
          case Method::KinematicIcp: estimate=EstimateKinematicIcp(frames,first_frame,options,lio.wheel,progress);break;
          default: throw std::invalid_argument("Unknown native odometry method");
        }
        progress.active_odometry.store(-1);
      } else {
        progress.active_odometry.store(static_cast<int>(method));
        progress.awaiting_lio.store(true);
        estimate=method==Method::RkoLio && rko_replay.valid() ? rko_replay.get() :
          RunLio(method,frames,first_frame,lio,options,progress,true);
        progress.awaiting_lio.store(false);
        progress.active_odometry.store(-1);
      }
      if (!estimate || progress.cancel.load()) break;
      const auto reference=std::find_if(result.methods.begin(),result.methods.end(),
        [](const MethodResult & run) {return !run.map.empty();});
      if (std::any_of(estimate->scans.begin(),estimate->scans.end(),[](const ScanResult & scan) {return scan.pose.has_value();}))
        FuseTrajectoryMap(*estimate,frames,options,reference==result.methods.end() ? nullptr : &*reference,progress);
      else progress.completed.store(complete);
      if (!progress.cancel.load()) result.methods.push_back(std::move(*estimate));
    } catch (const std::exception & e) {
      progress.awaiting_lio.store(false);
      progress.active_odometry.store(-1);
      reported_error(method,e);
      progress.completed.store(complete);
    }
  }
  result.cancelled=progress.cancel.load();
  return result;
}
}  // namespace lidar_viewer::mapping
