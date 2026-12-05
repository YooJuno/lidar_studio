#include "lidar_viewer/lio_mapping.hpp"

#include "lidar_viewer/example_dataset.hpp"
#include "lidar_viewer/platform.hpp"
#include "lidar_viewer/training_job.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <fstream>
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

MethodResult ReadLioResult(const fs::path & trajectory, Method method,
  const std::vector<FrameHandle> & frames, std::size_t first_frame, const LioInput & lio)
{
  MethodResult estimate{};
  estimate.method=method;
  estimate.scans.resize(frames.size());
  for (std::size_t i=0; i<frames.size(); ++i) {
    auto & row=estimate.scans[i];
    row.frame=first_frame+i;
    row.timestamp_ns=frames[i].scan_timestamp_ns;
    row.status=Status::NoLioPose;
  }
  std::ifstream input(trajectory);
  std::string line;
  if (!std::getline(input,line) || (line!=kProtocol && line!=std::string(kProtocol)+"\r"))
    throw std::runtime_error("Unsupported LIO trajectory format");
  std::optional<std::size_t> previous;
  while (std::getline(input,line)) {
    std::istringstream record(line);
    record.imbue(std::locale::classic());
    std::size_t frame_index{};
    if (line.rfind("lost ",0)==0) {
      std::string marker,trailing;
      if (!(record>>marker>>frame_index) || record>>trailing || frame_index>=lio.scan_paths.size() ||
          (previous && frame_index<=*previous) || input.peek()!=std::char_traits<char>::eof())
        throw std::runtime_error("Invalid LIO loss marker");
      const auto start=std::max(frame_index,lio.before_range)-lio.before_range;
      for (auto i=start;i<estimate.scans.size();++i) estimate.scans[i].status=Status::LioLost;
      break;
    }
    Pose pose;
    auto & p=pose.position;
    auto & q=pose.orientation_xyzw;
    double elapsed{};
    int in_elevator{};
    float elevator_z{};
    std::string trailing;
    if (!(record>>frame_index>>p.x>>p.y>>p.z>>q[0]>>q[1]>>q[2]>>q[3]>>elapsed>>in_elevator>>elevator_z) ||
        record>>trailing || frame_index>=lio.scan_paths.size() || (previous && frame_index<=*previous) ||
        !std::isfinite(elapsed) || elapsed<0 || (in_elevator!=0 && in_elevator!=1) ||
        !std::isfinite(elevator_z) || !std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
        std::abs(p.x)>1e6f || std::abs(p.y)>1e6f || std::abs(p.z)>1e6f ||
        !(std::abs(q[0]*q[0]+q[1]*q[1]+q[2]*q[2]+q[3]*q[3]-1.f)<.01f))
      throw std::runtime_error("Invalid LIO pose");
    previous=frame_index;
    if (frame_index<lio.before_range) continue;
    auto & row=estimate.scans[frame_index-lio.before_range];
    row.pose=pose;
    row.registration_ms=elapsed;
    row.status=Status::LioPose;
    if (in_elevator) row.elevator_displacement_m=elevator_z;
  }
  if (!input.eof()) throw std::runtime_error("Incomplete LIO trajectory");
  return estimate;
}

std::optional<MethodResult> RunLio(Method method, const std::vector<FrameHandle> & frames,
  std::size_t first_frame, const LioInput & lio, const ReplayFiles & files, Progress & progress)
{
  const auto trajectory=files.root/"trajectory.txt";
  const auto config=lio.worker.parent_path()/"lio-config";
  const auto log=files.root/"worker.log";
  fs::remove(trajectory);
  TrainingJob replay;
  try {
    replay.StartCommand({lio.worker.u8string(),method==Method::Lio ? "lio" : "elevator",
      config.u8string(),(files.root/"input.txt").u8string(),trajectory.u8string()},log);
  } catch (const std::runtime_error &) {
    throw std::runtime_error("Cannot launch the LIO engine");
  }
  progress.awaiting_lio.store(true);
  while (replay.Running()) {
    if (progress.cancel.load()) replay.Cancel();
    replay.Poll();
    if (replay.Running()) std::this_thread::sleep_for(std::chrono::milliseconds(25));
  }
  progress.awaiting_lio.store(false);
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
  return ReadLioResult(trajectory,method,frames,first_frame,lio);
}
}

fs::path FindLioWorker()
{
  std::error_code error;
  const auto beside_app=ExecutablePath().parent_path();
#ifdef _WIN32
  const auto name="lidar_studio_lio.exe";
#else
  const auto name="lidar_studio_lio";
#endif
  const auto * override_path=std::getenv("LIDAR_STUDIO_LIO_WORKER");
  const auto worker=override_path && *override_path ? fs::u8path(override_path) : beside_app/name;
  if (!worker.is_absolute() || !fs::is_regular_file(worker,error) ||
      !fs::is_regular_file(worker.parent_path()/"lio-config/yaml/root_config.yaml",error)) return {};
  return worker;
}

bool HasLioPointTiming(const FrameHandle & frame)
{
  if (!frame.calibrated_livox_recording || !frame.imu_timeline) return false;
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
  for (auto method:methods) if (!IsLio(method)) baseline.push_back(method);
  auto result=baseline.empty() ? Result{} : Run(frames,first_frame,options,baseline,progress);
  if (baseline.size()==methods.size() || progress.cancel.load()) {
    result.cancelled=progress.cancel.load();
    return result;
  }
  try {
    if (lio.worker.empty() || lio.before_range>lio.scan_paths.size() ||
        lio.scan_paths.size()-lio.before_range!=frames.size() || !HasLioPointTiming(frames.front()))
      throw std::runtime_error("LIO needs a prepared MID-360 recording and the LIO engine");
    const ReplayFiles files;
    std::ofstream request(files.root/"input.txt");
    const auto origin=lio.scan_paths.front().parent_path();
    request << kProtocol << '\n' << std::quoted((origin/kMid360ImuFile).u8string()) << '\n';
    for (const auto & path:lio.scan_paths) {
      if (progress.cancel.load()) break;
      if (!path.is_absolute() || path.parent_path()!=origin)
        throw std::runtime_error("LIO requires scans from one calibrated recording");
      request << std::quoted(path.u8string()) << '\n';
    }
    request.close();
    if (!request) throw std::runtime_error("Cannot save LIO replay request");

    for (auto method:methods) {
      if (progress.cancel.load()) break;
      if (!IsLio(method)) continue;
      const auto complete=progress.completed.load()+frames.size();
      try {
        auto estimate=RunLio(method,frames,first_frame,lio,files,progress);
        if (!estimate) break;
        const auto reference=std::find_if(result.methods.begin(),result.methods.end(),
          [](const MethodResult & run) {return !run.map.empty();});
        if (std::any_of(estimate->scans.begin(),estimate->scans.end(),[](const ScanResult & scan) {return scan.pose.has_value();}))
          FuseLioMap(*estimate,frames,options,reference==result.methods.end() ? nullptr : &*reference,progress);
        else progress.completed.store(complete);
        if (!progress.cancel.load()) result.methods.push_back(std::move(*estimate));
      } catch (const std::exception & e) {
        if (!result.lio_error.empty()) result.lio_error+='\n';
        result.lio_error+=std::string(MethodName(method))+" — "+e.what();
        progress.completed.store(complete);
      }
    }
  } catch (const std::exception & e) {
    result.lio_error=e.what();
  }
  result.cancelled=progress.cancel.load();
  return result;
}
}  // namespace lidar_viewer::mapping
