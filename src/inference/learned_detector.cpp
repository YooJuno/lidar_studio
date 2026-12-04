#include "lidar_viewer/learned_detector.hpp"
#include "lidar_viewer/platform.hpp"
#include "detector_models.hpp"
#include "model_process.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstring>
#include <fstream>
#include <mutex>
#include <stdexcept>
#include <thread>
#include <utility>
#ifndef _WIN32
#include <csignal>
#include <pthread.h>
#endif

namespace lidar_viewer
{
namespace
{
using inference::ModelProcess;
using inference::kDetectorModels;
namespace fs=std::filesystem;

struct DetectorConfig {
  fs::path python;
  std::array<fs::path,kDetectorModels.size()> models;
  std::string provider{"auto"};
  bool managed{false};
};

DetectorConfig ReadDetectorConfig()
{
  DetectorConfig config;
  std::ifstream file(UserConfigurationDirectory()/"detector.cfg");
  for (std::string line; std::getline(file,line);) {
    if (!line.empty() && line.back()=='\r') line.pop_back();
    const auto equal=line.find('=');
    if (equal==std::string::npos) continue;
    const auto key=line.substr(0,equal),value=line.substr(equal+1);
    if (key=="python") config.python=fs::u8path(value);
    else if (key=="provider" && value=="cpu") config.provider=value;
    else if (key=="managed_runtime") config.managed=value=="1";
    else {
      for (std::size_t i=0;i<kDetectorModels.size();++i)
        if (key==kDetectorModels[i].config_key) config.models[i]=fs::u8path(value);
    }
  }
  return config;
}

bool HasModelWeights(const fs::path & directory,std::string_view model)
{
  if (directory.empty()) return false;
  const auto nonempty_file=[&](const char * name) {
    std::error_code error;
    const auto path=directory/name;
    return fs::is_regular_file(path,error) && fs::file_size(path,error)>0 && !error;
  };
  if (model=="transfusion") return nonempty_file("transfusion.onnx");
  return nonempty_file("pts_voxel_encoder.onnx") && nonempty_file("pts_backbone_neck_head.onnx");
}

struct DetectorPaths {
  fs::path python, weights;
  std::string provider;
  bool isolated{false}, bundled_weights{false};
};

DetectorPaths ResolveDetectorPaths(const fs::path & root,const DetectorConfig & config,std::size_t index)
{
  const auto & model=kDetectorModels[index];
  const auto assets=root.parent_path()/"detector";
  const auto bundled_python=inference::BundledDetectorPython(assets);
  DetectorPaths paths{config.python,config.models[index],config.provider,config.managed || config.python==bundled_python};
  if ((model.id=="short_range" || model.id=="base") && paths.weights.empty() && !config.models.front().empty())
    paths.weights=config.models.front().parent_path()/model.folder;
  // A removed or incomplete download can fall back to the copy shipped with the app.
  if (model.id=="tiny" || model.id=="short_range") {
    std::error_code error;
    const auto bundled_weights=assets/"models"/model.folder;
    const bool managed_path=paths.weights.lexically_normal()==(inference::DetectorDataDirectory()/model.folder).lexically_normal();
    if (((paths.python.empty() && paths.weights.empty()) ||
         (paths.python==bundled_python && !fs::is_directory(paths.weights,error)) ||
         (managed_path && !HasModelWeights(paths.weights,model.id))) &&
        fs::is_regular_file(bundled_python,error) && fs::is_directory(bundled_weights,error))
      paths={bundled_python,bundled_weights,"cpu",true,true};
    else
      paths.bundled_weights=paths.weights==bundled_weights;
  }
  return paths;
}

// All supported release architectures are little endian. Encode fields
// individually: the wire protocol contains no C++ struct padding.
static_assert(sizeof(float)==4,"Detector protocol requires float32");

struct Request {
  std::uint64_t revision{0};float threshold{.35f},yaw{0};
  std::shared_ptr<const std::vector<KittiPoint>> scan;
};
DetectorResult ReadReply(ModelProcess & child,float yaw) {
  std::array<char,4> magic{};DetectorResult result;std::uint32_t count=0,length=0;
  std::array<char,24> header{};child.Read(header.data(),header.size());
  std::memcpy(magic.data(),header.data(),4);std::memcpy(&result.revision,header.data()+4,8);
  std::memcpy(&count,header.data()+12,4);std::memcpy(&result.latency_ms,header.data()+16,4);std::memcpy(&length,header.data()+20,4);
  const std::string tag(magic.data(),4);
  if ((tag!="LDR1" && tag!="LDE1") || count>4096 || length>16384)
    throw std::runtime_error("Invalid detector reply");
  result.detail.resize(length);child.Read(result.detail.data(),length);
  if (tag=="LDE1") {result.error=result.detail;if (count) throw std::runtime_error("Invalid detector error reply");}
  result.detections.reserve(count);
  // Read the contiguous wire payload once instead of issuing one pipe read per box.
  static thread_local std::vector<std::array<float,9>> boxes;
  boxes.resize(count);child.Read(boxes.data(),static_cast<std::size_t>(count)*36);
  for (const auto & box:boxes)
    result.detections.push_back(algorithms::DecodeCenterPointBox(box.data(),yaw));
  return result;
}

} // namespace

struct LearnedDetector::Impl {
  mutable std::mutex mutex;std::mutex process_mutex;std::condition_variable cv;
  ModelProcess child;std::thread thread;bool stop{false};
  DetectorStatus status;std::optional<Request> pending;std::optional<DetectorResult> result;
};
LearnedDetector::LearnedDetector():impl_(std::make_unique<Impl>()) {}
LearnedDetector::~LearnedDetector() {Stop();}
void LearnedDetector::Stop() {
  {std::lock_guard<std::mutex> lock(impl_->mutex);impl_->stop=true;impl_->pending.reset();}
  impl_->cv.notify_all();
  {std::lock_guard<std::mutex> lock(impl_->process_mutex);impl_->child.Kill();}
  if (impl_->thread.joinable()) impl_->thread.join();
  {std::lock_guard<std::mutex> lock(impl_->process_mutex);impl_->child.Close();}
}
void LearnedDetector::Start(const std::filesystem::path & root,const std::string & variant,int cpu_threads) {
  const auto definition=std::find_if(kDetectorModels.begin(),kDetectorModels.end(),
    [&](const auto & model){return model.id==variant;});
  if (definition==kDetectorModels.end()) throw std::invalid_argument("Unknown detector model");
  if(cpu_threads<0 || cpu_threads>64) throw std::invalid_argument("CPU thread count must be 0..64");
  Stop();
  const auto config=UserConfigurationDirectory()/"detector.cfg";
  const auto paths=ResolveDetectorPaths(root,ReadDetectorConfig(),definition-kDetectorModels.begin());
  {std::lock_guard<std::mutex> lock(impl_->mutex);
    impl_->stop=false;impl_->result.reset();impl_->status={};
    if (!fs::is_regular_file(paths.python) || !fs::is_directory(paths.weights)) {
      impl_->status.message="Model runtime is not installed. Run detector setup.";return;
    }
    impl_->status.configured=true;impl_->status.message="Loading "+std::string(paths.bundled_weights ? "bundled " : "")+variant+" model...";
  }
  impl_->thread=std::thread([this,root,paths,variant,config,cpu_threads] {
#ifndef _WIN32
    // A closed worker pipe must raise an error, never terminate the GUI.
    sigset_t blocked;sigemptyset(&blocked);sigaddset(&blocked,SIGPIPE);pthread_sigmask(SIG_BLOCK,&blocked,nullptr);
#endif
    try {
      std::filesystem::create_directories(config.parent_path());
      {std::lock_guard<std::mutex> process_lock(impl_->process_mutex);
        std::lock_guard<std::mutex> lock(impl_->mutex);if (impl_->stop) return;
        std::vector<std::filesystem::path> arguments{"-B","-u"};
        if (paths.isolated) arguments.insert(arguments.end(),{"-E","-s"});
        arguments.insert(arguments.end(),{root/"detector_worker.py","--model-dir",paths.weights,
          "--provider",paths.provider,"--model",variant,"--native-dir",ExecutablePath().parent_path()});
        if(cpu_threads) arguments.insert(arguments.end(),{"--cpu-threads",std::to_string(cpu_threads)});
        impl_->child.Open(paths.python,arguments,config.parent_path()/"detector.log");
      }
      auto ready=ReadReply(impl_->child,0);
      if (ready.revision || !ready.error.empty()) throw std::runtime_error(ready.error.empty() ? "Invalid detector startup reply" : ready.error);
      {std::lock_guard<std::mutex> lock(impl_->mutex);impl_->status.ready=true;impl_->status.provider=ready.detail;impl_->status.message="Ready";}
      const bool with_intensity=variant=="transfusion";
      const std::size_t stride=with_intensity ? 4 : 3;
      std::vector<float> coordinates; // Reuse IPC storage across scans.
      while (true) {
        Request request;
        {std::unique_lock<std::mutex> lock(impl_->mutex);impl_->cv.wait(lock,[this]{return impl_->stop || impl_->pending.has_value();});
          if (impl_->stop) break;
          request=std::move(*impl_->pending);impl_->pending.reset();}
        const auto processing_started=std::chrono::steady_clock::now();
        coordinates.clear();coordinates.reserve(request.scan->size()*stride);
        const float c=std::cos(request.yaw),s=std::sin(request.yaw);
        for (const auto & point:*request.scan) {
          coordinates.push_back(c*point.x+s*point.y);coordinates.push_back(-s*point.x+c*point.y);coordinates.push_back(point.z);
          if (with_intensity) coordinates.push_back(point.intensity);
        }
        const auto count=static_cast<std::uint32_t>(request.scan->size());
        request.scan.reset();
        std::array<char,20> header{};std::memcpy(header.data(),with_intensity ? "LDQ2" : "LDQ1",4);
        std::memcpy(header.data()+4,&request.revision,8);std::memcpy(header.data()+12,&count,4);std::memcpy(header.data()+16,&request.threshold,4);
        impl_->child.Write(header.data(),header.size());
        impl_->child.Write(coordinates.data(),coordinates.size()*sizeof(float));
        auto result=ReadReply(impl_->child,request.yaw);
        result.processing_ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-processing_started).count();
        if (result.revision!=request.revision) throw std::runtime_error("Detector frame revision mismatch");
        std::lock_guard<std::mutex> lock(impl_->mutex);impl_->result=std::move(result);
      }
    } catch (const std::exception & error) {
      {std::lock_guard<std::mutex> process_lock(impl_->process_mutex);impl_->child.Close();}
      std::lock_guard<std::mutex> lock(impl_->mutex);
      if (!impl_->stop) {impl_->status.failed=true;impl_->status.ready=false;impl_->status.message=error.what();}
    }
  });
}
std::map<std::string_view,DetectorModelInstallation> LearnedDetector::ModelInstallations(const fs::path & root)
{
  const auto config=ReadDetectorConfig();
  std::map<std::string_view,DetectorModelInstallation> installations;
  for (std::size_t i=0;i<kDetectorModels.size();++i) {
    const auto & model=kDetectorModels[i];
    const auto paths=ResolveDetectorPaths(root,config,i);
    auto & installation=installations[model.id];
    std::error_code error;
    if (!fs::is_regular_file(paths.python,error) || !HasModelWeights(paths.weights,model.id)) continue;
    if (paths.bundled_weights) installation=DetectorModelInstallation::Bundled;
    else if (inference::IsManagedModelDirectory(paths.weights,model)) installation=DetectorModelInstallation::Downloaded;
    else installation=DetectorModelInstallation::External;
  }
  return installations;
}
DetectorStatus LearnedDetector::Status() const {std::lock_guard<std::mutex> lock(impl_->mutex);return impl_->status;}
void LearnedDetector::Submit(std::uint64_t revision,const std::vector<KittiPoint> & scan,float threshold,float yaw) {
  Submit(revision,std::make_shared<const std::vector<KittiPoint>>(scan),threshold,yaw);
}
void LearnedDetector::Submit(std::uint64_t revision,std::shared_ptr<const std::vector<KittiPoint>> scan,float threshold,float yaw) {
  if (!scan || scan->size()>4000000) throw std::runtime_error("Detector supports at most 4 million points per scan");
  if (!std::isfinite(yaw) || !std::isfinite(threshold) || threshold<.01f || threshold>.99f)
    throw std::invalid_argument("Invalid detector threshold or yaw");
  Request request;request.revision=revision;request.threshold=threshold;request.yaw=yaw;request.scan=std::move(scan);
  {std::lock_guard<std::mutex> lock(impl_->mutex);if (impl_->stop || !impl_->status.configured || impl_->status.failed) return;impl_->pending=std::move(request);}
  impl_->cv.notify_one();
}
std::optional<DetectorResult> LearnedDetector::Poll() {
  std::lock_guard<std::mutex> lock(impl_->mutex);auto result=std::move(impl_->result);impl_->result.reset();return result;
}
} // namespace lidar_viewer
