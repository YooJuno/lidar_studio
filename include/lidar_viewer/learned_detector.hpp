#pragma once
#include "lidar_viewer/algorithms/detection.hpp"
#include <cstdint>
#include <filesystem>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <string_view>

namespace lidar_viewer
{
struct DetectorResult {
  std::uint64_t revision{0};
  std::vector<algorithms::Detection> detections;
  float latency_ms{0};
  std::string detail, error;
  double processing_ms{0}; // Packing, IPC and inference; excludes startup/queue wait.
};
struct DetectorStatus {
  bool configured{false}, ready{false}, failed{false};
  std::string message, provider;
};
enum class DetectorModelInstallation {Missing, Downloaded, Bundled, External};
// One persistent isolated Python/ONNX process and one latest-only request slot.
// Neither model loading nor inference runs on the rendering / ROS threads.
class LearnedDetector {
public:
  LearnedDetector();
  ~LearnedDetector();
  LearnedDetector(const LearnedDetector &)=delete;
  LearnedDetector & operator=(const LearnedDetector &)=delete;
  void Start(const std::filesystem::path & python_root,const std::string & model="tiny",int cpu_threads=0);
  void Stop();
  DetectorStatus Status() const;
  static std::map<std::string_view,DetectorModelInstallation> ModelInstallations(const std::filesystem::path & python_root);
  void Submit(std::uint64_t revision, const std::vector<KittiPoint> & full_scan,
    float threshold, float display_yaw_rad);
  // Immutable snapshot shared with the latest-only queue. Packing and yaw
  // conversion happen on the worker, after superseded requests are discarded.
  void Submit(std::uint64_t revision, std::shared_ptr<const std::vector<KittiPoint>> full_scan,
    float threshold, float display_yaw_rad);
  std::optional<DetectorResult> Poll();
private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
} // namespace lidar_viewer
