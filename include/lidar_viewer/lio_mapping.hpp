#pragma once

#include "lidar_viewer/mapping.hpp"

namespace lidar_viewer::mapping {

fs::path FindLioWorker(Method method=Method::Lio);
bool HasKissIcp();
bool HasLioPointTiming(const FrameHandle & frame);

struct LioInput {
  fs::path worker;
  fs::path rko_worker;
  // Replay from the beginning so IMU initialization and estimator state do not
  // depend on which part of the trajectory the user inspects.
  std::vector<fs::path> scan_paths;
  std::size_t before_range{};
};

Result RunComparison(const std::vector<FrameHandle> & frames, std::size_t first_frame,
  const Options & options, const std::vector<Method> & methods, const LioInput & lio, Progress & progress);

}  // namespace lidar_viewer::mapping
