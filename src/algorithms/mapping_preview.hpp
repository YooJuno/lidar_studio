#pragma once

#include "lidar_viewer/mapping.hpp"

namespace lidar_viewer::mapping {

// Publishes small immutable snapshots without copying the accumulated output map.
class PreviewPublisher
{
public:
  PreviewPublisher(const std::vector<FrameHandle> & frames, const Options & options,
    Progress & progress, bool foreground = true);
  ~PreviewPublisher();
  void Update(const MethodResult & estimate, std::size_t processed);

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
}  // namespace lidar_viewer::mapping
