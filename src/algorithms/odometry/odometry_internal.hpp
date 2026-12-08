#pragma once

#include "lidar_viewer/lio_mapping.hpp"
#include "../mapping_preview.hpp"

#include <Eigen/Geometry>

namespace lidar_viewer::mapping {

std::vector<double> ScanPointTimes(const FrameHandle & frame,const FrameData & scan);
Pose OdometryPose(const Eigen::Vector3d & p,const Eigen::Quaterniond & q);

MethodResult EstimateKissIcp(const std::vector<FrameHandle> & frames,std::size_t first_frame,
  const Options & options,Progress & progress);
MethodResult EstimateLoam(const std::vector<FrameHandle> & frames,std::size_t first_frame,
  const Options & options,Progress & progress);
MethodResult EstimateContinuousIcp(const std::vector<FrameHandle> & frames,std::size_t first_frame,
  const Options & options,Progress & progress);
MethodResult EstimateKinematicIcp(const std::vector<FrameHandle> & frames,std::size_t first_frame,
  const Options & options,const WheelInput & input,Progress & progress);

}  // namespace lidar_viewer::mapping
