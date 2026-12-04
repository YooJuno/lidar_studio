#pragma once

#include "lidar_viewer/data_io.hpp"
#include <optional>

#ifdef LIDAR_VIEWER_HAS_ROSBAG
#include <sensor_msgs/msg/point_cloud2.hpp>
#endif

// Offline storage access only. These functions never create a ROS node,
// participate in DDS discovery, or publish recorded robot commands.
bool IsRos2BagInput(const fs::path & input);
bool RosbagInputAvailable();
// Metadata/summary only: never decode point clouds or index a full MCAP file.
// Missing, incomplete or invalid metadata returns nullopt.
std::optional<std::uint64_t> ReadBagDurationNs(const fs::path & input);
struct BagPointTopic
{
  std::string name, type;
  std::uint64_t count{};
};
std::vector<BagPointTopic> ReadBagPointTopics(const fs::path & input);
std::vector<FrameHandle> ResolveBagFrames(
  const fs::path & input, const std::string & topic = "/b2/points", const std::string & imu_topic = "",
  lidar_viewer::InputLoadState * load = nullptr);
// The first topic supplies the timeline, coordinate frame and IMU alignment.
std::vector<FrameHandle> ResolveBagFusion(const fs::path & input, const std::vector<std::string> & topics,
  const std::string & imu_topic = "", lidar_viewer::InputLoadState * load = nullptr);
FrameData LoadBagFrame(const FrameHandle & handle, bool independent_reader = false,
  bool preserve_source_intensity = false);

#ifdef LIDAR_VIEWER_HAS_ROSBAG
// Decode declared PointField offsets, row padding, and byte order rather than
// reinterpreting storage as an aligned C++ point struct.
FrameData DecodePointCloud2(const sensor_msgs::msg::PointCloud2 & cloud,
  bool preserve_source_intensity = false);
#endif
