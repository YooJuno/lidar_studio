#pragma once

#include "lidar_viewer/imu_alignment.hpp"
#include "lidar_viewer/input_load.hpp"

#include <array>
#include <cstdint>
#include <cstddef>
#include <filesystem>
#include <optional>
#include <memory>
#include <string>
#include <vector>

namespace fs = std::filesystem;

constexpr float kPi = 3.14159265358979323846f;
constexpr int kOusterLegacyChannels = 64;
constexpr int kOusterLegacyBlocksPerPacket = 16;
constexpr int kOusterLegacyColumnsPerFrame = 1024;
constexpr int kOusterLegacyPacketBytes = 12608;
constexpr int kOusterLegacyBlockBytes = 788;
constexpr int kOusterLegacyChannelBytes = 12;
constexpr int kOusterLegacyRecordTypeLidar = 2;
constexpr std::uint32_t kOusterLegacyRecordBytes = 806912;
constexpr std::uint32_t kOusterLegacyValidStatus = 0xFFFFFFFFu;

struct Vec3
{
  float x{0.0f};
  float y{0.0f};
  float z{0.0f};

  Vec3 operator+(const Vec3 & other) const { return {x + other.x, y + other.y, z + other.z}; }
  Vec3 operator-(const Vec3 & other) const { return {x - other.x, y - other.y, z - other.z}; }
  Vec3 operator*(float scalar) const { return {x * scalar, y * scalar, z * scalar}; }
};

struct KittiPoint
{
  float x;
  float y;
  float z;
  float intensity;
};

enum class InputFormat
{
  KittiXyzi,
  OusterLegacyContainer,
  Ros2Bag,
  Numpy,
  Pcd,
  DatasetXyzi,
  NuScenesXyzir,
  LidarPcap,
};

namespace lidar_viewer {struct DatasetSample;struct DatasetAnnotations;struct PcapSource;struct BagScanFusion;}
enum class MotionProfile {None, Mid360Indoor, Mid360Road};
struct FrameHandle
{
  fs::path path;
  InputFormat format{InputFormat::KittiXyzi};
  std::uint64_t payload_offset{0};
  std::uint32_t payload_size{0};
  std::string label;
  std::string bag_topic{};
  std::int64_t bag_timestamp_ns{0};
  std::size_t bag_duplicate_index{0};
  std::shared_ptr<const lidar_viewer::ImuTimeline> imu_timeline{};
  std::shared_ptr<const lidar_viewer::DatasetSample> dataset_sample{};
  // PCAP scans can begin or end within a packet. The source is shared by
  // all handles so a long capture retains only an index in memory.
  std::shared_ptr<const lidar_viewer::PcapSource> pcap_source{};
  std::uint64_t pcap_end_offset{0};
  std::uint8_t pcap_start_block{0}, pcap_end_block{0};
  bool binary_has_source_intensity{true};
  std::shared_ptr<const lidar_viewer::BagScanFusion> bag_fusion{};
  std::optional<std::int64_t> scan_timestamp_ns{};
  MotionProfile motion_profile{MotionProfile::None};
};

namespace lidar_viewer
{
struct BagReadIssue
{
  std::string topic, message;
};
}

struct FrameData
{
  std::vector<KittiPoint> points;
  // Optional sensor metadata, aligned one-to-one with the raw points.
  std::vector<std::uint16_t> point_rings;
  std::vector<std::int64_t> point_times_ns;
  // Display-normalized input retains decoded intensities in point order.
  // A null buffer on display input means there are no source intensities.
  // Copies share this immutable buffer; derived or reordered clouds clear it.
  std::shared_ptr<const std::vector<float>> source_intensities;
  // False when decoding supplied only a synthetic intensity placeholder.
  bool has_source_intensity{true};
  Vec3 center{};
  float radius{30.0f};
  float min_z{0.0f};
  float max_z{0.0f};
  float ground_z{0.0f};
  std::string frame_id;
  std::optional<std::int64_t> timestamp_ns;
  // Valid, nonzero ROS Header scan stamp. Bag playback still uses the receipt time above.
  std::optional<std::int64_t> acquisition_timestamp_ns;
  // Stable fallback clock for live ROS clouds, whose timestamp_ns may be device time.
  std::optional<std::int64_t> receipt_timestamp_ns;
  std::optional<lidar_viewer::FrameImuData> imu;
  std::shared_ptr<const lidar_viewer::DatasetAnnotations> annotations;
  std::vector<lidar_viewer::BagReadIssue> bag_read_issues{};
};

std::vector<FrameHandle> ResolveInputFrames(
  const fs::path & input, const std::string & bag_topic = "/b2/points", const std::string & imu_topic = "",
  lidar_viewer::InputLoadState * load = nullptr);
enum class FrameIntensity {DisplayNormalized, Original};
enum class FrameReadIsolation {Shared, Independent};
FrameData LoadFrame(const FrameHandle & handle, FrameIntensity intensity = FrameIntensity::DisplayNormalized,
  FrameReadIsolation isolation = FrameReadIsolation::Shared);
// Read original points and source metadata for offline processing. Geometry
// summaries (bounds, center, radius and estimated ground Z) are left unset.
FrameData LoadFramePoints(const FrameHandle & handle);
