#pragma once

#include "lidar_viewer/data_io.hpp"

#include <unordered_map>

namespace lidar_viewer
{
struct BagTransform
{
  ImuQuaternion rotation;
  ImuVector translation;
  KittiPoint Apply(const KittiPoint & point) const;
};

struct BagAlignedScan
{
  FrameHandle handle;
  BagTransform primary_from_sensor;
};

struct BagScanFusion
{
  std::vector<BagAlignedScan> aligned;
  std::size_t unpaired{}, missing_tf{};
};

// Recorded TF links, with interpolation between timed samples and fixed extrinsics.
class BagTransforms
{
public:
  void Add(std::string parent, std::string child, BagTransform transform,
    std::optional<std::int64_t> timestamp_ns);
  void Sort();
  std::optional<BagTransform> Find(const std::string & source, const std::string & target,
    std::optional<std::int64_t> timestamp_ns) const;
  std::optional<BagTransform> Match(const std::string & source, const std::string & target,
    std::optional<std::int64_t> source_stamp, std::optional<std::int64_t> target_stamp) const;

private:
  struct Sample {std::int64_t time; BagTransform transform;};
  struct Track
  {
    std::string parent;
    bool conflicting{false};
    std::optional<BagTransform> fixed;
    std::vector<Sample> timed;
    std::optional<BagTransform> At(std::optional<std::int64_t> timestamp_ns) const;
  };
  std::unordered_map<std::string, Track> tracks_;
};

// Match each reference scan to the nearest unused secondary within the skew limit.
std::vector<std::optional<std::size_t>> PairBagTimes(const std::vector<std::int64_t> & reference,
  const std::vector<std::int64_t> & extra, std::int64_t maximum_skew_ns);
}  // namespace lidar_viewer
