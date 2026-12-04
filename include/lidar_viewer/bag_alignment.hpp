#pragma once

#include "lidar_viewer/data_io.hpp"

#include <unordered_map>

namespace lidar_viewer
{
constexpr std::uint64_t TimestampDistanceNs(std::int64_t a, std::int64_t b)
{
  return a >= b ? std::uint64_t(a)-std::uint64_t(b) : std::uint64_t(b)-std::uint64_t(a);
}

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
  enum class Reason {NoPairedScan, MissingTf};
  struct UnavailableScan
  {
    std::size_t topic_index;
    Reason reason;
  };

  // Share topic names across all frames in this recording.
  std::shared_ptr<const std::vector<std::string>> topics;
  std::vector<BagAlignedScan> aligned;
  std::vector<UnavailableScan> unavailable;
};

// Recorded TF links, with interpolation between timed samples and fixed extrinsics.
class BagTransforms
{
public:
  void Add(std::string parent, std::string child, BagTransform transform,
    std::optional<std::int64_t> timestamp_ns);
  void Sort();
  bool HasTimedTransforms() const;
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
