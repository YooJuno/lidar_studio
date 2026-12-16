#pragma once
#include "lidar_viewer/display_alignment.hpp"
#include <array>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace lidar_viewer {
// bytes / sha256 describe the original download. Six-column sources are
// normalized to XYZI; xyzi_sha256 verifies that cached representation.
struct ExampleFile {
  const char * name;
  std::uint64_t bytes;
  const char * sha256;
  const char * xyzi_sha256{nullptr};
  const char * archive_name{nullptr};
  const char * download_name{nullptr};
  const char * etag{nullptr}; // Strong publisher identity when no digest is published.
};
enum class ExampleKind {
  Quick,Urban30,Urban60,Velodyne30,Velodyne60,At12830,At12860,OusterOs0,OusterOs1,OusterOs2,
  LcasPeople,BoreasTraffic,BoreasPedestrians,BoreasWinter,UrbanRoadside,HeightFusionIntersection,HeightFusionRoad,Movin,
  GrandTourEth,GrandTourAlbis,GrandTourIndustrial,
  Mid360Driving,Mid360CampusLong,Mid360Dormitory,Mid360Campus,Mid360Office,Mid360Mall,
  Mid360Campus2,Mid360Campus4,Mid360Dormitory2,Mid360Dormitory3,Mid360Dormitory4,Mid360Mall2,
  Mid360Office1,Mid360Office3,Mid360Office4,Mid360Office5,Mid360Office6,Mid360Office7,
  Mid360Office8,Mid360Office9,Mid360Office10,
  IilabsElevator,ElevatorVigsOffice1,ElevatorVigsOffice2
};
inline constexpr auto kMid360ImuFile="livox-imu.tsv";
inline constexpr auto kLivoxTimingExtension=".livox";
inline constexpr auto kExampleLioTranslationFile="imu-from-lidar-translation.txt";
inline constexpr auto kExampleHeightReferenceFile="elevator-height-reference.tsv";
enum class ExamplePreparation { None, GrandTour, LivoxBag, LivoxSqlite, IilabsBag, ElevatorVigs };
struct MovinExampleClip {
  std::uint64_t archive_offset;
  std::uint64_t hdf5_bytes;
  const char * hdf5_sha256;
  std::size_t first_frame;
};
struct ExampleDefinition {
  ExampleKind kind;const char * id;const char * title;const char * source;
  const char * base_url;const ExampleFile * files;std::size_t count;
  const char * sensor;unsigned channels;const char * profile;
  const char * dataset;
  const char * scene;
  const char * license;
  const char * coverage;
  double frame_rate;
  std::size_t scan_count;
  const char * ui_id;
  bool archive{false};
  const ExampleFile * archive_members{nullptr};
  std::size_t archive_member_count{0};
  DisplayAlignment default_alignment{};
  const char * alignment_reference{nullptr};
  bool archive_member_subset{false};
  std::optional<float> default_ground_z{};
  const MovinExampleClip * movin_clip{nullptr};
  ExamplePreparation preparation{ExamplePreparation::None};
  // For Livox bags whose grouped scan count is measured during preparation.
  std::size_t source_point_messages{0};
  std::uint64_t TotalBytes() const;
  bool IsExampleVariant(const ExampleDefinition & other) const {return files==other.files;}
  bool IsPreparedRecording() const {return preparation!=ExamplePreparation::None;}
  bool HasLivoxMotion() const {
    return preparation==ExamplePreparation::LivoxBag || preparation==ExamplePreparation::LivoxSqlite ||
      preparation==ExamplePreparation::IilabsBag || preparation==ExamplePreparation::ElevatorVigs;
  }
};
const std::array<ExampleDefinition,45> & DrivingExamples();
const ExampleDefinition & DrivingExample(ExampleKind kind);
enum class ExampleImuAvailability { NotIncluded, RawPcapOnly, Playback };
struct ExampleRecordingInfo {
  const char * location;
  const char * description;
  const char * source_url;
  const char * included_data;
  ExampleImuAvailability imu{ExampleImuAvailability::NotIncluded};
};
const ExampleRecordingInfo & ExampleRecordingDetails(ExampleKind kind);
const ExampleDefinition * FindExampleProfile(std::string_view profile);
const std::array<ExampleFile,6> & DrivingExampleFiles();
std::filesystem::path DrivingExampleDirectory(ExampleKind kind=ExampleKind::Quick);
bool IsDrivingExample(const std::filesystem::path & path);
bool IsIncompleteExample(const std::filesystem::path & path);
const ExampleDefinition * FindExampleAtPath(const std::filesystem::path & path);
// The frame list of an installed portable recording, in acquisition order.
std::vector<std::filesystem::path> PreparedExampleScans(const ExampleDefinition & example,
  const std::filesystem::path & directory);
std::shared_ptr<const ImuTimeline> PreparedExampleImu(const ExampleDefinition & example,
  const std::filesystem::path & directory, const std::function<bool()> & keep_running);
struct ExampleCacheInfo {
  std::size_t files{0};
  std::uint64_t bytes{0};
  bool present{false},scans_ready{false},point_timing_ready{false};
  std::size_t prepared_scan_count{0};
};
// Metadata only; full SHA-256 verification is performed before opening.
ExampleCacheInfo InspectExampleCache(ExampleKind kind);
// Deletes only this app-owned cache selection. Does not follow directory symlinks.
void DeleteExampleCache(ExampleKind kind);
enum class ExampleStage {Idle,Checking,Downloading,Preparing,Ready,Canceled,Failed};
struct ExampleProgress {
  ExampleStage stage{ExampleStage::Idle};
  std::uint64_t bytes{0},total_bytes{0};
  std::size_t files{0},cached{0},total_files{0};
  double eta_seconds{-1};
  std::string filename,error;
  bool Active() const {
    return stage==ExampleStage::Checking || stage==ExampleStage::Downloading || stage==ExampleStage::Preparing;
  }
};
// Optional transport also permits deterministic cache/cancellation tests without a network.
using ExampleTransfer=std::function<void(const ExampleFile &,const std::filesystem::path &,
  const std::function<bool(std::uint64_t)> &)>;
class ExampleDataset {
public:
  explicit ExampleDataset(std::filesystem::path directory=DrivingExampleDirectory(),ExampleTransfer transfer={});
  explicit ExampleDataset(ExampleKind kind,std::filesystem::path directory={},ExampleTransfer transfer={});
  ~ExampleDataset();
  ExampleDataset(const ExampleDataset &)=delete;
  ExampleDataset & operator=(const ExampleDataset &)=delete;
  bool Start(bool prepare_point_timing=false);
  void Cancel();
  ExampleProgress Progress() const;
  std::filesystem::path Directory() const;
  const ExampleDefinition & Definition() const;
private:
  struct Impl;std::unique_ptr<Impl> impl_;
};
} // namespace lidar_viewer
