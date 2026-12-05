#include <GL/glew.h>
#include <GLFW/glfw3.h>
#include <imgui.h>
#include <imgui_impl_glfw.h>
#include <imgui_impl_opengl3.h>

#include "lidar_viewer/data_io.hpp"
#include "lidar_viewer/bag_io.hpp"
#include "lidar_viewer/bag_alignment.hpp"
#include "lidar_viewer/bag_catalog.hpp"
#include "lidar_viewer/config.hpp"
#include "lidar_viewer/algorithms/pipeline.hpp"
#include "lidar_viewer/algorithms/ground_removal.hpp"
#include "lidar_viewer/app.hpp"
#include "lidar_viewer/app_info.hpp"
#include "lidar_viewer/about_ui.hpp"
#include "lidar_viewer/ui_layout.hpp"
#include "lidar_viewer/settings_io.hpp"
#include "lidar_viewer/camera_2d.hpp"
#include "lidar_viewer/panorama.hpp"
#include "lidar_viewer/roi.hpp"
#include "lidar_viewer/processing_average.hpp"
#include "lidar_viewer/example_dataset.hpp"
#include "lidar_viewer/roi_editor.hpp"
#include "lidar_viewer/roi_export.hpp"
#include "lidar_viewer/display_alignment.hpp"
#include "lidar_viewer/ui_icons.hpp"
#include "lidar_viewer/ui_theme.hpp"
#include "lidar_viewer/app_icon.hpp"
#include "lidar_viewer/file_dialog.hpp"
#include "lidar_viewer/live_io.hpp"
#include "lidar_viewer/pcap_io.hpp"
#include "lidar_viewer/learned_detector.hpp"
#include "lidar_viewer/terraseg.hpp"
#include "lidar_viewer/detector_setup.hpp"
#include "lidar_viewer/object_tracker.hpp"
#include "lidar_viewer/platform.hpp"
#include "lidar_viewer/background_worker.hpp"
#include "lidar_viewer/dataset.hpp"
#include "lidar_viewer/dataset_curation.hpp"
#include "lidar_viewer/training_ui.hpp"
#include "lidar_viewer/benchmark_ui.hpp"
#include "lidar_viewer/mapping_ui.hpp"
#include "render/panorama_render_cache.hpp"
#include "camera.hpp"
#include "frame_processing.hpp"
#include "render/gl_programs.hpp"
#include "render/panorama_palette.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <deque>
#include <filesystem>
#include <fstream>
#include <future>
#include <iomanip>
#include <iostream>
#include <limits>
#include <locale>
#include <sstream>
#include <optional>
#include <stdexcept>
#include <string>
#include <system_error>
#include <thread>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace
{
namespace ui=lidar_viewer::ui;
namespace frames = lidar_viewer::frame_processing;
using lidar_viewer::rendering::kPanoramaRangeColors;
using lidar_viewer::viewer::CameraState;
using lidar_viewer::viewer::Cross;
using lidar_viewer::viewer::LookAt;
using lidar_viewer::viewer::Mat4;
using lidar_viewer::viewer::Multiply;
using lidar_viewer::viewer::Normalize;
using lidar_viewer::viewer::Orthographic;
using lidar_viewer::viewer::Perspective;
constexpr int kWindowWidth = 1600;
constexpr int kWindowHeight = 960;
constexpr float kOrbitSensitivity = 0.0045f;
constexpr float kPanBaseScale = 0.002f;
constexpr const char * kSettingsFileName = "lidar_viewer_settings.cfg";
constexpr const char * kProfilesDir = "config/profiles";
constexpr const char * kAlgorithmsConfigPath = "config/algorithms.yaml";
constexpr const char * kDefaultInputPath = "dataset/gangnam/2019_10_04_12_28_25.bin";
constexpr std::array<const char *, 8> kObjectModels{"tiny", nullptr, nullptr, "short_range", "base", "transfusion", "sigma", "short_range_v4"};
constexpr std::array<const char *, kObjectModels.size()> kObjectMethodLabels{
  "CenterPoint tiny (fast)", "Euclidean 3D (clusters)", "Projected XY (clusters)", "AWML ShortRange (quality)",
  "CenterPoint base", "TransFusion LiDAR", "CenterPoint Sigma", "Autoware ShortRange v4.1"};

int ObjectMethodForModel(const std::string & model)
{
  for (std::size_t i=0; i<kObjectModels.size(); ++i) {
    if (kObjectModels[i] && model==kObjectModels[i]) return static_cast<int>(i);
  }
  return 0;
}

float DetectorPresetScore(std::string_view model)
{
  if (model=="tiny" || model=="sigma" || model=="short_range_v4") return .35f;
  if (model=="transfusion") return .25f;
  return .5f;
}
using LidarModel = lidar_viewer::DirectLidarModel;
constexpr std::pair<LidarModel, const char *> kDirectModels[] = {
  {LidarModel::Auto, "auto"},
  {LidarModel::HesaiXt32, "xt32"},
  {LidarModel::HesaiXt16, "xt16"},
  {LidarModel::HesaiXt32M2X, "xt32m2x"},
  {LidarModel::HesaiAt128, "at128"},
  {LidarModel::VelodyneVlp16, "vlp16"},
  {LidarModel::VelodynePuckHiRes, "puck-hi-res"},
  {LidarModel::VelodyneHdl32e, "hdl32e"},
  {LidarModel::VelodyneVlp32c, "vlp32c"},
  {LidarModel::LivoxMid360, "mid360"},
  {LidarModel::OusterOs, "ouster-os"},
  {LidarModel::RobosenseM1, "rs-m1"},
  {LidarModel::RobosenseM2, "rs-m2"},
  {LidarModel::RobosenseM3, "rs-m3"},
};

bool IsPcapCapture(const fs::path & path) {return !lidar_viewer::FindLidarPcap(path).empty();}

struct Color
{
  float r;
  float g;
  float b;
  float a;
};


struct GridRenderer
{
  GLuint program{0};
  GLuint vao{0};
  GLuint vbo{0};
  GLint mvp_loc{-1};
  GLint color_loc{-1};
  std::vector<Vec3> vertices;
  bool dirty{true};
};

struct ClusterBoxRenderer
{
  GLuint vao{0};
  GLuint fill_vbo{0};
  GLuint line_vbo{0};
  struct Batch
  {
    Color fill_color{};
    Color line_color{};
    std::vector<Vec3> fill_vertices;
    std::vector<Vec3> line_vertices;
    std::size_t fill_first{0},line_first{0};
  };
  std::vector<Batch> batches;
  bool dirty{true};
};

struct GridSettings
{
  bool enabled{true};
  float spacing{5.0f};
  float thickness{1.0f};
  int count{20};
};

using CalibrationSettings=lidar_viewer::DisplayAlignment;

std::string FileDisplayName(const fs::path & path)
{
  return path.has_filename() ? path.filename().u8string() : path.u8string();
}

struct GeometryWork
{
  FrameData base_frame;
  frames::GeometryResult result;
  lidar_viewer::RoiSettings applied_exclusions;
};

const FrameData & FrameOrEmpty(const std::shared_ptr<const FrameData> & frame)
{
  static const FrameData empty;
  return frame ? *frame : empty;
}

enum class StudioPage {Scans, Mapping, Samples, Training};

struct ViewerState
{
  enum class GroundView {All, Ground, Obstacles};
  struct ObjectSettings
  {
    lidar_viewer::algorithms::DetectionParams detection;
    lidar_viewer::algorithms::ClusteringParams clustering;
    lidar_viewer::TrackingParams tracking;
    int method;
  };
  struct BagLoadResult
  {
    std::vector<BagPointTopic> topic_options;
    std::vector<FrameHandle> frames;
    FrameData first_frame;
    std::unique_ptr<ViewerState> prepared;
    float ground_offset{0};
  };
  struct BagTopicChoice
  {
    fs::path path;
    std::vector<BagPointTopic> topics;
    std::vector<bool> selected;
    std::size_t reference{};
    bool autoplay{false};
  };
  struct FolderScanResult
  {
    fs::path folder;
    std::vector<BagSource> sources;
  };
  struct DetectorSubmission
  {
    std::uint64_t revision;
    double started_at;
  };
  struct PendingDetectionFrame
  {
    GeometryWork geometry;
    DetectorSubmission submission;
  };

  struct FileGroup
  {
    fs::path path;
    std::string display_name;
    std::size_t first_index{0};
    std::size_t last_index{0};
  };

  std::vector<FrameHandle> frames;
  std::vector<FileGroup> file_groups;
  std::size_t input_revision{};
  std::vector<BagSource> bag_sources;
  struct BagSourceInfo {fs::path path;std::optional<std::uint64_t> duration;bool read_duration,available;};
  using BagDurations=std::vector<BagSourceInfo>;
  std::unordered_set<fs::path> unavailable_sources;
  std::vector<fs::path> hidden_sources;
  fs::path hidden_sources_config;
  bool check_source_availability{false};
  std::unordered_map<fs::path,std::string> bag_durations;
  std::unique_ptr<lidar_viewer::BackgroundWorker> duration_worker;
  std::future<BagDurations> duration_future;
  std::shared_ptr<std::atomic_bool> duration_cancel;
  std::optional<std::size_t> current_bag_source;
  fs::path loaded_source_path;
  std::optional<std::size_t> loading_bag_source;
  std::shared_ptr<lidar_viewer::InputLoadState> input_load;
  bool input_load_autoplay{false};
  bool input_load_previous_playing{false};
  std::future<BagLoadResult> bag_load_future;
  std::optional<BagTopicChoice> bag_topic_choice;
  ~ViewerState() {
    if (input_load) input_load->Cancel();
    if (geometry_worker && terraseg) terraseg->Cancel();
    if (duration_cancel) duration_cancel->store(true);
    if (export_progress) export_progress->cancel.store(true);
  }
  lidar_viewer::FileDialog bag_picker;
  lidar_viewer::LiveSession live;
  lidar_viewer::LiveStats live_stats;
  bool live_mode{false}, live_paused{false}, live_has_frame{false}, open_live_dialog{false};
  bool live_select_ros{false}, live_using_ros{false};
  std::string live_source, live_route;
  fs::path live_saved_pcap;
  LidarModel live_sensor_model{LidarModel::Auto};
  int live_udp_port{0};
  int live_auxiliary_port{0};
  std::uint64_t live_display_sequence{0};
  std::array<char, 256> live_points_topic{}, live_imu_topic{};
  std::array<char, 64> live_sensor_ipv4{}, live_multicast_ipv4{};
  std::array<char, 2048> live_calibration{};
  lidar_viewer::FileDialog live_calibration_picker;
  std::array<char, 2048> live_record_folder{};
  std::string bag_topic;
  std::string bag_imu_topic;
  bool imu_level_enabled{false};
  bool imu_level_cli_override{false};
  lidar_viewer::ImuMountSettings imu_mount;
  lidar_viewer::ImuLevelingResult imu_level_result;
  std::optional<float> bag_sensor_height_override;
  std::string bag_date_filter;
  std::array<char, 128> bag_search{};
  std::vector<fs::path> data_folders;
  fs::path data_folders_config;
  bool open_folder_picker{false};
  fs::path browsing_folder;
  std::array<char, 4096> folder_path_input{};
  std::vector<fs::path> folder_children;
  std::string folder_error;
  std::future<FolderScanResult> folder_scan_future;
  bool opening_input_folder{false};
  std::size_t current_index{0};
  std::size_t current_file_group{0};
  FrameData base_frame;
  std::shared_ptr<const FrameData> display_frame, processed_frame;
  const FrameData & DisplayedFrame() const {return FrameOrEmpty(display_frame);}
  const FrameData & ProcessedFrame() const {return FrameOrEmpty(processed_frame);}
  std::size_t processed_obstacles{0};
  double processing_ms{0}, roi_ms{0};
  std::optional<double> ground_stage_ms,clustering_stage_ms;
  lidar_viewer::ProcessingAverage ground_average,object_average,clustering_average;
  double status_ground_average_ms{-1},status_object_average_ms{-1};
  double status_sample_time{0},status_processing_ms{0},status_roi_ms{0},status_fps{0};
  std::size_t status_points{0};
  std::uint64_t status_live_display{0},status_live_received{0};
  std::size_t status_ground{0};
  std::optional<double> pending_read_started;
  std::uint64_t ground_passes{0};
  bool alignment_initialized{false};
  float global_ground_offset{0.0f};
  CameraState camera;
  GLuint vao{0};
  GLuint vbo{0},label_vbo{0};
  std::uint64_t point_upload_revision{0};
  bool frame_dirty{false};
  bool fit_view_requested{false};
  int color_mode{0};
  bool is_playing{false};
  bool loop_playback{true};
  bool timeline_dragging{false};
  int seek_draft{0};
  float ui_scale{1.0f};
  float inspector_width{320.f};
  bool inspector_resizing{false};
  bool app_settings_loaded{false}, open_app_settings{false};
  bool app_settings_dirty{false};
  bool open_about{false};
  std::string app_settings_error;
  float font_raster_scale{1.0f};
  float height_color_min{-1.0f};
  float height_color_max{4.0f};
  lidar_viewer::UiLayout ui_layout;
  std::unique_ptr<lidar_viewer::ExampleDataset> example_dataset;
  bool example_pending{false},open_data_panel{false},open_data_examples{false};
  float open_data_anchor_x{0.f};
  lidar_viewer::ExampleKind example_kind{lidar_viewer::ExampleKind::Velodyne30};
  std::optional<lidar_viewer::ExampleKind> example_info_kind;
  struct ExampleCacheResult {lidar_viewer::ExampleKind kind;lidar_viewer::ExampleCacheInfo info;};
  std::unique_ptr<lidar_viewer::BackgroundWorker> example_cache_worker;
  std::future<ExampleCacheResult> example_cache_future;
  std::optional<lidar_viewer::ExampleKind> example_cache_kind;
  lidar_viewer::ExampleCacheInfo example_cache_info;
  bool example_removing{false};
  std::string ui_error;
  std::string frame_load_error;
  bool ground_removal_enabled{false};
  lidar_viewer::ObstacleHeightFilter obstacle_height;
  GroundView ground_view{GroundView::All};
  std::size_t ground_removed_count{0}, visible_obstacles{0};
  double playback_fps{8.0};
  std::optional<double> input_fps_estimate;
  double current_playback_fps{0.0};
  double current_view_fps{0.0};
  double fps_measurement_started_at{0.0};
  int fps_measurement_frames{0};
  double playback_measurement_started_at{0.0};
  int playback_measurement_advances{0};
  double last_frame_advance_time{0.0};
  std::string transient_status;
  double transient_status_until{0.0};
  std::uint64_t ground_sequence{static_cast<std::uint64_t>(std::chrono::steady_clock::now().time_since_epoch().count())};
  GridRenderer grid;
  ClusterBoxRenderer cluster_boxes;
  lidar_viewer::RoiSettings roi;
  // Persist existing roi_* boxes as ground exclusions. Display cropping owns
  // an independent collection and never changes an algorithm's input.
  lidar_viewer::RoiSettings display_roi, saved_display_roi;
  enum class RoiPurpose {Display, Ground};
  RoiPurpose roi_purpose{RoiPurpose::Ground};
  std::size_t selected_display_roi{0};
  lidar_viewer::RoiHistory display_roi_history;
  bool display_roi_pending{false};
  bool open_roi_export{false};
  bool roi_rename_requested{false};
  std::array<char,128> roi_rename_name{};
  lidar_viewer::FileDialog dataset_picker;
  bool review_window{false};
  std::unique_ptr<ViewerState> point_review;
  ViewerState * studio_parent{nullptr};
  StudioPage page{StudioPage::Scans};
  fs::path pending_sample_folder;
  bool use_reviewed_dataset{false};
  bool dataset_tab_requested{false};
  bool open_dataset_review{false},close_dataset_review{false},dataset_show_labels{true},dataset_show_boxes{true};
  std::array<char,4096> dataset_review_path{};fs::path dataset_opened_root;
  struct DatasetEdit {FrameHandle frame;std::size_t index{};lidar_viewer::DatasetTrashEntry trash;bool undo{false};};
  std::future<DatasetEdit> dataset_edit_future;
  std::deque<DatasetEdit> dataset_undo;
  std::optional<fs::path> dataset_delete_requested;
  bool dataset_restore_requested{false};
  bool dataset_fit_pending{true};
  std::optional<std::size_t> dataset_list_index;
  std::unique_ptr<lidar_viewer::TrainingWorkspace> training_workspace;
  std::unique_ptr<lidar_viewer::BenchmarkWorkspace> benchmark_workspace;
  std::unique_ptr<lidar_viewer::MappingWorkspace> mapping_workspace;
  bool open_benchmark{false};
  bool export_folder_loaded{false};
  bool export_aligned{false};
  int export_scope{0},export_first{1},export_last{1},export_stride{1};
  std::array<char,4096> export_directory{};
  std::array<char,128> export_class_name{};
  bool export_roi_name_labels{true};
  lidar_viewer::FileDialog export_picker;
  std::unique_ptr<lidar_viewer::BackgroundWorker> export_worker;
  std::future<lidar_viewer::RoiExportResult> export_future;
  std::shared_ptr<lidar_viewer::RoiExportProgress> export_progress;
  std::size_t export_total{0};
  std::size_t export_region_count{0};
  double export_started_at{0};
  std::string export_error,export_message;
  fs::path export_destination;
  bool export_samples_ready{false};
  lidar_viewer::RoiSettings saved_roi;
  lidar_viewer::RoiSettings analysis_roi;
  lidar_viewer::RoiSettings applied_exclusions;
  bool apply_exclusions_requested{false}, applying_exclusions{false};
  std::size_t exclusion_removed_count{0};
  lidar_viewer::RoiHistory roi_history;
  enum class RoiTool {Navigate, Draw, Move};
  RoiTool roi_tool{RoiTool::Navigate};
  bool roi_tab_requested{false}, roi_tab_active{false}, roi_pending{false}, roi_numeric_edit{false};
  bool roi_reveal_selection{true}, save_requested{false};
  bool roi_details_requested{false};
  float roi_list_height{0};
  float roi_new_z{0}, roi_new_height{1};
  struct RoiGesture {
    bool active{false};
    enum class Kind {Move, Resize, Rotate} kind{Kind::Move};
    int handle_x{0}, handle_y{0};
    bool resume_playback{false}, resume_live{false};
    Vec3 start{};
    lidar_viewer::RoiSettings before;
    lidar_viewer::RoiBox original;
  } roi_gesture;
  std::size_t selected_roi{0};
  lidar_viewer::RoiCoordinateFrame roi_frame;
  struct RoiRenderer {
    GLuint vao{0}, vbo{0};
    std::vector<Vec3> vertices;
    bool dirty{true};
  } roi_renderer;
  GLuint axes_vao{0}, axes_vbo{0};
  float axes_length{-1};
  GridSettings grid_settings;
  CalibrationSettings calibration;
  lidar_viewer::algorithms::PipelineConfig algorithm_config;
  std::vector<lidar_viewer::algorithms::Cluster> clusters;
  std::vector<lidar_viewer::algorithms::Detection> detections;
  std::unique_ptr<lidar_viewer::LearnedDetector> detector;
  std::shared_ptr<lidar_viewer::TerraSeg> terraseg;
  std::unique_ptr<lidar_viewer::DetectorSetup> detector_setup;
  lidar_viewer::DetectorSetupProgress detector_setup_progress;
  std::string detector_setup_model;
  std::map<std::string_view,lidar_viewer::DetectorModelInstallation> detector_model_installations;
  lidar_viewer::DetectorSetupStage detector_installations_stage{lidar_viewer::DetectorSetupStage::Idle};
  int detector_remove_method{0};
  std::shared_ptr<const std::vector<KittiPoint>> detector_input;
  std::vector<lidar_viewer::algorithms::Detection> full_detections;
  lidar_viewer::TrackingParams tracking_params;
  struct TrackingClock {
    std::uint64_t sequence;
    std::int64_t recording_ns, tracking_ns;
    std::optional<std::int64_t> acquisition_ns;
    double scan_period_ns{0};
    unsigned period_samples{0};
  };
  std::optional<TrackingClock> tracking_clock;
  std::unique_ptr<lidar_viewer::ObjectTracker> tracker;
  std::vector<lidar_viewer::ObjectTrack> visible_tracks;
  std::uint64_t tracking_session{1},tracking_revision{0},tracking_alignment{0};
  std::uint64_t detector_alignment{0};
  std::string tracking_model,tracking_frame_id,tracking_source;
  std::string tracking_error;
  std::uint64_t detector_revision{1}, next_detector_revision{2}, detector_submitted{0}, detector_completed{0};
  float detector_yaw{0}, detector_latency_ms{0};
  double runtime_sample_time{0};
  float runtime_latency_ms{0};
  std::size_t runtime_shown{0},runtime_candidates{0};
  std::uint64_t runtime_session{0};
  bool runtime_sample_valid{false};
  std::string runtime_detail;
  double detector_submitted_at{0};
  std::string detector_detail, detector_error, detector_active_model;
  bool detector_model_loaded{false};
  bool detector_retry{false}, detector_cli_override{false};
  int object_method{3}; // Last selected method while object analysis is disabled.
  std::optional<ObjectSettings> session_object_settings;
  std::string dataset_profile{"default"};
  std::unordered_map<std::size_t, FrameData> frame_cache;
  std::deque<std::size_t> frame_cache_order;
  std::unique_ptr<lidar_viewer::BackgroundWorker> frame_reader;
  std::future<FrameData> prefetch_future;
  std::optional<std::size_t> requested_frame;
  std::optional<std::size_t> manual_frame_target;
  std::optional<std::size_t> prefetched_index;
  std::unique_ptr<lidar_viewer::BackgroundWorker> geometry_worker;
  std::future<GeometryWork> geometry_future;
  std::optional<PendingDetectionFrame> pending_detection_frame;
  bool async_geometry{false}, geometry_updates_detector{true}, geometry_roi_only{false};
  std::optional<std::size_t> geometry_index;
  std::optional<std::uint64_t> geometry_live_sequence;
  std::uint64_t geometry_config{0}, submitted_geometry_config{0};
  std::uint64_t geometry_ground_config{0}, geometry_input_config{0};
  std::uint64_t submitted_ground_config{0}, submitted_input_config{0};
};

void RememberObjectSettings(ViewerState & state)
{
  if (state.review_window || state.dataset_profile=="dataset" || state.base_frame.annotations) return;
  state.session_object_settings=ViewerState::ObjectSettings{state.algorithm_config.detection,
    state.algorithm_config.clustering,state.tracking_params,state.object_method};
}

void ApplyObjectSettings(ViewerState & state, const std::optional<ViewerState::ObjectSettings> & settings)
{
  if (!settings || state.review_window || state.dataset_profile=="dataset") return;
  state.algorithm_config.detection=settings->detection;
  state.algorithm_config.clustering=settings->clustering;
  state.tracking_params=settings->tracking;
  state.object_method=settings->method;
  // Obstacle clustering consumes the ground segmentation output.
  if (settings->clustering.enabled) state.ground_removal_enabled=true;
}

bool GeometryPending(const ViewerState & state)
{
  return state.geometry_future.valid() || state.pending_detection_frame.has_value();
}

bool UsesTerraSeg(const ViewerState & state)
{
  return state.ground_removal_enabled && state.algorithm_config.ground_removal.mode=="terraseg";
}

lidar_viewer::TerraSeg & EnsureTerraSeg(ViewerState & state)
{
  if (!state.terraseg)
    state.terraseg=std::make_shared<lidar_viewer::TerraSeg>(lidar_viewer::ProjectResourcePath("python"));
  return *state.terraseg;
}

void ReleaseTerraSeg(ViewerState & state)
{
  if (state.terraseg) state.terraseg->Cancel();
  state.terraseg.reset();
}

const lidar_viewer::RoiSettings & EditedRoi(const ViewerState & state)
{
  return state.roi_purpose==ViewerState::RoiPurpose::Display ? state.display_roi : state.roi;
}
lidar_viewer::RoiSettings & EditedRoi(ViewerState & state)
{
  return state.roi_purpose==ViewerState::RoiPurpose::Display ? state.display_roi : state.roi;
}
std::size_t SelectedRoi(const ViewerState & state)
{
  return state.roi_purpose==ViewerState::RoiPurpose::Display ? state.selected_display_roi : state.selected_roi;
}
std::size_t & SelectedRoi(ViewerState & state)
{
  return state.roi_purpose==ViewerState::RoiPurpose::Display ? state.selected_display_roi : state.selected_roi;
}
lidar_viewer::RoiHistory & EditedRoiHistory(ViewerState & state)
{
  return state.roi_purpose==ViewerState::RoiPurpose::Display ? state.display_roi_history : state.roi_history;
}
void MarkRoiPending(ViewerState & state)
{
  state.roi_pending=true;
  if (state.roi_purpose==ViewerState::RoiPurpose::Display) state.display_roi_pending=true;
}

void SetTransientStatus(ViewerState & state, const std::string & message);
void StartRoiExport(ViewerState & state,bool current_frame_only=false);
void UpdateDatasetEdits(ViewerState & state);

struct VisiblePointRange {std::size_t first{0}, count{0};};

VisiblePointRange VisiblePoints(const ViewerState & state)
{
  const auto total=state.DisplayedFrame().points.size(),ground=std::min(total,state.ground_removed_count);
  switch (state.ground_view) {
    case ViewerState::GroundView::Ground:return {total-ground,ground};
    case ViewerState::GroundView::Obstacles:return {0,std::min(total-ground,state.visible_obstacles)};
    case ViewerState::GroundView::All:return {0,total};
  }
  return {0,total};
}

const char * GroundViewKey(ViewerState::GroundView mode)
{
  return mode==ViewerState::GroundView::Ground ? "ground" :
    mode==ViewerState::GroundView::Obstacles ? "obstacles" : "all";
}

void ResetCameraToFrame(ViewerState & state)
{
  lidar_viewer::viewer::ResetCameraToFrame(state.camera, state.DisplayedFrame(), state.base_frame, state.global_ground_offset);
}

void FitDatasetSample(ViewerState & state)
{
  if(state.camera.projection_mode==CameraState::ProjectionMode::Panorama) {ResetCameraToFrame(state);return;}
  const auto center = state.DisplayedFrame().center;
  state.camera.target=center;
  float radius=state.base_frame.radius;
  if(const auto labels=state.base_frame.annotations) for(const auto & object:labels->boxes) {
    lidar_viewer::RoiBox box{object.class_name,true,object.center,object.size,object.yaw_deg};
    for(const auto corner:lidar_viewer::RoiCorners(box)) {const auto d=corner-center;radius=std::max(radius,std::sqrt(d.x*d.x+d.y*d.y+d.z*d.z));}
  }
  state.camera.distance=state.camera.projection_mode==CameraState::ProjectionMode::View2D ?
    lidar_viewer::TopViewHalfHeight(std::max(.1f,radius*1.15f)) : std::max(1.f,radius*2.8f);
  StoreCurrentProjectionView(state.camera);
}

void TraceReviewCamera(const ViewerState & state)
{
  if(!std::getenv("LIDAR_VIEWER_CAMERA_TRACE") || !state.review_window) return;
  const auto & c=state.camera;
  const std::array<double,8> current{{static_cast<double>(state.current_index),c.target.x,c.target.y,c.target.z,c.yaw,c.pitch,c.distance,static_cast<double>(c.projection_mode==CameraState::ProjectionMode::View2D)}};
  static std::optional<std::array<double,8>> previous;
  if(previous==current) return;
  previous=current;std::cout<<"Review camera";for(const auto value:current) std::cout<<' '<<value;std::cout<<std::endl;
}

void SetProjectionMode(ViewerState & state, CameraState::ProjectionMode mode)
{
  lidar_viewer::viewer::SetProjectionMode(state.camera, mode, state.DisplayedFrame(), state.base_frame, state.global_ground_offset);
}

void UploadFrame(ViewerState & state)
{
  const auto & frame = state.DisplayedFrame();
  glBindVertexArray(state.vao);
  glBindBuffer(GL_ARRAY_BUFFER, state.vbo);
  glBufferData(
    GL_ARRAY_BUFFER,
    static_cast<GLsizeiptr>(frame.points.size() * sizeof(KittiPoint)),
    frame.points.data(),
    GL_STATIC_DRAW);
  const auto labels=frame.annotations;
  if(labels && labels->point_labels.size()==frame.points.size() && !labels->point_labels.empty()) {
    glBindBuffer(GL_ARRAY_BUFFER,state.label_vbo);
    glBufferData(GL_ARRAY_BUFFER,static_cast<GLsizeiptr>(labels->point_labels.size()*sizeof(std::int32_t)),labels->point_labels.data(),GL_STATIC_DRAW);
    glEnableVertexAttribArray(2);glVertexAttribIPointer(2,1,GL_INT,sizeof(std::int32_t),nullptr);
  } else {glDisableVertexAttribArray(2);glVertexAttribI1i(2,-1);}
  ++state.point_upload_revision;
}

void AppendBoxLine(std::vector<Vec3> & vertices, const Vec3 & a, const Vec3 & b)
{
  vertices.push_back(a);
  vertices.push_back(b);
}

void AppendBoxFace(
  std::vector<Vec3> & vertices,
  const Vec3 & a,
  const Vec3 & b,
  const Vec3 & c,
  const Vec3 & d)
{
  vertices.push_back(a);
  vertices.push_back(b);
  vertices.push_back(c);
  vertices.push_back(a);
  vertices.push_back(c);
  vertices.push_back(d);
}

std::array<Vec3, 8> ObjectBoxCorners(const lidar_viewer::algorithms::BoundingBox3D & bounds,
  const lidar_viewer::algorithms::OrientedBox3D & oriented)
{
  const auto corner=[&](float x,float y,float z) {
    return oriented.valid ? oriented.center+oriented.axis_x*(x*oriented.half_length)+oriented.axis_y*(y*oriented.half_width)+
      Vec3{0,0,(z<0 ? oriented.min_z : oriented.max_z)-oriented.center.z} :
      Vec3{x<0 ? bounds.min.x : bounds.max.x,y<0 ? bounds.min.y : bounds.max.y,z<0 ? bounds.min.z : bounds.max.z};
  };
  return {corner(-1,-1,-1), corner(1,-1,-1), corner(-1,1,-1), corner(1,1,-1),
    corner(-1,-1,1), corner(1,-1,1), corner(-1,1,1), corner(1,1,1)};
}

void AppendClusterBox(
  const lidar_viewer::algorithms::BoundingBox3D & bounds,
  std::vector<Vec3> & fill_vertices,
  std::vector<Vec3> & line_vertices,
  const lidar_viewer::algorithms::OrientedBox3D & oriented = {})
{
  const auto [p000,p100,p010,p110,p001,p101,p011,p111] = ObjectBoxCorners(bounds,oriented);

  AppendBoxFace(fill_vertices, p000, p100, p110, p010);
  AppendBoxFace(fill_vertices, p001, p011, p111, p101);
  AppendBoxFace(fill_vertices, p000, p001, p101, p100);
  AppendBoxFace(fill_vertices, p100, p101, p111, p110);
  AppendBoxFace(fill_vertices, p110, p111, p011, p010);
  AppendBoxFace(fill_vertices, p010, p011, p001, p000);

  AppendBoxLine(line_vertices, p000, p100);
  AppendBoxLine(line_vertices, p100, p110);
  AppendBoxLine(line_vertices, p110, p010);
  AppendBoxLine(line_vertices, p010, p000);
  AppendBoxLine(line_vertices, p001, p101);
  AppendBoxLine(line_vertices, p101, p111);
  AppendBoxLine(line_vertices, p111, p011);
  AppendBoxLine(line_vertices, p011, p001);
  AppendBoxLine(line_vertices, p000, p001);
  AppendBoxLine(line_vertices, p100, p101);
  AppendBoxLine(line_vertices, p110, p111);
  AppendBoxLine(line_vertices, p010, p011);
}

std::pair<Color, Color> DetectionClassColors(int class_id)
{
  if(ui::IsLight()) {
    switch(class_id) {
      case lidar_viewer::algorithms::DetectionClassCar:
        return {{.04f,.38f,.62f,.08f},{.02f,.35f,.55f,1}};
      case lidar_viewer::algorithms::DetectionClassBus:
        return {{.64f,.36f,.04f,.08f},{.55f,.29f,.03f,1}};
      case lidar_viewer::algorithms::DetectionClassTruck:
        return {{.76f,.23f,.14f,.08f},{.68f,.16f,.09f,1}};
      case lidar_viewer::algorithms::DetectionClassPerson:
        return {{.06f,.48f,.23f,.08f},{.04f,.39f,.17f,1}};
      case lidar_viewer::algorithms::DetectionClassCyclist:
        return {{.58f,.45f,.03f,.08f},{.46f,.34f,.01f,1}};
      case lidar_viewer::algorithms::DetectionClassTree:
        return {{.08f,.42f,.14f,.08f},{.05f,.34f,.10f,1}};
      default:return {{.59f,.20f,.55f,.08f},{.51f,.12f,.47f,1}};
    }
  }
  switch (class_id) {
    case lidar_viewer::algorithms::DetectionClassCar:
      return {{0.12f, 0.72f, 1.00f, 0.14f}, {0.12f, 0.84f, 1.00f, 0.92f}};
    case lidar_viewer::algorithms::DetectionClassBus:
      return {{1.00f, 0.52f, 0.08f, 0.16f}, {1.00f, 0.66f, 0.14f, 0.94f}};
    case lidar_viewer::algorithms::DetectionClassTruck:
      return {{0.84f, 0.24f, 0.18f, 0.16f}, {0.96f, 0.34f, 0.28f, 0.94f}};
    case lidar_viewer::algorithms::DetectionClassPerson:
      return {{0.28f, 0.92f, 0.46f, 0.16f}, {0.38f, 1.00f, 0.54f, 0.94f}};
    case lidar_viewer::algorithms::DetectionClassCyclist:
      return {{0.98f, 0.90f, 0.20f, 0.16f}, {1.00f, 0.96f, 0.32f, 0.94f}};
    case lidar_viewer::algorithms::DetectionClassTree:
      return {{0.16f, 0.58f, 0.22f, 0.16f}, {0.24f, 0.78f, 0.30f, 0.94f}};
    default:
      return {{0.86f, 0.30f, 0.82f, 0.14f}, {0.94f, 0.42f, 0.90f, 0.92f}};
  }
}

void RebuildClusterBoxes(ViewerState & state)
{
  state.cluster_boxes.batches.clear();

  if (!state.algorithm_config.clustering.enabled && !state.algorithm_config.detection.enabled) {
    state.cluster_boxes.dirty = true;
    return;
  }

  if (state.algorithm_config.detection.enabled) {
    state.cluster_boxes.batches.reserve(5);
    for (const auto & detection : state.detections) {
      const auto colors=DetectionClassColors(detection.class_id);
      auto fill_color=colors.first,line_color=colors.second;
      const auto index=static_cast<std::size_t>(&detection-state.detections.data());
      if (index<state.visible_tracks.size() && state.visible_tracks[index].id) {
        const auto & track = state.visible_tracks[index];
        if (track.predicted) {
          const bool recent = track.missed_s < state.tracking_params.max_missed_s * .5f;
          fill_color.a *= recent ? .65f : .30f;
          line_color.a *= recent ? .85f : .55f;
        } else if (track.low_confidence_update) {
          fill_color.a *= .70f;
          line_color.a *= .90f;
        } else if (!track.confirmed) {
          fill_color.a *= .4f;
          line_color.a *= .75f;
        }
      }
      auto batch_it = std::find_if(
        state.cluster_boxes.batches.begin(),
        state.cluster_boxes.batches.end(),
        [&](const ClusterBoxRenderer::Batch & batch) {
          return
            batch.line_color.r == line_color.r &&
            batch.line_color.g == line_color.g &&
            batch.line_color.b == line_color.b &&
            batch.line_color.a == line_color.a;
        });
      if (batch_it == state.cluster_boxes.batches.end()) {
        state.cluster_boxes.batches.push_back({fill_color, line_color, {}, {}});
        batch_it = std::prev(state.cluster_boxes.batches.end());
      }
      AppendClusterBox(detection.bounds, batch_it->fill_vertices, batch_it->line_vertices, detection.oriented_bounds);
    }
  }
  if (state.algorithm_config.clustering.enabled) {
    state.cluster_boxes.batches.push_back({
      ui::IsLight() ? Color{.04f,.38f,.62f,.08f} : Color{0.08f,0.72f,1.0f,0.12f},
      ui::IsLight() ? Color{.02f,.35f,.55f,1} : Color{0.08f,0.86f,1.0f,0.86f},
      {},
      {}
    });
    auto & batch = state.cluster_boxes.batches.back();
    batch.fill_vertices.reserve(state.clusters.size() * 36);
    batch.line_vertices.reserve(state.clusters.size() * 24);
    for (const auto & cluster : state.clusters) {
      AppendClusterBox(cluster.bounds, batch.fill_vertices, batch.line_vertices, cluster.oriented_bounds);
    }
  }

  state.cluster_boxes.dirty = true;
}

void FilterDetections(ViewerState & state)
{
  state.detections.clear();state.visible_tracks.clear();
  if (state.algorithm_config.detection.enabled && state.detector_completed==state.detector_revision) {
    std::vector<unsigned char> assigned(state.full_detections.size());
    if (state.tracking_params.enabled && state.tracker && state.tracking_revision==state.detector_revision) {
      for (const auto & track:state.tracker->Tracks()) {
        if (track.measurement_index && *track.measurement_index<assigned.size()) assigned[*track.measurement_index]=1;
        // Use strong evidence for visibility and preserve the observed score
        // on the label. A weak update must not turn into a raw duplicate box.
        auto eligibility=track.detection;
        if (track.confirmed) eligibility.confidence=track.last_strong_confidence;
        if (state.algorithm_config.detection.Accepts(eligibility)) {
          state.detections.push_back(track.detection);state.visible_tracks.push_back(track);
        }
      }
    }
    for (std::size_t i=0;i<state.full_detections.size();++i)
      if (!assigned[i] && state.algorithm_config.detection.Accepts(state.full_detections[i])) {
        state.detections.push_back(state.full_detections[i]);state.visible_tracks.emplace_back();
      }
  }
  RebuildClusterBoxes(state);
}

void ResetTracking(ViewerState & state, bool new_sequence=false)
{
  if (state.tracker) {
    if (new_sequence) state.tracker->ResetSequence();
    else state.tracker->Reset();
  }
  if (new_sequence) state.tracking_source.clear();
  state.tracking_clock.reset();
  ++state.tracking_session;state.tracking_revision=0;state.visible_tracks.clear();
}

bool IsScanSequenceFrame(const FrameHandle & frame)
{
  return !frame.dataset_sample && (frame.format==InputFormat::KittiXyzi || frame.format==InputFormat::Pcd || frame.format==InputFormat::NuScenesXyzir);
}

void TrackCurrentDetections(ViewerState & state)
{
  if (!state.tracking_params.enabled || state.detector_completed!=state.detector_revision) return;
  std::string source;
  if (state.live_mode) source="live:"+state.live_source;
  else if (!state.frames.empty()) {
    const auto & handle=state.frames[state.current_index];
    source=(IsScanSequenceFrame(handle) ? handle.path.parent_path() : handle.path).u8string();
  }
  const bool new_recording=!state.tracking_source.empty() && state.tracking_source!=source;
  if (state.tracking_model!=state.algorithm_config.detection.model || state.tracking_frame_id!=state.base_frame.frame_id ||
      state.tracking_alignment!=state.detector_alignment || state.tracking_source!=source) {
    ResetTracking(state,new_recording);state.tracking_model=state.algorithm_config.detection.model;
    state.tracking_frame_id=state.base_frame.frame_id;state.tracking_alignment=state.detector_alignment;
    state.tracking_source=source;
  }
  if (state.tracking_revision==state.detector_revision) return;
  if (!state.tracker) state.tracker=std::make_unique<lidar_viewer::ObjectTracker>();
  lidar_viewer::TrackingFrame frame;frame.session=state.tracking_session;
  frame.sequence=state.live_mode ? state.live_display_sequence : state.current_index;
  frame.allow_skipped_frames=state.live_mode;
  const double nominal_fps=std::clamp(state.input_fps_estimate.value_or(10.),.5,200.);
  const auto fallback=state.base_frame.receipt_timestamp_ns ? state.base_frame.receipt_timestamp_ns : state.base_frame.timestamp_ns;
  const bool has_recording_time=fallback && *fallback>=0;
  const auto recording_ns=has_recording_time ? *fallback :
    static_cast<std::int64_t>(static_cast<long double>(frame.sequence)*1000000000.L/nominal_fps);
  auto clock=ViewerState::TrackingClock{frame.sequence,recording_ns,recording_ns,state.base_frame.acquisition_timestamp_ns};
  const auto & last=state.tracking_clock;
  const char * timing_source=has_recording_time ? "recording" : "assumed";
  if (last && frame.sequence==last->sequence) {
    clock=*last;
  } else if (last && frame.sequence>last->sequence && (frame.allow_skipped_frames || frame.sequence-last->sequence==1)) {
    const auto scans=static_cast<long double>(frame.sequence-last->sequence);
    clock.scan_period_ns=last->scan_period_ns;
    clock.period_samples=last->period_samples;
    auto step=clock.recording_ns-last->recording_ns;
    bool used_acquisition=false;
    if (last->acquisition_ns && clock.acquisition_ns) {
      const auto sensor_step=*clock.acquisition_ns-*last->acquisition_ns;
      // Compare deltas, since the acquisition and recorder timestamps can
      // have unrelated epochs. Reject repeated stamps and device clock jumps.
      const auto maximum_gap=static_cast<std::int64_t>(std::max(2.f,2*state.tracking_params.max_missed_s)*1e9);
      if (sensor_step>=1000000 && sensor_step<=maximum_gap) {
        step=sensor_step;
        used_acquisition=true;
        timing_source="sensor";
        const auto period=static_cast<double>(sensor_step/scans);
        if (clock.period_samples==0) clock.scan_period_ns=period;
        if (period>=clock.scan_period_ns*.5 && period<=clock.scan_period_ns*1.5) {
          clock.scan_period_ns+=.2*(period-clock.scan_period_ns);
          if (clock.period_samples<4) ++clock.period_samples;
        }
      } else clock.acquisition_ns.reset();
    }
    // Short delivery bursts and repeated timestamps are poor speed samples.
    // Estimate a brief gap using the recent sensor cadence. A longer receipt
    // gap still ages tracks, including when the device stops transmitting.
    const auto cadence=scans*clock.scan_period_ns;
    if (!used_acquisition && clock.period_samples>=2 && step>=0 && step<=std::min(60e9L,3*cadence)) {
      step=static_cast<std::int64_t>(std::min(60e9L,cadence));
      timing_source="cadence";
    }
    if (step==0) {
      step=static_cast<std::int64_t>(std::min(60.L,scans/nominal_fps)*1000000000.L);
      timing_source="assumed";
    }
    if (step>0 && step<=std::numeric_limits<std::int64_t>::max()-last->tracking_ns)
      clock.tracking_ns=last->tracking_ns+step;
    else if (step<=0)
      clock.tracking_ns=last->tracking_ns;
  }
  state.tracking_clock=clock;
  frame.timestamp_ns=clock.tracking_ns;
  try {
    state.tracker->Update(state.full_detections,frame,state.tracking_params,state.algorithm_config.detection.min_confidence);
    state.tracking_error.clear();
  } catch (const std::exception & error) {state.tracker->Reset();state.tracking_clock.reset();state.tracking_error=error.what();}
  state.tracking_revision=state.detector_revision;
  if (std::getenv("LIDAR_VIEWER_TRACKING_TRACE")) {
    std::cout<<"Tracking clock frame "<<frame.sequence<<' '<<timing_source<<std::endl;
    for (const auto & track:state.tracker->Tracks())
      std::cout<<"Track frame "<<frame.sequence<<" id "<<track.id<<" class "<<track.detection.class_id
        <<" confirmed "<<track.confirmed<<" predicted "<<track.predicted<<" speed "
        <<std::hypot(track.velocity.x,track.velocity.y)<<" x "<<track.detection.oriented_bounds.center.x
        <<" weak "<<track.low_confidence_update<<std::endl;
    if (!state.tracker->Stats().reset_reason.empty()) std::cout<<"Track reset: "<<state.tracker->Stats().reset_reason<<std::endl;
  }
}

double DetectorClock()
{
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

void InvalidateDetectorFrame(ViewerState & state)
{
  state.detector_revision = state.next_detector_revision++;
  state.full_detections.clear();
  state.detector_error.clear();
}

bool DetectorUsesCurrentModel(const ViewerState & state)
{
  return state.algorithm_config.detection.enabled && state.detector && !state.detector_retry &&
    state.detector_active_model == state.algorithm_config.detection.model;
}

bool DetectorCanWait(const ViewerState & state, double started_at)
{
  const auto status = state.detector->Status();
  // A CPU result can take several seconds. Give live CPU inference a shorter
  // deadline than file playback while leaving the receiver and UI responsive.
  const double cpu_allowance = state.live_stats.connected ? 6. : 30.;
  const double allowance = status.provider == "CUDAExecutionProvider" ? 2. : cpu_allowance;
  return status.ready && !status.failed && DetectorClock() - started_at < allowance;
}

bool DetectorFramePending(const ViewerState & state)
{
  if (!DetectorUsesCurrentModel(state) ||
      state.detector_submitted!=state.detector_revision || state.detector_completed==state.detector_revision) return false;
  return DetectorCanWait(state, state.detector_submitted_at);
}

// Cache down to the UI minimum once. Lower candidates never suppress a
// higher-scoring NMS survivor, so score changes only need a display filter.
constexpr float kDetectorCandidateThreshold = .1f;

void ApplyDetectorResult(ViewerState & state, lidar_viewer::DetectorResult result)
{
  state.detector_completed = result.revision;
  state.full_detections = std::move(result.detections);
  state.detector_latency_ms = result.latency_ms;
  state.detector_detail = std::move(result.detail);
  state.detector_error = std::move(result.error);
  if (state.detector_error.empty()) {
    state.object_average.Add(result.processing_ms);
  } else {
    // A reply error can be limited to one scan. Treat it like a missing
    // observation while the object model and coordinate frame stay valid.
    state.full_detections.clear();
  }
  TrackCurrentDetections(state);
  FilterDetections(state);
  if (std::getenv("LIDAR_VIEWER_DETECTOR_TRACE"))
    std::cout<<"Detector frame "<<state.current_index<<" revision "<<state.detector_revision<<" boxes "<<state.detections.size()<<" full "<<state.full_detections.size()<<std::endl;
}

bool UpdateDetector(ViewerState & state)
{
  // Input preparation is asynchronous. Only a prepared empty scan counts as
  // a missing observation for the tracker.
  if (!state.algorithm_config.detection.enabled || state.pending_detection_frame || !state.detector_input) return false;
  if (state.detector_input->empty()) {
    if (state.detector_completed!=state.detector_revision) {
      state.detector_completed=state.detector_revision;state.full_detections.clear();TrackCurrentDetections(state);FilterDetections(state);
    }
    return false;
  }
  if (!state.detector || state.detector_retry || state.detector_active_model!=state.algorithm_config.detection.model) {
    if (!state.detector) state.detector=std::make_unique<lidar_viewer::LearnedDetector>();
    state.object_average.Reset();
    state.detector_active_model=state.algorithm_config.detection.model;
    state.detector->Start(lidar_viewer::ProjectResourcePath("python"),state.detector_active_model,state.algorithm_config.detection.cpu_threads);
    state.detector_retry=false;state.detector_submitted=0;state.detector_error.clear();
  }
  if (state.detector_submitted!=state.detector_revision) {
    try {state.detector->Submit(state.detector_revision,state.detector_input,kDetectorCandidateThreshold,state.detector_yaw);}
    catch (const std::exception & error) {
      lidar_viewer::DetectorResult result;
      result.revision=state.detector_revision;result.error=error.what();
      ApplyDetectorResult(state,std::move(result));return false;
    }
    state.detector_submitted=state.detector_revision;state.detector_submitted_at=DetectorClock();
  }
  if (auto result=state.detector->Poll();result && result->revision==state.detector_revision) {
    ApplyDetectorResult(state, std::move(*result));
    return true;
  }
  return false;
}

void UpdateDetectorSetup(ViewerState & state)
{
  if(!state.detector_setup) return;
  const auto previous=state.detector_setup_progress.stage;
  state.detector_setup_progress=state.detector_setup->Progress();
  if (previous!=lidar_viewer::DetectorSetupStage::Ready &&
      state.detector_setup_progress.stage==lidar_viewer::DetectorSetupStage::Ready) {
    const auto method=ObjectMethodForModel(state.detector_setup_model);
    SetTransientStatus(state,std::string(kObjectMethodLabels[method])+" installed");
    if (state.detector_setup_model==state.algorithm_config.detection.model) {
      state.detector_retry=true;
      state.detector_completed=0;state.detector_error.clear();
    }
  }
}

void UpdateSourceDurations(ViewerState & state)
{
  if (state.duration_future.valid()) {
    if (state.duration_future.wait_for(std::chrono::seconds(0))!=std::future_status::ready) return;
    for (auto & item:state.duration_future.get()) {
      if (std::none_of(state.bag_sources.begin(),state.bag_sources.end(),[&](const BagSource & source) {
          return source.path==item.path;
        })) continue;
      if (item.available) state.unavailable_sources.erase(item.path);
      else state.unavailable_sources.insert(item.path);
      if (!item.read_duration) continue;
      if (!item.duration && state.bag_durations.count(item.path)) continue;
      auto formatted=FormatBagDuration(item.duration);
      if (std::getenv("LIDAR_VIEWER_CATALOG_TRACE"))
        std::cout<<"Bag duration: "<<item.path<<" | "<<formatted<<std::endl;
      state.bag_durations.insert_or_assign(item.path,std::move(formatted));
    }
  }
  std::vector<std::pair<fs::path,bool>> missing;
  for (const auto & source:state.bag_sources) {
    const bool read_duration=!state.bag_durations.count(source.path);
    if (read_duration || state.check_source_availability) missing.emplace_back(source.path,read_duration);
  }
  state.check_source_availability=false;
  if (missing.empty()) return;
  if (!state.duration_worker) {
    state.duration_worker=std::make_unique<lidar_viewer::BackgroundWorker>();
    state.duration_cancel=std::make_shared<std::atomic_bool>(false);
  }
  state.duration_future=state.duration_worker->Submit([paths=std::move(missing),cancel=state.duration_cancel] {
    ViewerState::BagDurations durations;
    durations.reserve(paths.size());
    for (const auto & item:paths) {
      if (cancel->load()) break;
      std::error_code error;
      const bool available=fs::exists(item.first,error) && !error;
      durations.push_back({item.first,item.second && available ? ReadBagDurationNs(item.first) : std::nullopt,
        item.second,available});
    }
    return durations;
  });
}

const std::string & SourceDuration(const ViewerState & state,const BagSource & source)
{
  static const std::string pending="...";
  const auto found=state.bag_durations.find(source.path);
  return found==state.bag_durations.end() ? pending : found->second;
}

void BuildFileGroups(ViewerState & state)
{
  ++state.input_revision;
  state.file_groups.clear();
  if (state.frames.empty()) {
    state.current_file_group = 0;
    return;
  }

  std::size_t first_index = 0;
  while (first_index < state.frames.size()) {
    const auto & first = state.frames[first_index];
    const auto & current_path = first.path;
    std::size_t last_index = first_index;
    while ((last_index + 1) < state.frames.size() && state.frames[last_index + 1].path == current_path) {
      ++last_index;
    }
    const bool scan_sequence = IsScanSequenceFrame(first);
    if (scan_sequence) {
      const auto directory = current_path.parent_path();
      while (last_index+1<state.frames.size() && state.frames[last_index+1].format==first.format &&
          !state.frames[last_index+1].dataset_sample && state.frames[last_index+1].path.parent_path()==directory) ++last_index;
    }
    if(first.dataset_sample) {
      while(last_index+1<state.frames.size() && state.frames[last_index+1].dataset_sample) ++last_index;
    }
    const auto display_path=first.dataset_sample ? first.dataset_sample->root :
      first.scan_timestamp_ns ? current_path.parent_path().parent_path() :
      scan_sequence && last_index>first_index ? current_path.parent_path() : current_path;

    state.file_groups.push_back({
      display_path,
      FileDisplayName(display_path),
      first_index,
      last_index
    });
    first_index = last_index + 1;
  }

  state.current_file_group = 0;
  if (std::getenv("LIDAR_VIEWER_UI_TRACE")) {
    for (const auto & group:state.file_groups)
      std::cout<<"Source frames "<<group.first_index<<' '<<group.last_index<<std::endl;
  }
}

void UpdateCurrentFileGroup(ViewerState & state)
{
  for (std::size_t i = 0; i < state.file_groups.size(); ++i) {
    const auto & group = state.file_groups[i];
    if (state.current_index >= group.first_index && state.current_index <= group.last_index) {
      state.current_file_group = i;
      return;
    }
  }
  state.current_file_group = 0;
}

void CommitFramePosition(ViewerState & state, std::size_t index)
{
  const auto previous = state.current_index;
  state.current_index = index;
  if (state.manual_frame_target == index) state.manual_frame_target.reset();
  UpdateCurrentFileGroup(state);
  const auto first = state.file_groups.empty() ? 0 : state.file_groups[state.current_file_group].first_index;
  if (previous != index && index == first) {
    // Reset before the first scan's paired detector result reaches tracking.
    ResetTracking(state, /*new_sequence=*/true);
  }
}

const ViewerState::FileGroup & CurrentFileGroup(const ViewerState & state)
{
  return state.file_groups[state.current_file_group];
}

std::size_t NextGroupFrame(const ViewerState::FileGroup & group, std::size_t index)
{
  return index == group.last_index ? group.first_index : index + 1;
}

void RebuildRoiGeometry(ViewerState & state)
{
  auto & vertices=state.roi_renderer.vertices;
  vertices.clear(); vertices.reserve(EditedRoi(state).boxes.size()*24);
  for (const auto & box : EditedRoi(state).boxes) {
    auto corners=lidar_viewer::RoiCorners(box);
    for (auto & corner : corners) corner=state.roi_frame.Transform(corner);
    for (unsigned i=0;i<8;++i) for (unsigned bit : {1u,2u,4u}) if (!(i&bit)) {
      vertices.push_back(corners[i]); vertices.push_back(corners[i|bit]);
    }
  }
  state.roi_renderer.dirty=true;
}

void StoreDisplayResult(ViewerState & state, frames::DisplayFrame result)
{
  if (result.clustering_ms) {
    state.clustering_stage_ms = result.clustering_ms;
    state.clustering_average.Add(*result.clustering_ms);
  }
  state.ground_removed_count = result.ground_points;
  state.visible_obstacles = result.obstacle_points;
  state.display_frame = std::move(result.frame);
  state.clusters = std::move(result.clusters);
  state.roi_ms = result.elapsed_ms;
}

void StoreGeometryResult(ViewerState & state, frames::GeometryResult & result, bool store_exclusions)
{
  state.processed_frame = std::move(result.processed);
  state.processed_obstacles = result.obstacles;
  if (store_exclusions) state.exclusion_removed_count = result.excluded_points;
  state.roi_frame = result.coordinates;
  StoreDisplayResult(state, std::move(result.display));
  if (result.ground_ms) {
    state.ground_stage_ms = result.ground_ms;
    state.ground_average.Add(*result.ground_ms);
  }
  state.ground_passes += result.ground_pass;
  if (state.imu_level_enabled && result.leveling.applied != state.imu_level_result.applied) {
    std::cout << (result.leveling.applied ? "IMU leveling active: " : "IMU leveling unavailable: ")
      << result.leveling.status << '\n' << std::flush;
  }
  state.imu_level_result = std::move(result.leveling);
  state.processing_ms = result.elapsed_ms;
}

frames::AlignmentOptions AlignmentFor(const ViewerState & state, float ground_offset)
{
  return {state.calibration, state.imu_mount, ground_offset, state.imu_level_enabled};
}

frames::DisplayOptions DisplayOptionsFor(const ViewerState & state)
{
  return {state.display_roi, state.algorithm_config.clustering, state.obstacle_height,
    state.algorithm_config.ground_removal.gseg3d_ground_height_m, state.ground_removal_enabled};
}

float InferredMountHeight(const ViewerState & state)
{
  return std::max(0.f, state.roi_frame.translation.z - state.algorithm_config.ground_removal.gseg3d_ground_height_m);
}

frames::GeometryOptions GeometryOptionsFor(const ViewerState & state, float ground_offset,
  const lidar_viewer::RoiSettings & exclusions)
{
  auto ground = state.algorithm_config.ground_removal;
  ground.sequence_id = state.ground_sequence;
  return {AlignmentFor(state, ground_offset), std::move(ground), exclusions, DisplayOptionsFor(state)};
}

void ApplyRoiResult(ViewerState & state)
{
  state.clustering_stage_ms.reset();
  StoreDisplayResult(state, frames::BuildDisplayFrame(state.processed_frame,
    state.processed_obstacles, state.roi_frame, DisplayOptionsFor(state)));
  RebuildRoiGeometry(state);
  FilterDetections(state);
  state.frame_dirty = true;
  state.roi_pending = false;
}

void StoreDetectorFrame(ViewerState & state, frames::DetectorFrame input)
{
  state.detector_input = std::move(input.points);
  state.detector_yaw = input.yaw;
  state.detector_alignment = state.geometry_input_config;
  InvalidateDetectorFrame(state);
  state.detections.clear();
}

void RefreshDetectorInput(ViewerState & state)
{
  // The detector only needs the aligned input. Prepare it without a temporary
  // transformed frame or another ground pass.
  if (state.detector_input) {
    FilterDetections(state);
    return;
  }
  StoreDetectorFrame(state, frames::BuildDetectorFrame(state.base_frame, AlignmentFor(state, state.global_ground_offset)));
}

void ApplyCalibration(ViewerState & state, const FrameData * source = nullptr,
  std::optional<float> source_ground_offset = std::nullopt, bool update_detector=true, bool defer_terraseg=false)
{
  const auto & raw = source ? *source : state.base_frame;
  state.ground_stage_ms.reset();
  if (raw.annotations) {
    // Review stored data without changing coordinates, ordering or labels.
    FrameData sample = raw;
    sample.source_intensities.reset();
    state.display_frame = std::make_shared<const FrameData>(std::move(sample));
    state.processed_frame = state.display_frame;
    state.processed_obstacles = raw.points.size();
    state.visible_obstacles = raw.points.size();
    state.ground_removed_count = 0;
    state.ground_view = ViewerState::GroundView::All;
    state.roi_frame = {};
    state.ground_removal_enabled = false;
    state.imu_level_enabled = false;
    state.algorithm_config.clustering.enabled = false;
    state.algorithm_config.detection.enabled = false;
    state.detector_input.reset();
    return;
  }
  const auto options = GeometryOptionsFor(state, source_ground_offset.value_or(state.global_ground_offset),
    state.applied_exclusions);
  auto * terraseg = !defer_terraseg && UsesTerraSeg(state) && !raw.points.empty() ? &EnsureTerraSeg(state) : nullptr;
  auto result = frames::ProcessFrame(raw, options, update_detector && state.algorithm_config.detection.enabled, terraseg);
  if (update_detector) {
    if (state.algorithm_config.detection.enabled) {
      StoreDetectorFrame(state, std::move(result.detector));
    } else {
      state.detector_input.reset();
      InvalidateDetectorFrame(state);
      state.detections.clear();
    }
  }
  state.clustering_stage_ms.reset();
  StoreGeometryResult(state, result, true);
  RebuildRoiGeometry(state);
  FilterDetections(state);
  state.frame_dirty = true;
  state.roi_pending = false;
}

void CancelGeometry(ViewerState & state)
{
  if (state.geometry_worker) state.geometry_worker->CancelPending();
  state.pending_detection_frame.reset();
  state.geometry_future={};state.geometry_index.reset();state.geometry_live_sequence.reset();
  state.applying_exclusions=false;
}

void QueueGeometry(ViewerState & state, FrameData base, std::optional<std::size_t> index={},
  std::optional<std::uint64_t> sequence={}, bool update_detector=true, bool roi_only=false)
{
  if (state.loading_bag_source) return;
  if (roi_only && !lidar_viewer::SameRoiExclusions(state.analysis_roi,state.applied_exclusions)) {
    roi_only=false;
  }
  update_detector=update_detector || (state.algorithm_config.detection.enabled && !state.detector_input);
  // Only frame data and an immutable settings snapshot cross the worker
  // boundary. Renderer state and detector revision ownership stay here.
  GeometryWork work;
  work.base_frame = std::move(base);
  work.result.leveling = state.imu_level_result;
  auto options = GeometryOptionsFor(state, state.global_ground_offset, state.analysis_roi);
  std::shared_ptr<lidar_viewer::TerraSeg> terraseg;
  if (!roi_only && UsesTerraSeg(state)) {
    EnsureTerraSeg(state);
    terraseg = state.terraseg;
  }
  if (roi_only) {
    work.result.processed = state.processed_frame;
    work.result.obstacles = state.processed_obstacles;
    work.result.coordinates = state.roi_frame;
    work.result.elapsed_ms = state.processing_ms;
  }
  const bool detector_enabled = state.algorithm_config.detection.enabled;
  if (!state.geometry_worker) state.geometry_worker = std::make_unique<lidar_viewer::BackgroundWorker>();
  state.geometry_future = state.geometry_worker->Submit(
    [work=std::move(work), options=std::move(options), terraseg=std::move(terraseg),
     update_detector, detector_enabled, roi_only]() mutable {
      auto & result = work.result;
      if (roi_only) {
        result.display = frames::BuildDisplayFrame(result.processed, result.obstacles,
          result.coordinates, options.display);
        if (update_detector) result.detector = frames::BuildDetectorFrame(work.base_frame, options.alignment);
      } else {
        auto processed = frames::ProcessFrame(work.base_frame, options, update_detector && detector_enabled, terraseg.get());
        if (work.base_frame.annotations) processed.leveling = std::move(result.leveling);
        result = std::move(processed);
      }
      work.applied_exclusions = std::move(options.exclusions);
      return std::move(work);
    });
  state.geometry_index=index;state.geometry_live_sequence=sequence;
  state.pending_detection_frame.reset();
  state.geometry_updates_detector=update_detector;state.geometry_roi_only=roi_only;
  state.submitted_geometry_config=state.geometry_config;state.roi_pending=false;
  state.submitted_ground_config=state.geometry_ground_config;
  state.submitted_input_config=state.geometry_input_config;
}

void RebuildGrid(ViewerState & state)
{
  state.grid.vertices.clear();

  const int count = std::max(1, state.grid_settings.count);
  const float spacing = std::max(0.1f, state.grid_settings.spacing);
  const float extent = static_cast<float>(count) * spacing;
  const float z = 0.0f;

  state.grid.vertices.reserve(static_cast<std::size_t>((count * 2 + 1) * 4));
  for (int i = -count; i <= count; ++i) {
    const float offset = static_cast<float>(i) * spacing;
    state.grid.vertices.push_back({-extent, offset, z});
    state.grid.vertices.push_back({ extent, offset, z});
    state.grid.vertices.push_back({offset, -extent, z});
    state.grid.vertices.push_back({offset,  extent, z});
  }

  glBindVertexArray(state.grid.vao);
  glBindBuffer(GL_ARRAY_BUFFER, state.grid.vbo);
  glBufferData(
    GL_ARRAY_BUFFER,
    static_cast<GLsizeiptr>(state.grid.vertices.size() * sizeof(Vec3)),
    state.grid.vertices.data(),
    GL_STATIC_DRAW);
  state.grid.dirty = false;
}

constexpr std::size_t kMaxCachedFrames = 3;
constexpr std::size_t kFrameCacheBytes = 64u*1024u*1024u;

std::size_t CachedFrameBytes(const FrameData & frame)
{
  std::size_t bytes=frame.points.capacity()*sizeof(KittiPoint);
  if (frame.annotations) bytes+=frame.annotations->point_labels.capacity()*sizeof(std::int32_t);
  if (frame.source_intensities) bytes+=frame.source_intensities->capacity()*sizeof(float);
  return bytes;
}

void StoreFrameInCache(ViewerState & state, std::size_t index, FrameData frame)
{
  auto cache_it = state.frame_cache.find(index);
  if (cache_it == state.frame_cache.end()) {
    state.frame_cache_order.push_back(index);
  } else {
    cache_it->second = std::move(frame);
    return;
  }

  state.frame_cache.emplace(index, std::move(frame));
  std::size_t bytes=0;
  for (const auto & entry:state.frame_cache) {
    bytes+=CachedFrameBytes(entry.second);
  }
  // Retain one oversized frame so it can still be consumed without reloading.
  while (state.frame_cache_order.size() > 1 &&
      (state.frame_cache_order.size() > kMaxCachedFrames || bytes > kFrameCacheBytes)) {
    const std::size_t evict_index = state.frame_cache_order.front();
    state.frame_cache_order.pop_front();
    bytes-=CachedFrameBytes(state.frame_cache.at(evict_index));
    state.frame_cache.erase(evict_index);
  }
}

void ConsumeReadyPrefetch(ViewerState & state, std::optional<std::size_t> requested = std::nullopt)
{
  if (!state.prefetched_index.has_value() || !state.prefetch_future.valid()) {
    return;
  }

  if (state.prefetch_future.wait_for(std::chrono::seconds(0)) != std::future_status::ready) {
    return;
  }

  const std::size_t index = *state.prefetched_index;
  state.prefetched_index.reset();
  try {
    StoreFrameInCache(state, index, state.prefetch_future.get());
  } catch (const std::exception &) {
    // A speculative failure must not cancel a seek or interrupt the current frame.
    // The frame may be read again later if the user actually requests it.
    if (requested == index) throw;
  }
}

void QueueFramePrefetch(ViewerState & state, std::size_t next_index)
{
  if (state.requested_frame && *state.requested_frame != next_index) return;
  if (!state.requested_frame) ConsumeReadyPrefetch(state);
  if (state.prefetch_future.valid() || state.frame_cache.count(next_index)) return;
  const FrameHandle handle = state.frames[next_index];
  if (!state.frame_reader) state.frame_reader=std::make_unique<lidar_viewer::BackgroundWorker>();
  state.prefetch_future = state.frame_reader->Submit([handle]() {
    return LoadFrame(handle);
  });
  state.prefetched_index = next_index;
}

void QueueNextFramePrefetch(ViewerState & state)
{
  const auto & group = CurrentFileGroup(state);
  if (group.first_index != group.last_index)
    QueueFramePrefetch(state, NextGroupFrame(group, state.current_index));
}

void CommitGeometry(ViewerState & state, GeometryWork & work,
  std::optional<ViewerState::DetectorSubmission> submission, std::optional<lidar_viewer::DetectorResult> result)
{
  state.base_frame = std::move(work.base_frame);
  state.applied_exclusions = std::move(work.applied_exclusions);
  StoreGeometryResult(state, work.result, !state.geometry_roi_only);
  if (state.geometry_updates_detector) {
    state.detector_input=std::move(work.result.detector.points);state.detector_yaw=work.result.detector.yaw;
    state.detector_alignment=state.submitted_input_config;
    if (submission) {
      state.detector_revision=state.detector_submitted=submission->revision;
      state.detector_submitted_at=submission->started_at;
      state.full_detections.clear();state.detector_error.clear();
    } else {
      InvalidateDetectorFrame(state);
    }
  }
  RebuildRoiGeometry(state);state.frame_dirty=true;
  if (state.applying_exclusions) {
    state.applying_exclusions=false;SetTransientStatus(state,"ROI applied to ground segmentation");
  }
  if (state.geometry_roi_only)
    std::cout<<"ROI applied: "<<state.roi.boxes.size()<<" boxes | "<<state.DisplayedFrame().points.size()<<" points | "
      <<state.roi_ms<<" ms | ground passes "<<state.ground_passes<<std::endl;
  if (std::getenv("LIDAR_VIEWER_ROI_TRACE"))
    std::cout<<"Analysis input: excluded "<<state.exclusion_removed_count<<" | detector "
      <<(state.detector_input ? state.detector_input->size() : 0)<<" | ground passes "<<state.ground_passes<<std::endl;
  if (state.geometry_index) {
    CommitFramePosition(state,*state.geometry_index);QueueNextFramePrefetch(state);
  }
  if (state.geometry_live_sequence) {
    state.live_display_sequence=*state.geometry_live_sequence;
    if (!state.live_has_frame) {
      state.fit_view_requested=true;
      std::cout<<"Live first frame: "<<state.DisplayedFrame().points.size()<<" points"<<std::endl;
    }
    state.live_has_frame=true;
  }
  state.geometry_index.reset();state.geometry_live_sequence.reset();
  // The tracker uses the newly committed frame index, timestamp and alignment.
  if (result) ApplyDetectorResult(state, std::move(*result));
  else FilterDetections(state);
}

bool ShouldPairDetection(const ViewerState & state, const frames::DetectorFrame & input)
{
  bool next_playback_frame = false;
  if (state.geometry_index) {
    const auto & group = CurrentFileGroup(state);
    next_playback_frame = group.first_index != group.last_index &&
      *state.geometry_index == NextGroupFrame(group, state.current_index) &&
      (state.current_index != group.last_index || state.is_playing);
  }
  const bool next_scan = (state.geometry_live_sequence && state.live_has_frame) || next_playback_frame;
  return next_scan && state.geometry_updates_detector && input.points &&
    !input.points->empty() && state.detector_completed == state.detector_revision &&
    state.detector_error.empty() && DetectorUsesCurrentModel(state) && DetectorCanWait(state, DetectorClock());
}

bool CompleteGeometry(ViewerState & state)
{
  if (state.roi_gesture.active || !GeometryPending(state)) return false;
  try {
    GeometryWork work;
    std::optional<ViewerState::DetectorSubmission> submission;
    std::optional<lidar_viewer::DetectorResult> result;
    if (state.pending_detection_frame) {
      auto & pending = *state.pending_detection_frame;
      if (state.submitted_geometry_config == state.geometry_config && DetectorUsesCurrentModel(state)) {
        result = state.detector->Poll();
        if (result && result->revision != pending.submission.revision) result.reset();
        if (!result && DetectorCanWait(state, pending.submission.started_at)) return false;
        // If the wait expired, the scan can still use a matching reply that
        // arrives while it stays on screen. Keep its submission ID for polling.
        submission = pending.submission;
      }
      work = std::move(pending.geometry);
      state.pending_detection_frame.reset();
    } else {
      if (state.geometry_future.wait_for(std::chrono::seconds(0)) != std::future_status::ready) return false;
      work = state.geometry_future.get();
    }
    // A settings edit supersedes an in-flight result. Recompute the requested
    // source with the newest settings instead of showing boxes in old axes.
    if (state.submitted_geometry_config!=state.geometry_config) {
      if (state.submitted_ground_config!=state.geometry_ground_config) {
        QueueGeometry(state,std::move(work.base_frame),state.geometry_index,state.geometry_live_sequence,
          state.geometry_updates_detector || state.submitted_input_config!=state.geometry_input_config,false);
      } else {
        // ROI/cluster edits reuse the in-flight segmentation too. Preserve the
        // fresh scan's aligned detector snapshot instead of computing it twice.
        const bool prepare_detector = state.algorithm_config.detection.enabled &&
          (state.geometry_updates_detector || !state.detector_input) && !work.result.detector.points;
        state.geometry_updates_detector |= prepare_detector;
        state.geometry_future = state.geometry_worker->Submit(
          [work=std::move(work), options=DisplayOptionsFor(state),
           alignment=AlignmentFor(state, state.global_ground_offset), prepare_detector]() mutable {
            auto & result = work.result;
            result.display = frames::BuildDisplayFrame(result.processed, result.obstacles,
              result.coordinates, options);
            if (prepare_detector) result.detector = frames::BuildDetectorFrame(work.base_frame, alignment);
            return std::move(work);
          });
        state.submitted_geometry_config=state.geometry_config;
      }
      return false;
    }
    if (!submission && ShouldPairDetection(state, work.result.detector)) {
      submission = ViewerState::DetectorSubmission{state.next_detector_revision++, DetectorClock()};
      try {
        state.detector->Submit(submission->revision, work.result.detector.points, kDetectorCandidateThreshold, work.result.detector.yaw);
        state.pending_detection_frame = ViewerState::PendingDetectionFrame{std::move(work), *submission};
        return false;
      } catch (const std::exception & error) {
        result.emplace();
        result->revision = submission->revision;
        result->error = error.what();
      }
    }
    CommitGeometry(state, work, submission, std::move(result));
    return true;
  } catch (const std::exception & error) {
    if (state.applying_exclusions) {
      state.analysis_roi=state.applied_exclusions;state.applying_exclusions=false;
    }
    auto & message = state.geometry_index ? state.frame_load_error : state.ui_error;
    message = std::string("Frame processing failed: ") + error.what();
    state.is_playing=false;
    if (state.live_mode) state.live_paused=true;
    if (state.manual_frame_target == state.geometry_index) state.manual_frame_target.reset();
    state.geometry_index.reset();state.geometry_live_sequence.reset();return false;
  }
}

float InitialGroundOffset(const ViewerState & state, const FrameHandle & handle, const FrameData & frame)
{
  if (handle.format!=InputFormat::KittiXyzi) return 0.f;
  const auto * example=lidar_viewer::FindExampleProfile(state.dataset_profile);
  // Vertical example presets are defined in the original sensor coordinates.
  return example && (example->default_alignment.z_m!=0.f || example->movin_clip) ? 0.f : frame.ground_z;
}

void LoadFrameByIndex(ViewerState & state, std::size_t index, bool defer_terraseg=false)
{
  if (state.frames.empty()) {
    throw std::runtime_error("No frames are available");
  }
  if(state.dataset_edit_future.valid()) return;
  const auto next_index = index % state.frames.size();
  FrameData next_base;
  const auto cached = state.frame_cache.find(next_index);
  if (cached != state.frame_cache.end()) {
    next_base = cached->second;
  } else {
    next_base = LoadFrame(state.frames[next_index]);
    StoreFrameInCache(state, next_index, next_base);
  }
  const float offset=state.alignment_initialized ? state.global_ground_offset :
    InitialGroundOffset(state,state.frames[next_index],next_base);
  frames::ApplyGlobalAlignment(next_base, offset);
  if (state.alignment_initialized && next_index!=state.current_index+1) ++state.ground_sequence;
  if (state.async_geometry) {
    state.global_ground_offset=offset;state.alignment_initialized=true;
    QueueGeometry(state,std::move(next_base),next_index);
    const auto & group = CurrentFileGroup(state);
    if (next_index >= group.first_index && next_index <= group.last_index && group.first_index != group.last_index)
      QueueFramePrefetch(state, NextGroupFrame(group, next_index));
    return;
  }
  ApplyCalibration(state, &next_base, offset, true, defer_terraseg);
  state.base_frame = std::move(next_base);
  state.global_ground_offset = offset;
  state.alignment_initialized = true;
  CommitFramePosition(state, next_index);
  QueueNextFramePrefetch(state);
}

bool ProcessFrameRequest(ViewerState & state, std::size_t index)
{
  try {
    if (GeometryPending(state) && state.geometry_index==index) {
      state.requested_frame.reset();
      return false;
    }
    // A seek can wait for disk I/O. Discard a superseded advance so neither
    // its frame nor its paired detector result can overtake the newer seek.
    if (state.pending_detection_frame || (state.geometry_index && !state.applying_exclusions))
      CancelGeometry(state);
    ConsumeReadyPrefetch(state,index);
    if (state.frame_cache.find(index)==state.frame_cache.end()) {
      state.requested_frame=index;
      QueueFramePrefetch(state,index);
      return false;
    }
    state.requested_frame.reset();
    LoadFrameByIndex(state, index);
    state.frame_load_error.clear();
    state.last_frame_advance_time = glfwGetTime();
    return !state.async_geometry;
  } catch (const std::exception & error) {
    state.is_playing = false;
    state.requested_frame.reset();
    state.manual_frame_target.reset();
    state.frame_load_error = "Could not load frame " + std::to_string(index + 1) + ": " + error.what();
    std::cerr << state.frame_load_error << '\n';
    return false;
  }
}

enum class FrameRequestOrigin { User, Playback };

bool TryLoadFrame(ViewerState & state, std::size_t index, FrameRequestOrigin origin = FrameRequestOrigin::User)
{
  if (index >= state.frames.size() || state.dataset_edit_future.valid()) return false;
  if (origin == FrameRequestOrigin::User) state.manual_frame_target = index;
  return ProcessFrameRequest(state, index);
}

bool CompleteFrameRequest(ViewerState & state)
{
  if (state.loading_bag_source || state.dataset_edit_future.valid()) return false;
  if (state.requested_frame) return ProcessFrameRequest(state,*state.requested_frame);
  ConsumeReadyPrefetch(state);
  return false;
}


void MarkGridDirty(ViewerState & state)
{
  state.grid_settings.spacing = std::clamp(state.grid_settings.spacing, 0.1f, 50.0f);
  state.grid_settings.thickness = std::clamp(state.grid_settings.thickness, 1.0f, 6.0f);
  state.grid_settings.count = std::clamp(state.grid_settings.count, 2, 100);
  state.grid.dirty = true;
}

void SetTransientStatus(ViewerState & state, const std::string & message)
{
  state.transient_status = message;
  state.transient_status_until = glfwGetTime() + 2.0;
}

std::optional<double> EstimateInputFps(const ViewerState & state)
{
  if (state.frames.empty()) {
    return std::nullopt;
  }

  const auto & first=state.frames.front();
  if (IsScanSequenceFrame(first)) {
    if (state.frames.size() <= 1) return std::nullopt;
    const auto * example=lidar_viewer::FindExampleAtPath(first.path);
    if (example && example->frame_rate>0) return example->frame_rate;
  }

  switch (state.frames.front().format) {
    case InputFormat::LidarPcap:
    case InputFormat::Ros2Bag:
    case InputFormat::NuScenesXyzir: {
      std::vector<double> intervals;
      for (std::size_t i = 1; i < state.frames.size(); ++i) {
        if (first.format!=InputFormat::NuScenesXyzir && state.frames[i].path != state.frames[i - 1].path) {
          continue;
        }
        const auto delta = state.frames[i].bag_timestamp_ns - state.frames[i - 1].bag_timestamp_ns;
        if (delta > 0) {
          intervals.push_back(static_cast<double>(delta) * 1e-9);
        }
      }
      if (intervals.empty()) return first.format==InputFormat::NuScenesXyzir ?
        std::optional<double>(first.path.parent_path().parent_path().filename()=="samples" ? 2.0 : 20.0) : std::nullopt;
      const auto middle = intervals.begin() + static_cast<std::ptrdiff_t>(intervals.size() / 2);
      std::nth_element(intervals.begin(), middle, intervals.end());
      return 1.0 / *middle;
    }
    case InputFormat::OusterLegacyContainer:
      return 10.0;
    case InputFormat::KittiXyzi:
      return 10.0;
    default:
      return std::nullopt;
  }
}

void SyncPlaybackFpsToInput(ViewerState & state)
{
  if (state.input_fps_estimate.has_value()) {
    state.playback_fps = std::clamp(*state.input_fps_estimate, 0.1, 120.0);
  }
}

void LoadSettings(ViewerState & state);
fs::path AlgorithmsConfigPath();
std::string DetectDatasetProfile(const fs::path & input_path);

std::vector<FrameHandle> ResolveViewerInput(const fs::path & path,const std::string & topic,
  const std::string & imu_topic,lidar_viewer::InputLoadState * load=nullptr)
{
  if (lidar_viewer::IsIncompleteExample(path))
    throw std::runtime_error("Finish the example download under Open before opening its recording");
  const auto * example=lidar_viewer::FindExampleAtPath(path);
  if (example && example->IsPreparedRecording() && fs::is_directory(path)) {
    const auto directory=lidar_viewer::DrivingExampleDirectory(example->kind);
    const auto paths=lidar_viewer::PreparedExampleScans(*example,directory);
    const auto imu=lidar_viewer::PreparedExampleImu(*example,directory,[load]{
      if(load) load->CheckCancelled();
      return true;
    });
    std::vector<FrameHandle> scans;
    scans.reserve(paths.size());
    for (const auto & file:paths) {
      if (load) load->CheckCancelled();
      FrameHandle scan;
      scan.path=file;
      scan.label=FileDisplayName(file);
      scan.scan_timestamp_ns=1000*std::stoll(file.stem().string());
      scan.imu_timeline=imu;
      if (example->HasLivoxMotion())
        scan.motion_profile=example->preparation==lidar_viewer::ExamplePreparation::LivoxBag ?
          MotionProfile::Mid360Indoor : MotionProfile::Mid360Road;
      scans.push_back(std::move(scan));
    }
    return scans;
  }
  if (example && fs::is_directory(path) && (example->archive || fs::path(example->files[0].name).extension()==".pcd")) {
    const auto * members=example->archive ? example->archive_members : example->files;
    const auto count=example->archive ? example->archive_member_count : example->count;
    std::vector<FrameHandle> scans;
    scans.reserve(example->scan_count);
    for (std::size_t i=0;i<count;++i) {
      if (load) load->CheckCancelled();
      const auto file=path/members[i].name;
      const auto extension=file.extension();
      if (extension==".pcap") return ResolveInputFrames(file,topic,imu_topic,load);
      if (extension!=".bin" && extension!=".pcd") continue;
      if (!example->archive && !fs::is_regular_file(file)) continue;
      FrameHandle scan;
      scan.path=file;
      if (extension==".pcd") scan.format=InputFormat::Pcd;
      scan.binary_has_source_intensity=!example->movin_clip;
      scan.label=FileDisplayName(file);
      scans.push_back(std::move(scan));
    }
    return scans;
  }
  return ResolveInputFrames(path,topic,imu_topic,load);
}

void OpenBagSource(ViewerState & state, std::size_t index, bool reload = false,
  std::vector<std::string> lidar_topics = {}, bool choose_topics = false)
{
  if(state.example_removing || (state.example_dataset && state.example_dataset->Progress().Active())) return;
  if (state.dataset_edit_future.valid() || state.live.Active() || state.loading_bag_source || index >= state.bag_sources.size() ||
      (!reload && state.current_bag_source == index)) return;
  state.input_load_previous_playing=state.is_playing;
  state.is_playing = false;
  state.requested_frame.reset();
  state.manual_frame_target.reset();
  state.timeline_dragging = false;
  state.frame_load_error.clear();
  try {
    const auto path = state.bag_sources[index].path;
    const auto topic = state.bag_topic;
    const auto imu_topic = state.bag_imu_topic;
    auto load=std::make_shared<lidar_viewer::InputLoadState>();
    auto prepared=std::make_unique<ViewerState>();
    auto & staged=*prepared;
    staged.review_window=state.review_window;
    const auto profile=state.review_window ? "dataset" : DetectDatasetProfile(path);
    const bool change_profile = state.dataset_profile != profile;
    staged.dataset_profile = profile;
    staged.detector_cli_override=state.detector_cli_override;
    if (change_profile) {
      if (!state.frames.empty() || state.live_mode) RememberObjectSettings(state);
      staged.calibration = {0, 0, 0, 0};
      staged.algorithm_config = lidar_viewer::LoadPipelineConfig(AlgorithmsConfigPath());
      LoadSettings(staged);
      ApplyObjectSettings(staged,state.session_object_settings);
      SetProjectionMode(staged,state.camera.projection_mode);
      if (state.bag_sensor_height_override) staged.calibration.z_m = *state.bag_sensor_height_override;
      if (state.imu_level_cli_override) staged.imu_level_enabled = true;
    } else {
      staged.calibration = state.calibration;
      staged.algorithm_config = state.algorithm_config;
      staged.ground_removal_enabled = state.ground_removal_enabled;
      staged.obstacle_height = state.obstacle_height;
      staged.ground_view=state.ground_view;
      staged.imu_level_enabled = state.imu_level_enabled;
      staged.imu_mount = state.imu_mount;
      staged.roi = state.roi;
      staged.display_roi=state.display_roi;
      staged.selected_display_roi=state.selected_display_roi;
      staged.analysis_roi=state.analysis_roi;staged.applied_exclusions=state.analysis_roi;
      staged.selected_roi = state.selected_roi;
      staged.object_method=state.object_method;
    }
    CancelGeometry(state);
    if (!state.geometry_worker) state.geometry_worker=std::make_unique<lidar_viewer::BackgroundWorker>();
    state.bag_load_future = state.geometry_worker->Submit([path, topic, imu_topic, load, choose_topics,
      lidar_topics=std::move(lidar_topics), prepared=std::move(prepared)]() mutable {
      ViewerState::BagLoadResult result;
      if (!prepared->review_window && IsRos2BagInput(path) && RosbagInputAvailable()) {
        if (lidar_topics.empty() && (choose_topics || topic.empty())) {
          auto options = ReadBagPointTopics(path);
          load->CheckCancelled();
          if (options.size()>1 || (choose_topics && !options.empty())) {
            result.topic_options = std::move(options);
            return result;
          }
        }
        if (!lidar_topics.empty()) result.frames = ResolveBagFusion(path,lidar_topics,imu_topic,load.get());
      }
      if (lidar_topics.empty()) {
        result.frames = prepared->review_window ? lidar_viewer::ResolveDatasetFrames(path,load.get(),true) :
          ResolveViewerInput(path,topic,imu_topic,load.get());
      }
      if (result.frames.empty()) throw std::runtime_error("No point cloud samples found in this input");
      load->Stage(lidar_viewer::InputLoadStage::ReadingFirstFrame);
      result.first_frame = LoadFrame(result.frames.front());
      load->Stage(lidar_viewer::InputLoadStage::PreparingDisplay);
      result.ground_offset=InitialGroundOffset(*prepared,result.frames.front(),result.first_frame);
      frames::ApplyGlobalAlignment(result.first_frame,result.ground_offset);
      // Commit the first scan before waiting for the optional CUDA model.
      ApplyCalibration(*prepared,&result.first_frame,result.ground_offset,true,true);
      result.prepared=std::move(prepared);
      load->CheckCancelled();
      return result;
    });
    state.input_load=std::move(load);
    state.input_load_autoplay=false;
    state.loading_bag_source = index;
    state.ui_error.clear();
  } catch (const std::exception & error) {
    state.ui_error = std::string("Input could not be opened: ") + error.what();
    state.is_playing=state.input_load_previous_playing;
  }
}

void StartBagPicker(ViewerState & state)
{
  if(state.example_dataset && state.example_dataset->Progress().Active()) return;
  if (state.live.Active() || state.loading_bag_source || state.folder_scan_future.valid() || state.bag_picker.Active() || state.dataset_picker.Active()) return;
  try {
    fs::path initial;
    if (!state.frames.empty()) {
      const auto current = state.frames.front().path;
      initial = fs::is_directory(current) ? current : current.parent_path();
    } else if (!state.data_folders.empty()) {
      initial = state.data_folders.front();
    } else if (const char * home = std::getenv("HOME")) {
      initial = home;
    }
    state.bag_picker.OpenBag(initial);
    state.open_data_panel=false;
    state.ui_error.clear();
  } catch (const std::exception & error) {
    state.ui_error = error.what();
  }
}

void UnhideBagSource(ViewerState & state,const fs::path & path)
{
  auto hidden=state.hidden_sources;
  hidden.erase(std::remove(hidden.begin(),hidden.end(),path),hidden.end());
  if (hidden==state.hidden_sources) return;
  SaveHiddenBagSources(state.hidden_sources_config,hidden);
  state.hidden_sources=std::move(hidden);
}

void RestoreSelectedSourceIndex(ViewerState & state)
{
  state.current_bag_source.reset();
  if (state.loaded_source_path.empty()) return;
  const auto found = std::find_if(state.bag_sources.begin(), state.bag_sources.end(),
    [&](const BagSource & source) { return source.path == state.loaded_source_path; });
  if (found != state.bag_sources.end()) state.current_bag_source = found - state.bag_sources.begin();
}

void RemoveBagSource(ViewerState & state,const fs::path & path)
{
  if (state.loading_bag_source) return;
  const auto found=std::find_if(state.bag_sources.begin(),state.bag_sources.end(),[&](const BagSource & source) {return source.path==path;});
  if (found==state.bag_sources.end()) return;
  const auto index=static_cast<std::size_t>(found-state.bag_sources.begin());
  auto hidden=state.hidden_sources;hidden.push_back(path);
  SaveHiddenBagSources(state.hidden_sources_config,hidden);
  state.hidden_sources=std::move(hidden);
  state.bag_sources.erase(state.bag_sources.begin()+static_cast<std::ptrdiff_t>(index));
  if (state.current_bag_source) {
    if (*state.current_bag_source==index) state.current_bag_source.reset();
    else if (*state.current_bag_source>index) --*state.current_bag_source;
  }
  state.bag_durations.erase(path);state.unavailable_sources.erase(path);
  SetTransientStatus(state,"Removed from list. Files are kept.");
  if (std::getenv("LIDAR_VIEWER_CATALOG_TRACE")) std::cout<<"Source removed from list: "<<path<<std::endl;
}

void RestoreBagSources(ViewerState & state)
{
  std::vector<BagSource> sources;
  for (const auto & path:state.hidden_sources) sources.push_back(MakeBagSource(path));
  auto merged=MergeBagSources(state.bag_sources,sources);
  SaveHiddenBagSources(state.hidden_sources_config,{});
  state.hidden_sources.clear();state.bag_sources=std::move(merged);
  RestoreSelectedSourceIndex(state);
  state.check_source_availability=true;
  SetTransientStatus(state,"Removed recordings restored to the list.");
}

void OpenInputSources(ViewerState & state, const fs::path & path,
  std::vector<BagSource> sources, bool dataset, bool reload)
{
  if (dataset || (sources.empty() && path.extension() == ".bin" && fs::is_regular_file(path))) {
    const auto canonical = fs::canonical(path);
    sources.push_back({canonical, canonical.filename().u8string(), {}, {}});
  }
  if (sources.empty())
    throw std::runtime_error("Select a point cloud file, dataset folder, PCAP or ROS 2 bag");
  const auto selected = sources.front().path;
  UnhideBagSource(state, selected);
  state.bag_sources = MergeBagSources(state.bag_sources, sources);
  RestoreSelectedSourceIndex(state);
  const auto target = std::find_if(state.bag_sources.begin(), state.bag_sources.end(),
    [&](const BagSource & source) { return source.path == selected; });
  state.bag_date_filter.clear();
  state.bag_search.fill('\0');
  OpenBagSource(state, target - state.bag_sources.begin(), reload);
}

void OpenInputPath(ViewerState & state, const fs::path & input)
{
  if(state.dataset_edit_future.valid()) throw std::runtime_error("Wait for the sample edit to finish");
  if (state.live.Active() || state.loading_bag_source || state.folder_scan_future.valid())
    throw std::runtime_error("Disconnect live input or wait for loading before opening a file");
  if(state.example_removing || (state.example_dataset && state.example_dataset->Progress().Active()))
    throw std::runtime_error("Wait for the example operation to finish or cancel its download");
  auto path=input.filename()=="metadata.json" ? input.parent_path() : input;
  if((path.filename()=="points" || path.filename()=="pointcloud") && fs::is_regular_file(path.parent_path()/"metadata.json")) path=path.parent_path();
  const bool directory = fs::is_directory(path);
  const bool dataset = state.review_window || lidar_viewer::IsDatasetFile(path) ||
    (directory && fs::is_regular_file(path/"metadata.json"));
  if (directory && !dataset && !IsRos2BagInput(path) && !IsPcapCapture(path)) {
    state.folder_scan_future = std::async(std::launch::async, [path]() {
      const auto folder = fs::canonical(path);
      return ViewerState::FolderScanResult{folder, DiscoverBagSources(folder)};
    });
    state.opening_input_folder = true;
    state.ui_error.clear();
    return;
  }
  OpenInputSources(state, path, dataset ? std::vector<BagSource>{} : DiscoverBagSources(path), dataset, /*reload=*/true);
}

bool DatasetInputBusy(const ViewerState & state)
{
  return state.loading_bag_source || state.folder_scan_future.valid() || state.dataset_edit_future.valid() ||
    state.bag_picker.Active() || state.dataset_picker.Active();
}

void CompleteInputFolder(ViewerState & state)
{
  if (!state.opening_input_folder ||
      state.folder_scan_future.wait_for(std::chrono::seconds(0)) != std::future_status::ready) return;
  state.opening_input_folder = false;
  try {
    auto found = state.folder_scan_future.get();
    const bool dataset = found.sources.empty();
    if (!dataset) {
      found.sources = FilterBagSources(std::move(found.sources), state.hidden_sources);
      if (found.sources.empty())
        throw std::runtime_error("All recordings in this folder were removed from the source list. Use Restore removed or open a recording directly.");
    }
    OpenInputSources(state, found.folder, std::move(found.sources), dataset, /*reload=*/dataset);
  } catch (const std::exception & error) {
    state.ui_error = std::string("Input could not be opened: ") + error.what();
  }
}

void DropCallback(GLFWwindow * window, int count, const char ** paths)
{
  auto * state=static_cast<ViewerState *>(glfwGetWindowUserPointer(window));
  if (!state || count<1 || state->bag_topic_choice) return;
  try {
    if (count!=1) throw std::runtime_error("Drop one point cloud file, dataset folder or bag at a time");
    if (state->bag_picker.Active() || state->dataset_picker.Active()) return;
    OpenInputPath(*state,fs::u8path(paths[0]));
    state->open_data_panel=false;
  } catch (const std::exception & error) {state->ui_error=error.what();}
}

void CompleteBagPicker(ViewerState & state, GLFWwindow * window)
{
  try {
    const auto result = state.bag_picker.Poll();
    if (!result) return;
    glfwFocusWindow(window);
    // Native dialogs can hide the cursor without a GLFW motion event. Restore
    // its position so a second click at the same button works immediately.
    double cursor_x = 0, cursor_y = 0;
    glfwGetCursorPos(window, &cursor_x, &cursor_y);
    ImGui_ImplGlfw_CursorPosCallback(window, cursor_x, cursor_y);
    if (!result->error.empty()) throw std::runtime_error(result->error);
    if (result->path.empty()) return;  // Cancel leaves the current frame intact.
    OpenInputPath(state,result->path);
  } catch (const std::exception & error) {
    state.ui_error = std::string("Input could not be opened: ") + error.what();
  }
}

void CompleteDatasetPicker(ViewerState & state,GLFWwindow * window)
{
  try {
    const auto result=state.dataset_picker.Poll();if(!result) return;
    glfwFocusWindow(window);
    if(!result->error.empty()) throw std::runtime_error(result->error);
    if(!result->path.empty()) {
      const auto path=result->path.u8string();
      if(path.size()<state.dataset_review_path.size()) {state.dataset_review_path.fill(0);std::copy(path.begin(),path.end(),state.dataset_review_path.begin());}
      OpenInputPath(state,result->path);state.close_dataset_review=true;
    }
  } catch(const std::exception & error) {state.ui_error=error.what();}
}

void InspectDrivingExample(ViewerState & state)
{
  if(state.example_removing || state.example_pending || (state.example_dataset && state.example_dataset->Progress().Active()) || state.example_cache_kind==state.example_kind) return;
  if(!state.example_cache_worker) state.example_cache_worker=std::make_unique<lidar_viewer::BackgroundWorker>();
  const auto kind=state.example_kind;state.example_cache_kind=kind;state.example_cache_info={};
  state.example_cache_future=state.example_cache_worker->Submit([kind] {return ViewerState::ExampleCacheResult{kind,lidar_viewer::InspectExampleCache(kind)};});
}

void ClearDeletedExampleInput(ViewerState & state,const fs::path & directory)
{
  if(!state.frames.empty() && (state.loaded_source_path==directory ||
      state.frames.front().path.parent_path()==directory ||
      (state.frames.front().scan_timestamp_ns && state.frames.front().path.parent_path().parent_path()==directory))) {
    RememberObjectSettings(state);
    if(state.frame_reader) state.frame_reader->CancelPending();
    state.prefetch_future={};CancelGeometry(state);state.prefetched_index.reset();state.requested_frame.reset();
    state.manual_frame_target.reset();
    state.frame_cache.clear();state.frame_cache_order.clear();state.frames.clear();state.file_groups.clear();
    state.base_frame={};state.display_frame={};state.processed_frame={};state.processed_obstacles=0;state.frame_dirty=true;
    state.is_playing=false;state.timeline_dragging=false;state.current_index=0;state.current_file_group=0;state.seek_draft=0;
    state.ground_removed_count=0;state.visible_obstacles=0;state.exclusion_removed_count=0;
    state.ground_stage_ms.reset();state.clustering_stage_ms.reset();
    state.ground_average.Reset();state.object_average.Reset();state.clustering_average.Reset();
    state.clusters.clear();state.detections.clear();state.detector_input.reset();
    InvalidateDetectorFrame(state);
    ResetTracking(state, /*new_sequence=*/true);RebuildClusterBoxes(state);state.roi_renderer.vertices.clear();state.roi_renderer.dirty=true;
    state.status_points=0;state.status_ground=0;
    state.status_ground_average_ms=-1;state.status_object_average_ms=-1;state.status_processing_ms=0;state.status_roi_ms=0;
    state.processing_ms=0;state.roi_ms=0;state.input_fps_estimate.reset();state.current_bag_source.reset();
    state.loaded_source_path.clear();state.frame_load_error.clear();
    std::cout<<"Example unloaded | "<<directory.filename().u8string()<<std::endl;
  }
  for(std::size_t i=state.bag_sources.size();i-->0;) if(state.bag_sources[i].path==directory) {
    state.bag_sources.erase(state.bag_sources.begin()+static_cast<std::ptrdiff_t>(i));
    if(state.current_bag_source) {
      if(*state.current_bag_source==i) state.current_bag_source.reset();
      else if(*state.current_bag_source>i) --*state.current_bag_source;
    }
  }
  state.bag_durations.erase(directory);state.unavailable_sources.erase(directory);
  if(state.point_review) ClearDeletedExampleInput(*state.point_review,directory);
}

void DeleteDrivingExample(ViewerState & state)
{
  if(state.example_removing || state.loading_bag_source || state.export_future.valid() ||
      (state.example_dataset && state.example_dataset->Progress().Active())) return;
  const auto kind=state.example_kind;ClearDeletedExampleInput(state,lidar_viewer::DrivingExampleDirectory(kind));
  if(!state.example_cache_worker) state.example_cache_worker=std::make_unique<lidar_viewer::BackgroundWorker>();
  state.example_pending=false;state.example_dataset.reset();state.example_removing=true;
  state.example_cache_future=state.example_cache_worker->Submit([kind] {
    lidar_viewer::DeleteExampleCache(kind);return ViewerState::ExampleCacheResult{kind,{}};
  });
}

void StartDrivingExample(ViewerState & state,bool prepare_point_timing=false)
{
  if(state.example_removing || state.live.Active() || state.loading_bag_source || state.folder_scan_future.valid() || state.bag_picker.Active()) return;
  state.example_cache_kind.reset();
  if(state.example_dataset && state.example_dataset->Progress().Active()) return;
  if(!state.example_dataset || state.example_dataset->Definition().kind!=state.example_kind)
    state.example_dataset=std::make_unique<lidar_viewer::ExampleDataset>(state.example_kind);
  state.open_data_panel=true;
  try {if(state.example_dataset->Start(prepare_point_timing)) {state.example_pending=true;state.ui_error.clear();}}
  catch(const std::exception & error) {state.ui_error=error.what();}
}

void UpdateDrivingExample(ViewerState & state)
{
  if(state.example_cache_future.valid() && state.example_cache_future.wait_for(std::chrono::seconds(0))==std::future_status::ready) {
    try {
      const auto result=state.example_cache_future.get();
      if(state.example_cache_kind==result.kind) state.example_cache_info=result.info;
      if(state.example_removing) {
        state.example_cache_kind=result.kind;state.example_cache_info=result.info;
        SetTransientStatus(state,"Downloaded example deleted");std::cout<<"Example deleted | "<<lidar_viewer::DrivingExample(result.kind).id<<std::endl;
      }
    } catch(const std::exception & error) {state.example_cache_kind.reset();state.ui_error=error.what();}
    state.example_removing=false;
  }
  if(!state.example_dataset || !state.example_pending) return;
  const auto progress=state.example_dataset->Progress();
  if(progress.Active()) return;
  if(progress.stage==lidar_viewer::ExampleStage::Ready && state.dataset_edit_future.valid()) return;
  state.example_pending=false;
  if(progress.stage!=lidar_viewer::ExampleStage::Ready) return;
  try {
    const auto path=state.example_dataset->Directory();
    auto source=std::find_if(state.bag_sources.begin(),state.bag_sources.end(),[&](const auto & item){return item.path==path;});
    std::size_t index=static_cast<std::size_t>(source-state.bag_sources.begin());
    if(source==state.bag_sources.end()) state.bag_sources.push_back({path,state.example_dataset->Definition().title,{}, {}});
    OpenBagSource(state,index, /*reload=*/true);
    if(state.loading_bag_source) state.input_load_autoplay=true;
    state.open_data_panel=false;
    std::cout<<"Example ready | cached "<<progress.cached<<" / "<<progress.total_files<<std::endl;
  } catch(const std::exception & error) {state.open_data_panel=false;state.ui_error=std::string("Example could not be opened: ")+error.what();}
}

void CompleteBagLoad(ViewerState & state)
{
  if (!state.loading_bag_source || !state.bag_load_future.valid() ||
      state.bag_load_future.wait_for(std::chrono::seconds(0)) != std::future_status::ready) return;
  const auto selected = *state.loading_bag_source;
  bool committed=false;
  try {
    auto result = state.bag_load_future.get();
    if (state.input_load) state.input_load->CheckCancelled();
    if (!result.topic_options.empty()) {
      const auto & path = state.bag_sources[selected].path;
      const auto * active = !state.frames.empty() && state.loaded_source_path==path &&
        state.frames.front().format==InputFormat::Ros2Bag ? &state.frames.front() : nullptr;
      const auto preferred_topic = active ? active->bag_topic : state.bag_topic.empty() ? "/b2/points" : state.bag_topic;
      const auto preferred = std::find_if(result.topic_options.begin(),result.topic_options.end(),
        [&](const auto & topic) {return topic.name == preferred_topic;});
      const bool has_preferred = preferred != result.topic_options.end();
      const auto reference = !has_preferred ? 0 :
        static_cast<std::size_t>(preferred-result.topic_options.begin());
      state.bag_topic_choice = ViewerState::BagTopicChoice{path,
        std::move(result.topic_options),{},reference,state.input_load_autoplay};
      auto & choice = *state.bag_topic_choice;
      choice.selected.resize(choice.topics.size());
      choice.selected[reference] = true;
      if (active && has_preferred && active->bag_fusion) {
        const auto & topics = *active->bag_fusion->topics;
        for (std::size_t i = 0; i < choice.topics.size(); ++i) {
          choice.selected[i] = std::find(topics.begin(),topics.end(),choice.topics[i].name)!=topics.end();
        }
      }
      state.loading_bag_source.reset();
      state.input_load.reset();
      state.is_playing = state.input_load_previous_playing && !state.frames.empty();
      state.input_load_autoplay = false;
      return;
    }
    auto & staged=*result.prepared;
    if(!result.frames.empty() && result.frames.front().dataset_sample) state.dataset_tab_requested=true;
    state.dataset_fit_pending=true;
    state.dataset_list_index.reset();state.dataset_undo.clear();state.dataset_delete_requested.reset();state.dataset_restore_requested=false;
    const auto & profile=staged.dataset_profile;
    const bool change_profile=state.dataset_profile!=profile;
    const float ground_offset=result.ground_offset;
    // A packaged-task future can be discarded without waiting for old disk I/O.
    // The old job owns its handle and cannot insert into the replacement cache.
    if (state.frame_reader) state.frame_reader->CancelPending();
    state.prefetch_future={};
    CancelGeometry(state);
    state.prefetched_index.reset();
    state.requested_frame.reset();
    state.manual_frame_target.reset();
    state.frame_cache.clear();
    state.frame_cache_order.clear();
    state.frames = std::move(result.frames);
    ResetTracking(state, /*new_sequence=*/true);
    state.base_frame = std::move(result.first_frame);
    state.live_mode = false;
    state.live_has_frame = false;
    state.display_frame = std::move(staged.display_frame);
    state.detector_input=std::move(staged.detector_input);state.detector_yaw=staged.detector_yaw;
    state.detector_alignment=state.geometry_input_config;
    InvalidateDetectorFrame(state);
    state.processed_frame=std::move(staged.processed_frame);
    state.processed_obstacles=staged.processed_obstacles;
    state.processing_ms=staged.processing_ms; state.roi_ms=staged.roi_ms;
    state.ground_average=staged.ground_average;state.ground_stage_ms=staged.ground_stage_ms;state.object_average.Reset();
    state.clustering_average=staged.clustering_average;state.clustering_stage_ms=staged.clustering_stage_ms;
    state.ground_passes+=staged.ground_passes;state.ground_sequence=staged.ground_sequence;
    state.roi_pending=false; state.roi_gesture.active=false; state.roi_tool=ViewerState::RoiTool::Navigate;
    if (change_profile) {
      state.saved_roi=staged.saved_roi;state.saved_display_roi=staged.saved_display_roi;
      state.roi_history.Clear();state.display_roi_history.Clear();
      state.roi_purpose=staged.roi_purpose;
    }
    state.ground_removed_count = staged.ground_removed_count;
    state.visible_obstacles = staged.visible_obstacles;
    state.clusters = std::move(staged.clusters);
    state.detections = std::move(staged.detections);
    state.cluster_boxes.batches = std::move(staged.cluster_boxes.batches);
    state.cluster_boxes.dirty = true;
    state.frame_dirty = true;
    state.imu_level_result = std::move(staged.imu_level_result);
    state.roi = std::move(staged.roi);
    state.display_roi=std::move(staged.display_roi);state.display_roi_pending=false;
    state.selected_display_roi=staged.selected_display_roi;
    state.analysis_roi=std::move(staged.analysis_roi);state.applied_exclusions=std::move(staged.applied_exclusions);
    state.exclusion_removed_count=staged.exclusion_removed_count;
    state.selected_roi = staged.selected_roi;
    state.roi_frame = staged.roi_frame;
    RebuildRoiGeometry(state);
    if (change_profile) {
      state.calibration = staged.calibration;
      state.imu_level_enabled = staged.imu_level_enabled;
      state.imu_mount = staged.imu_mount;
      state.algorithm_config = staged.algorithm_config;
      state.object_method=staged.object_method;
      state.tracking_params=staged.tracking_params;
      state.ground_removal_enabled = staged.ground_removal_enabled;
      state.obstacle_height = staged.obstacle_height;
      state.ground_view=staged.ground_view;
      state.camera = staged.camera;
      if(!state.camera.has_saved_view && !state.frames.empty() && state.frames.front().dataset_sample &&
          state.camera.projection_mode==CameraState::ProjectionMode::View3D) {
        state.camera.yaw=-.8f;state.camera.pitch=.55f;
      }
      state.grid_settings = staged.grid_settings;
      state.grid.dirty = true;
      state.color_mode = staged.color_mode;
      state.height_color_min = staged.height_color_min;
      state.height_color_max = staged.height_color_max;
      state.loop_playback = staged.loop_playback;
    }
    state.current_index = 0;
    if(!state.frames.empty() && state.frames.front().dataset_sample) {
      const auto path=state.bag_sources[selected].path;
      state.dataset_opened_root=fs::is_regular_file(path) ? path.parent_path() : path;
      state.roi_tool=ViewerState::RoiTool::Navigate;
      const auto text=path.u8string();if(text.size()<state.dataset_review_path.size()) {state.dataset_review_path.fill(0);std::copy(text.begin(),text.end(),state.dataset_review_path.begin());}
    }
    state.current_bag_source = selected;
    state.loaded_source_path = state.bag_sources[selected].path;
    state.global_ground_offset = ground_offset;
    state.alignment_initialized = true;
    state.dataset_profile = profile;
    BuildFileGroups(state);
    if (state.frames.front().format == InputFormat::LidarPcap) {
      const auto duration = state.frames.back().bag_timestamp_ns - state.frames.front().bag_timestamp_ns;
      state.bag_durations.insert_or_assign(state.bag_sources[selected].path, FormatBagDuration(duration));
    }
    state.input_fps_estimate = EstimateInputFps(state);
    SyncPlaybackFpsToInput(state);
    state.current_playback_fps = 0;
    state.playback_measurement_advances = 0;
    state.playback_measurement_started_at = glfwGetTime();
    state.seek_draft = 0;
    state.fit_view_requested = !(lidar_viewer::IsDrivingExample(state.bag_sources[selected].path) && state.camera.has_saved_view);
    state.ui_error.clear();
    SetTransientStatus(state,state.input_load_autoplay ? "Example opened - ready to explore" : "Input opened - press Play to start");
    std::cout << (state.frames.front().format==InputFormat::Ros2Bag ? "Opened bag: " : "Opened point cloud: ")
              << state.bag_sources[selected].path << " | "
              << state.frames.size() << " frames" << std::endl;
    committed=true;
  } catch (const lidar_viewer::InputLoadCancelled &) {
    SetTransientStatus(state,"Opening canceled");
    std::cout << "Opening canceled; current input preserved" << std::endl;
    state.input_load_autoplay=state.input_load_previous_playing && !state.frames.empty();
  } catch (const std::exception & error) {
    state.ui_error = std::string("Input could not be opened: ") + error.what();
    std::cerr << state.ui_error << std::endl;
    state.input_load_autoplay=state.input_load_previous_playing && !state.frames.empty();
  }
  state.loading_bag_source.reset();
  state.input_load.reset();
  state.is_playing = state.input_load_autoplay;
  state.input_load_autoplay=false;
  if (committed) {
    if (UsesTerraSeg(state)) QueueGeometry(state,state.base_frame,{}, {},false);
    else ReleaseTerraSeg(state);
  }
}

fs::path DataFoldersConfigPath()
{
  return lidar_viewer::UserConfigurationDirectory()/"data_folders.cfg";
}

fs::path ExpandFolderPath(std::string path)
{
  if (path == "~" || path.rfind("~/", 0) == 0) {
    return lidar_viewer::UserHome()/fs::u8path(path.size()>2 ? path.substr(2) : "");
  }
  return fs::u8path(path);
}

void SetLivePaused(ViewerState & state, bool paused)
{
  if (!state.live.Active() || state.live_paused == paused) return;
  if (paused && !state.live_has_frame) return;
  state.live_paused = paused;
  // A newer live frame may already be on the geometry worker. Dropping its
  // future keeps the exact displayed scan frozen; the receiver still retains
  // the latest scan for resume. Same-frame settings jobs have no live sequence.
  if (paused && state.geometry_live_sequence) CancelGeometry(state);
  std::cout << "Live display " << (paused ? "paused" : "resumed") << " at frame "
            << state.live_display_sequence << " | receiver remains active" << std::endl;
}

void RefreshLiveStats(ViewerState & state)
{
  auto stats = state.live.Stats();
  if (!state.live_using_ros && state.live_stats.sensor_model == LidarModel::Auto && stats.sensor_model != LidarModel::Auto) {
    std::cout << "Direct LiDAR detected: " << lidar_viewer::DirectLidarModelName(stats.sensor_model)
              << " | " << stats.sensor_address << std::endl;
    state.live_source = std::string(lidar_viewer::DirectLidarModelName(stats.sensor_model)) + " | " + stats.sensor_address;
  }
  if (!state.live_using_ros && !stats.record_busy && stats.recorded_messages &&
      (state.live_stats.record_busy || state.live_stats.recording_path != stats.recording_path)) {
    // The native writer publishes the final filename on successful close, even after a queue drop.
    std::error_code error;
    if (fs::is_regular_file(stats.recording_path, error)) {
      state.live_saved_pcap = stats.recording_path;
      std::cout << "Saved LiDAR capture: " << stats.recording_path << std::endl;
    }
  }
  state.live_stats = std::move(stats);
}

void ConnectLive(ViewerState & state)
{
  if (state.live.Active() || state.loading_bag_source || state.bag_picker.Active() || state.folder_scan_future.valid()) return;
  if (state.live_select_ros) {
    state.live.Connect({state.live_points_topic.data(), state.live_imu_topic.data()});
    state.live_source = std::string("ROS 2 | ") + state.live_points_topic.data();
    state.live_route = std::string("PointCloud2 topic ") + state.live_points_topic.data();
  } else {
    if (state.live_udp_port < 0 || state.live_udp_port > 65535 || state.live_auxiliary_port < 0 || state.live_auxiliary_port > 65535)
      throw std::runtime_error("UDP ports must be 1 to 65535, or 0 for the model default");
    lidar_viewer::DirectLiveOptions options;
    options.model = state.live_sensor_model;
    options.udp_port = static_cast<std::uint16_t>(state.live_udp_port);
    options.auxiliary_port = static_cast<std::uint16_t>(state.live_auxiliary_port);
    options.sensor_ipv4 = state.live_sensor_ipv4.data();
    options.multicast_ipv4 = state.live_multicast_ipv4.data();
    options.calibration_file = ExpandFolderPath(state.live_calibration.data());
    state.live.ConnectDirect(options);
    state.live_source = std::string("Ethernet | ") + (options.model == LidarModel::Auto ? "Auto-detect" :
      lidar_viewer::DirectLidarModelName(options.model));
    if (options.udp_port) state.live_route = "UDP " + std::to_string(options.udp_port);
    else if (options.model == LidarModel::OusterOs) state.live_route = "UDP port from Ouster metadata";
    else if (options.model != LidarModel::Auto)
      state.live_route = "UDP " + std::to_string(lidar_viewer::DirectLidarDefaultPort(options.model));
    else if (!options.calibration_file.empty()) state.live_route = "UDP ports selected from calibration and model";
    else state.live_route = "UDP 2368, 7502, 6699, 56301";
    if (!options.sensor_ipv4.empty()) state.live_route += " from " + options.sensor_ipv4;
    if (!options.multicast_ipv4.empty()) state.live_route += " via multicast " + options.multicast_ipv4;
  }
  state.live_using_ros = state.live_select_ros;
  state.live_saved_pcap.clear();
  const std::string profile = state.live_using_ros ? "rosbag" : "direct-lidar";
  if (state.dataset_profile != profile) {
    if (!state.frames.empty() || state.live_mode) RememberObjectSettings(state);
    state.dataset_profile = profile;
    state.calibration = {};
    state.roi = {};
    state.imu_level_enabled = false;
    state.imu_mount = {};
    state.ground_removal_enabled = false;
    state.algorithm_config = lidar_viewer::LoadPipelineConfig(AlgorithmsConfigPath());
    LoadSettings(state);
    ApplyObjectSettings(state,state.session_object_settings);
    if (state.bag_sensor_height_override) state.calibration.z_m = *state.bag_sensor_height_override;
    if (state.imu_level_cli_override) state.imu_level_enabled = true;
  }
  if (!UsesTerraSeg(state)) ReleaseTerraSeg(state);
  if (state.frame_reader) state.frame_reader->CancelPending();
  state.prefetch_future={};
  CancelGeometry(state);
  state.prefetched_index.reset(); state.requested_frame.reset(); state.frame_cache.clear(); state.frame_cache_order.clear();
  state.manual_frame_target.reset();
  state.frames.clear(); state.file_groups.clear(); state.current_bag_source.reset();
  state.loaded_source_path.clear();state.frame_load_error.clear();
  ResetTracking(state, /*new_sequence=*/true);
  state.base_frame = {}; state.display_frame = {}; state.processed_frame={}; state.processed_obstacles=0;
  state.roi_gesture.active=false;state.roi_pending=false;state.display_roi_pending=false;
  state.roi_tool=ViewerState::RoiTool::Navigate;
  state.exclusion_removed_count=0;
  state.ground_average.Reset();state.object_average.Reset();state.clustering_average.Reset();
  state.ground_stage_ms.reset();state.clustering_stage_ms.reset();
  state.clusters.clear();state.detections.clear();state.detector_input.reset();
  InvalidateDetectorFrame(state);
  RebuildClusterBoxes(state);
  state.roi_renderer.vertices.clear(); state.roi_renderer.dirty = true;
  state.global_ground_offset = 0; state.alignment_initialized = true;
  state.current_index = 0; state.current_file_group = 0; state.seek_draft = 0;
  state.is_playing = false; state.timeline_dragging = false; state.ground_removed_count = 0; state.visible_obstacles = 0;
  state.live_mode = true; state.live_paused = false; state.live_has_frame = false; state.live_display_sequence = 0;
  state.live_stats = {};
  RefreshLiveStats(state);
  state.frame_dirty = true;
  state.ui_error.clear();
  if (state.live_using_ros) {
    std::cout << "Live connected: " << state.live_points_topic.data() << " | IMU " << state.live_imu_topic.data() << std::endl;
  } else {
    std::cout << "Direct LiDAR listening: " << lidar_viewer::DirectLidarModelName(state.live_sensor_model) << std::endl;
  }
}

void UpdateLiveFrame(ViewerState & state)
{
  if (!state.live_mode) return;
  RefreshLiveStats(state);
  if (!state.live_stats.connected || state.live_paused || GeometryPending(state) || DetectorFramePending(state)) return;
  auto next = state.live.TakeLatest();
  if (!next) return;
  try {
    if (state.async_geometry) {QueueGeometry(state,std::move(next->frame),{},next->sequence);return;}
    ApplyCalibration(state, &next->frame, 0);
    state.base_frame = std::move(next->frame);
    state.live_display_sequence = next->sequence;
    if (!state.live_has_frame) {
      state.fit_view_requested = true;
      std::cout << "Live first frame: " << state.DisplayedFrame().points.size() << " points" << std::endl;
    }
    state.live_has_frame = true;
  } catch (const std::exception & error) {
    state.ui_error = std::string("Live frame could not be processed: ") + error.what();
    SetLivePaused(state, true);
  }
}

fs::path NewLiveRecordingPath(const ViewerState & state)
{
  const auto folder = ExpandFolderPath(state.live_record_folder.data());
  if (folder.empty()) throw std::runtime_error("Choose a recording folder");
  const auto now = std::chrono::system_clock::now();
  const auto micros = std::chrono::duration_cast<std::chrono::microseconds>(now.time_since_epoch()).count();
  const std::time_t korea_time = std::chrono::system_clock::to_time_t(now) + 9 * 3600;
  const std::tm date = lidar_viewer::UtcTime(korea_time);
  std::ostringstream name;
  name << "sensors_" << std::put_time(&date, "%Y%m%d_%H%M%S_") << std::setfill('0') << std::setw(6) << micros % 1000000;
  return folder / name.str();
}

void ToggleLiveRecording(ViewerState & state)
{
  if (state.live_stats.record_busy) {
    state.live.StopRecording();
    std::cout << "Live recording: finalizing" << std::endl;
  } else {
    const auto destination = NewLiveRecordingPath(state);
    state.live.StartRecording(destination);
    state.live_saved_pcap.clear();
    std::cout << "Live recording: " << destination << std::endl;
  }
  RefreshLiveStats(state);
}

void BrowseFolder(ViewerState & state, const fs::path & folder)
{
  try {
    const auto canonical = fs::canonical(folder);
    if (!fs::is_directory(canonical)) throw std::runtime_error("Choose a directory");
    if (canonical.string().size() >= state.folder_path_input.size())
      throw std::runtime_error("Folder path is too long");
    std::vector<fs::path> children;
    std::error_code error;
    for (fs::directory_iterator it(canonical, fs::directory_options::skip_permission_denied, error), end;
         it != end; it.increment(error)) {
      if (error) break;
      if (it->is_directory(error) && it->path().filename().string().front() != '.') children.push_back(it->path());
      error.clear();
    }
    std::sort(children.begin(), children.end());
    state.browsing_folder = canonical;
    std::fill(state.folder_path_input.begin(), state.folder_path_input.end(), '\0');
    const auto text = canonical.string();
    std::copy(text.begin(), text.end(), state.folder_path_input.begin());
    state.folder_children = std::move(children);
    state.folder_error.clear();
  } catch (const std::exception & error) {
    state.folder_error = std::string("Folder could not be opened: ") + error.what();
  }
}

fs::path SettingsPath()
{
  return lidar_viewer::ProjectResourcePath(kSettingsFileName);
}

std::string DetectDatasetProfile(const fs::path & input_path)
{
  if(const auto * example=lidar_viewer::FindExampleAtPath(input_path)) return example->profile;
  if (IsPcapCapture(input_path)) return "direct-lidar";
  if(lidar_viewer::IsDatasetFile(input_path) || input_path.filename()=="metadata.json") return "dataset";
  if (IsRos2BagInput(input_path)) {
    return "rosbag";
  }
  const std::string path = input_path.string();
  if (path.find("gangnam") != std::string::npos ||
    path.find("2019_10_04") != std::string::npos)
  {
    return "gangnam";
  }
  if (path.find("2011_09_26") != std::string::npos ||
    path.find("kitti") != std::string::npos ||
    path.find("KITTI") != std::string::npos)
  {
    return "kitti";
  }
  if(fs::is_directory(input_path)) {
    for(const auto & entry:fs::directory_iterator(input_path,fs::directory_options::skip_permission_denied)) {
      if(lidar_viewer::IsDatasetFile(entry.path()) || entry.path().filename()=="metadata.json") return "dataset";
      if(entry.is_directory() && (fs::is_regular_file(entry.path()/"metadata.json") || fs::is_regular_file(entry.path()/"coord.npy"))) return "dataset";
    }
  }
  return "default";
}

fs::path ProfileSettingsPath(const std::string & profile)
{
#ifdef LIDAR_VIEWER_USER_SETTINGS
  return lidar_viewer::UserConfigurationDirectory()/"profiles"/(profile+".cfg");
#else
  return lidar_viewer::ProjectResourcePath(kProfilesDir) / (profile + ".cfg");
#endif
}

fs::path AlgorithmsConfigPath()
{
  return lidar_viewer::ProjectResourcePath(kAlgorithmsConfigPath);
}

void SaveSettings(ViewerState & state)
{
  if (state.applying_exclusions || !lidar_viewer::SameRoiExclusions(state.roi,state.applied_exclusions))
    throw std::runtime_error("Apply the edited ground ROI before saving the profile");
  for (const float value : {state.camera.point_size, state.camera.distance,
      state.calibration.yaw_deg, state.calibration.pitch_deg, state.calibration.roll_deg,
      state.calibration.z_m, state.grid_settings.spacing, state.grid_settings.thickness,
      state.height_color_min, state.height_color_max, state.ui_scale,
      state.camera.panorama.center_deg,state.camera.panorama.elevation_deg,state.camera.panorama.horizontal_fov,
      state.camera.panorama.vertical_fov,state.camera.panorama.range_max,
      state.imu_mount.roll_deg, state.imu_mount.pitch_deg, state.imu_mount.yaw_deg,state.tracking_params.max_missed_s}) {
    if (!std::isfinite(value)) throw std::runtime_error("Cannot save a non-finite setting");
  }
  for (const auto & value : {state.imu_mount.imu_frame, state.imu_mount.lidar_frame}) {
    if (value.find_first_of("\r\n") != std::string::npos || value.find('\0') != std::string::npos)
      throw std::runtime_error("Invalid IMU mount frame name");
  }
  const fs::path destination = ProfileSettingsPath(state.dataset_profile);
  std::error_code ec;
  fs::create_directories(destination.parent_path(), ec);
  if (ec) {
    throw std::system_error(ec, "Failed to create settings directory");
  }

  std::ostringstream out;
  out << std::setprecision(std::numeric_limits<float>::max_digits10);

  out << "profile=" << state.dataset_profile << '\n';
  out << "grid_enabled=" << (state.grid_settings.enabled ? 1 : 0) << '\n';
  out << "grid_spacing=" << state.grid_settings.spacing << '\n';
  out << "grid_thickness=" << state.grid_settings.thickness << '\n';
  out << "grid_count=" << state.grid_settings.count << '\n';
  out << "color_mode=" << state.color_mode << '\n';
  out << "height_color_min=" << state.height_color_min << '\n';
  out << "height_color_max=" << state.height_color_max << '\n';
  out << "loop_playback=" << (state.loop_playback ? 1 : 0) << '\n';
  CameraState camera_snapshot = state.camera;
  StoreCurrentProjectionView(camera_snapshot);

  out << "point_size=" << camera_snapshot.point_size << '\n';
  out << "ground_cell_size_m=" << state.algorithm_config.ground_removal.candidate_grid_cell_m << '\n';
  out << "ground_mode=" << state.algorithm_config.ground_removal.mode << '\n';
  out << "fugseg_num_segments=" << state.algorithm_config.ground_removal.fugseg_num_segments << '\n';
  out << "fugseg_bin_size_m=" << state.algorithm_config.ground_removal.fugseg_bin_size_m << '\n';
  out << "fugseg_inlier_threshold_m=" << state.algorithm_config.ground_removal.fugseg_inlier_threshold_m << '\n';
  out << "fugseg_max_slope_change_deg=" << state.algorithm_config.ground_removal.fugseg_max_slope_change_deg << '\n';
  out << "fugseg_max_gap_m=" << state.algorithm_config.ground_removal.fugseg_max_gap_m << '\n';
  out << "fugseg_horizontal_noise_deg=" << state.algorithm_config.ground_removal.fugseg_horizontal_noise_deg << '\n';
  out << "fugseg_vertical_noise_deg=" << state.algorithm_config.ground_removal.fugseg_vertical_noise_deg << '\n';
  out << "fugseg_range_noise_m=" << state.algorithm_config.ground_removal.fugseg_range_noise_m << '\n';
  out << "linefit_max_range_m=" << state.algorithm_config.ground_removal.linefit_max_range_m << '\n';
  out << "linefit_distance_threshold_m=" << state.algorithm_config.ground_removal.linefit_distance_threshold_m << '\n';
  out << "ground_use_cuda=" << state.algorithm_config.ground_removal.use_cuda << '\n';
  out << "gseg3d_ground_inlier_threshold_m=" << state.algorithm_config.ground_removal.gseg3d_ground_inlier_threshold_m << '\n';
  out << "gseg3d_cell_size_x_m=" << state.algorithm_config.ground_removal.gseg3d_cell_size_x_m << '\n';
  out << "gseg3d_cell_size_y_m=" << state.algorithm_config.ground_removal.gseg3d_cell_size_y_m << '\n';
  out << "gseg3d_cuda_seed_radius_m=" << state.algorithm_config.ground_removal.gseg3d_cuda_seed_radius_m << '\n';
  out << "gseg3d_cuda_cell_size_m=" << state.algorithm_config.ground_removal.gseg3d_cuda_cell_size_m << '\n';
  out << "gseg3d_ground_height_m=" << state.algorithm_config.ground_removal.gseg3d_ground_height_m << '\n';
  out << "gseg3d_max_ground_height_deviation_m=" << state.algorithm_config.ground_removal.gseg3d_max_ground_height_deviation_m << '\n';
  out << "patchwork_distance_threshold_m=" << state.algorithm_config.ground_removal.patchwork_distance_threshold_m << '\n';
  out << "patchwork_seed_threshold_m=" << state.algorithm_config.ground_removal.patchwork_seed_threshold_m << '\n';
  out << "max_ground_angle_deg=" << state.algorithm_config.ground_removal.max_ground_angle_deg << '\n';
  out << "final_distance_threshold_m=" << state.algorithm_config.ground_removal.final_distance_threshold_m << '\n';
  out << "projection_mode=" <<
    (camera_snapshot.projection_mode == CameraState::ProjectionMode::Panorama ? "panorama" :
      camera_snapshot.projection_mode == CameraState::ProjectionMode::View2D ? "2d" : "3d") << '\n';
  const auto & panorama=camera_snapshot.panorama;
  out<<"panorama_center_deg="<<panorama.center_deg<<'\n'<<"panorama_elevation_deg="<<panorama.elevation_deg<<'\n'
    <<"panorama_horizontal_fov="<<panorama.horizontal_fov<<'\n'<<"panorama_vertical_fov="<<panorama.vertical_fov<<'\n'
    <<"panorama_range_max="<<panorama.range_max<<'\n'<<"panorama_color_mode="<<panorama.color_mode<<'\n'
    <<"panorama_four_views="<<panorama.four_views<<'\n'
    <<"panorama_valid="<<panorama.initialized<<'\n';
  out << "camera_target_x=" << camera_snapshot.target.x << '\n';
  out << "camera_target_y=" << camera_snapshot.target.y << '\n';
  out << "camera_target_z=" << camera_snapshot.target.z << '\n';
  out << "camera_yaw_rad=" << camera_snapshot.yaw << '\n';
  out << "camera_pitch_rad=" << camera_snapshot.pitch << '\n';
  out << "camera_distance=" << camera_snapshot.distance << '\n';
  out << "camera_3d_target_x=" << camera_snapshot.saved_3d_view.target.x << '\n';
  out << "camera_3d_target_y=" << camera_snapshot.saved_3d_view.target.y << '\n';
  out << "camera_3d_target_z=" << camera_snapshot.saved_3d_view.target.z << '\n';
  out << "camera_3d_yaw_rad=" << camera_snapshot.saved_3d_view.yaw << '\n';
  out << "camera_3d_pitch_rad=" << camera_snapshot.saved_3d_view.pitch << '\n';
  out << "camera_3d_distance=" << camera_snapshot.saved_3d_view.distance << '\n';
  out << "camera_3d_valid=" << (camera_snapshot.saved_3d_view.valid ? 1 : 0) << '\n';
  out << "camera_2d_target_x=" << camera_snapshot.saved_2d_view.target.x << '\n';
  out << "camera_2d_target_y=" << camera_snapshot.saved_2d_view.target.y << '\n';
  out << "camera_2d_target_z=" << camera_snapshot.saved_2d_view.target.z << '\n';
  out << "camera_2d_yaw_rad=" << camera_snapshot.saved_2d_view.yaw << '\n';
  out << "camera_2d_pitch_rad=" << camera_snapshot.saved_2d_view.pitch << '\n';
  out << "camera_2d_distance=" << camera_snapshot.saved_2d_view.distance << '\n';
  out << "camera_2d_valid=" << (camera_snapshot.saved_2d_view.valid ? 1 : 0) << '\n';
  out << "ground_removal_enabled=" << (state.ground_removal_enabled ? 1 : 0) << '\n';
  out << "ground_view=" << GroundViewKey(state.ground_view) << '\n';
  out << "obstacle_height_enabled=" << state.obstacle_height.enabled << '\n';
  out << "obstacle_min_height_m=" << state.obstacle_height.range.minimum_m << '\n';
  out << "obstacle_max_height_m=" << state.obstacle_height.range.maximum_m << '\n';
  out << "obstacle_sensor_mount_m=";
  if (state.obstacle_height.sensor_mount_m) out << *state.obstacle_height.sensor_mount_m;
  else out << "auto";
  out << '\n';
  out << "clustering_enabled=" << (state.algorithm_config.clustering.enabled ? 1 : 0) << '\n';
  out << "clustering_mode=" << state.algorithm_config.clustering.mode << '\n';
  out << "clustering_tolerance_m=" << state.algorithm_config.clustering.tolerance_m << '\n';
  out << "clustering_vertical_gap_m=" << state.algorithm_config.clustering.max_vertical_gap_m << '\n';
  out << "detection_enabled=" << (state.algorithm_config.detection.enabled ? 1 : 0) << '\n';
  out << "detection_model=" << state.algorithm_config.detection.model << '\n';
  out << "detection_cpu_threads=" << state.algorithm_config.detection.cpu_threads << '\n';
  out << "detection_min_score=" << state.algorithm_config.detection.min_confidence << '\n';
  out << "detection_classes=" << state.algorithm_config.detection.classes << '\n';
  out << "object_method=" << state.object_method << '\n';
  out << "calibration_yaw_deg=" << state.calibration.yaw_deg << '\n';
  out << "calibration_pitch_deg=" << state.calibration.pitch_deg << '\n';
  out << "calibration_roll_deg=" << state.calibration.roll_deg << '\n';
  out << "calibration_z_m=" << state.calibration.z_m << '\n';
  out << "imu_level_enabled=" << state.imu_level_enabled << '\n';
  out << "imu_mount_confirmed=" << state.imu_mount.confirmed << '\n';
  out << "imu_mount_imu_frame=" << state.imu_mount.imu_frame << '\n';
  out << "imu_mount_lidar_frame=" << state.imu_mount.lidar_frame << '\n';
  out << "imu_mount_roll_deg=" << state.imu_mount.roll_deg << '\n';
  out << "imu_mount_pitch_deg=" << state.imu_mount.pitch_deg << '\n';
  out << "imu_mount_yaw_deg=" << state.imu_mount.yaw_deg << '\n';
  out << "imu_mount_auto_axes=" << state.imu_mount.auto_axes << '\n';
  out << "tracking_enabled=" << state.tracking_params.enabled << '\n';
  out << "tracking_max_missed_s=" << state.tracking_params.max_missed_s << '\n';
  out << "tracking_confirmation_hits=" << state.tracking_params.confirmation_hits << '\n';
  out << "tracking_show_trails=" << state.tracking_params.show_trails << '\n';
  out << "tracking_show_speed=" << state.tracking_params.show_speed << '\n';
  out << lidar_viewer::SerializeRoiSettings(state.roi);
  out << lidar_viewer::SerializeRoiSettings(state.display_roi,"display_roi_");
  if (!out) {
    throw std::runtime_error("Failed to serialize settings");
  }
  lidar_viewer::settings::AtomicWriteText(destination, out.str());
  state.saved_roi=state.roi;
  state.saved_display_roi=state.display_roi;
}

void LoadSettingsFile(ViewerState & state, const fs::path & path)
{
  std::ifstream in(path);
  if (!in) {
    return;
  }

  using lidar_viewer::settings::ParseFiniteFloat;
  using lidar_viewer::settings::ParseStrictInt;
  float height_min = state.height_color_min;
  float height_max = state.height_color_max;
  auto obstacle_range = state.obstacle_height.range;
  std::size_t line_number = 0;
  std::string line;
  std::string settings_text;
  while (std::getline(in, line)) {
    settings_text += line + '\n';
    ++line_number;
    const std::size_t eq = line.find('=');
    if (eq == std::string::npos) {
      continue;
    }
    const std::string key = line.substr(0, eq);
    const std::string value = line.substr(eq + 1);
    try {
      if (key == "grid_enabled") {
        state.grid_settings.enabled = (ParseStrictInt(value) != 0);
      } else if (key == "grid_spacing") {
        state.grid_settings.spacing = ParseFiniteFloat(value);
      } else if (key == "grid_thickness") {
        state.grid_settings.thickness = ParseFiniteFloat(value);
      } else if (key == "grid_count") {
        state.grid_settings.count = ParseStrictInt(value);
      } else if (key == "color_mode") {
        state.color_mode = std::clamp(ParseStrictInt(value), 0, 2);
      } else if (key == "height_color_min") {
        height_min = std::clamp(ParseFiniteFloat(value), -100.0f, 100.0f);
      } else if (key == "height_color_max") {
        height_max = std::clamp(ParseFiniteFloat(value), -100.0f, 100.0f);
      } else if (key == "ui_scale") {
        state.ui_scale = std::clamp(ParseFiniteFloat(value), 0.75f, 1.5f);
      } else if (key == "loop_playback") {
        state.loop_playback = ParseStrictInt(value) != 0;
      } else if (key == "point_size") {
        state.camera.point_size = std::clamp(ParseFiniteFloat(value), 1.0f, 8.0f);
      } else if (key == "ground_cell_size_m") {
        state.algorithm_config.ground_removal.candidate_grid_cell_m =
          std::clamp(ParseFiniteFloat(value), 0.1f, 5.0f);
      } else if (key == "ground_mode") {
        const auto mode = lidar_viewer::algorithms::NormalizeGroundMode(value);
        if (mode == "fast_grid" || mode == "gseg3d" || mode == "patchworkpp" ||
            mode == "patchwork_classic" || mode == "terraseg" || mode == "fugseg" || mode == "linefit" ||
            mode == "grid" || mode == "ransac")
          state.algorithm_config.ground_removal.mode = mode;
        else throw std::invalid_argument("Unknown ground segmentation method");
      } else if (key == "fugseg_num_segments") {
        state.algorithm_config.ground_removal.fugseg_num_segments=std::clamp(ParseStrictInt(value),30,720);
      } else if (key == "fugseg_bin_size_m") {
        state.algorithm_config.ground_removal.fugseg_bin_size_m=std::clamp(ParseFiniteFloat(value),0.25f,3.f);
      } else if (key == "fugseg_inlier_threshold_m") {
        state.algorithm_config.ground_removal.fugseg_inlier_threshold_m=std::clamp(ParseFiniteFloat(value),0.02f,0.5f);
      } else if (key == "fugseg_max_slope_change_deg") {
        state.algorithm_config.ground_removal.fugseg_max_slope_change_deg=std::clamp(ParseFiniteFloat(value),1.f,45.f);
      } else if (key == "fugseg_max_gap_m") {
        state.algorithm_config.ground_removal.fugseg_max_gap_m=std::clamp(ParseFiniteFloat(value),1.f,30.f);
      } else if (key == "fugseg_horizontal_noise_deg") {
        state.algorithm_config.ground_removal.fugseg_horizontal_noise_deg=std::clamp(ParseFiniteFloat(value),0.001f,1.f);
      } else if (key == "fugseg_vertical_noise_deg") {
        state.algorithm_config.ground_removal.fugseg_vertical_noise_deg=std::clamp(ParseFiniteFloat(value),0.001f,1.f);
      } else if (key == "fugseg_range_noise_m") {
        state.algorithm_config.ground_removal.fugseg_range_noise_m=std::clamp(ParseFiniteFloat(value),0.001f,0.5f);
      } else if (key == "linefit_max_range_m") {
        state.algorithm_config.ground_removal.linefit_max_range_m=std::clamp(ParseFiniteFloat(value),10.f,160.f);
      } else if (key == "linefit_distance_threshold_m") {
        state.algorithm_config.ground_removal.linefit_distance_threshold_m=std::clamp(ParseFiniteFloat(value),.02f,.5f);
      } else if (key == "ground_use_cuda") {
        state.algorithm_config.ground_removal.use_cuda = ParseStrictInt(value) != 0;
      } else if (key == "gseg3d_ground_inlier_threshold_m") {
        state.algorithm_config.ground_removal.gseg3d_ground_inlier_threshold_m =
          std::clamp(ParseFiniteFloat(value), .02f, 1.0f);
      } else if (key == "gseg3d_cell_size_x_m") {
        state.algorithm_config.ground_removal.gseg3d_cell_size_x_m =
          std::clamp(ParseFiniteFloat(value), 0.1f, 5.0f);
      } else if (key == "gseg3d_cell_size_y_m") {
        state.algorithm_config.ground_removal.gseg3d_cell_size_y_m =
          std::clamp(ParseFiniteFloat(value), 0.1f, 5.0f);
      } else if (key == "gseg3d_cuda_seed_radius_m") {
        state.algorithm_config.ground_removal.gseg3d_cuda_seed_radius_m =
          std::clamp(ParseFiniteFloat(value), 1.f, 160.f);
      } else if (key == "gseg3d_cuda_cell_size_m") {
        state.algorithm_config.ground_removal.gseg3d_cuda_cell_size_m =
          std::clamp(ParseFiniteFloat(value), 0.1f, 5.0f);
      } else if (key=="gseg3d_ground_height_m") {
        state.algorithm_config.ground_removal.gseg3d_ground_height_m=std::clamp(ParseFiniteFloat(value),-5.f,5.f);
      } else if (key=="gseg3d_max_ground_height_deviation_m") {
        state.algorithm_config.ground_removal.gseg3d_max_ground_height_deviation_m=std::clamp(ParseFiniteFloat(value),.01f,1.f);
      } else if (key=="patchwork_distance_threshold_m") {
        state.algorithm_config.ground_removal.patchwork_distance_threshold_m=std::clamp(ParseFiniteFloat(value),.02f,.5f);
      } else if (key=="patchwork_seed_threshold_m") {
        state.algorithm_config.ground_removal.patchwork_seed_threshold_m=std::clamp(ParseFiniteFloat(value),.02f,.5f);
      } else if (key=="max_ground_angle_deg") {
        state.algorithm_config.ground_removal.max_ground_angle_deg=std::clamp(ParseFiniteFloat(value),1.f,45.f);
      } else if (key=="final_distance_threshold_m") {
        state.algorithm_config.ground_removal.final_distance_threshold_m=std::clamp(ParseFiniteFloat(value),.02f,.5f);
      } else if (key == "projection_mode") {
        state.camera.projection_mode =
          value=="panorama" ? CameraState::ProjectionMode::Panorama :
          (value == "2d") ? CameraState::ProjectionMode::View2D : CameraState::ProjectionMode::View3D;
      } else if(key=="panorama_center_deg") {state.camera.panorama.center_deg=lidar_viewer::WrapDegrees(ParseFiniteFloat(value));
      } else if(key=="panorama_elevation_deg") {state.camera.panorama.elevation_deg=std::clamp(ParseFiniteFloat(value),-90.f,90.f);
      } else if(key=="panorama_horizontal_fov") {state.camera.panorama.horizontal_fov=std::clamp(ParseFiniteFloat(value),2.f,360.f);
      } else if(key=="panorama_vertical_fov") {state.camera.panorama.vertical_fov=std::clamp(ParseFiniteFloat(value),2.f,180.f);
      } else if(key=="panorama_range_max") {state.camera.panorama.range_max=std::clamp(ParseFiniteFloat(value),.1f,1000.f);
      } else if(key=="panorama_color_mode") {state.camera.panorama.color_mode=std::clamp(ParseStrictInt(value),0,1);
      } else if(key=="panorama_four_views") {state.camera.panorama.four_views=ParseStrictInt(value)!=0;
      } else if(key=="panorama_valid") {state.camera.panorama.initialized=ParseStrictInt(value)!=0;
      } else if (key == "camera_target_x") {
        state.camera.target.x = ParseFiniteFloat(value);
        state.camera.has_saved_view = true;
      } else if (key == "camera_target_y") {
        state.camera.target.y = ParseFiniteFloat(value);
        state.camera.has_saved_view = true;
      } else if (key == "camera_target_z") {
        state.camera.target.z = ParseFiniteFloat(value);
        state.camera.has_saved_view = true;
      } else if (key == "camera_yaw_rad") {
        state.camera.yaw = ParseFiniteFloat(value);
        state.camera.has_saved_view = true;
      } else if (key == "camera_pitch_rad") {
        state.camera.pitch = std::clamp(ParseFiniteFloat(value), -1.5707f, 1.5707f);
        state.camera.has_saved_view = true;
      } else if (key == "camera_distance") {
        state.camera.distance = lidar_viewer::TopViewHalfHeight(ParseFiniteFloat(value));
        state.camera.has_saved_view = true;
      } else if (key == "camera_3d_target_x") {
        state.camera.saved_3d_view.target.x = ParseFiniteFloat(value);
      } else if (key == "camera_3d_target_y") {
        state.camera.saved_3d_view.target.y = ParseFiniteFloat(value);
      } else if (key == "camera_3d_target_z") {
        state.camera.saved_3d_view.target.z = ParseFiniteFloat(value);
      } else if (key == "camera_3d_yaw_rad") {
        state.camera.saved_3d_view.yaw = ParseFiniteFloat(value);
      } else if (key == "camera_3d_pitch_rad") {
        state.camera.saved_3d_view.pitch = std::clamp(ParseFiniteFloat(value), -1.5707f, 1.5707f);
      } else if (key == "camera_3d_distance") {
        state.camera.saved_3d_view.distance = std::clamp(ParseFiniteFloat(value), 1.0f, 5000.0f);
      } else if (key == "camera_3d_valid") {
        state.camera.saved_3d_view.valid = (ParseStrictInt(value) != 0);
      } else if (key == "camera_2d_target_x") {
        state.camera.saved_2d_view.target.x = ParseFiniteFloat(value);
      } else if (key == "camera_2d_target_y") {
        state.camera.saved_2d_view.target.y = ParseFiniteFloat(value);
      } else if (key == "camera_2d_target_z") {
        state.camera.saved_2d_view.target.z = ParseFiniteFloat(value);
      } else if (key == "camera_2d_yaw_rad") {
        state.camera.saved_2d_view.yaw = ParseFiniteFloat(value);
      } else if (key == "camera_2d_pitch_rad") {
        state.camera.saved_2d_view.pitch = std::clamp(ParseFiniteFloat(value), -1.5707f, 1.5707f);
      } else if (key == "camera_2d_distance") {
        state.camera.saved_2d_view.distance = lidar_viewer::TopViewHalfHeight(ParseFiniteFloat(value));
      } else if (key == "camera_2d_valid") {
        state.camera.saved_2d_view.valid = (ParseStrictInt(value) != 0);
      } else if (key == "ground_removal_enabled") {
        state.ground_removal_enabled = (ParseStrictInt(value) != 0);
      } else if (key=="ground_view") {
        if (value=="all") state.ground_view=ViewerState::GroundView::All;
        else if (value=="ground") state.ground_view=ViewerState::GroundView::Ground;
        else if (value=="obstacles") state.ground_view=ViewerState::GroundView::Obstacles;
        else throw std::invalid_argument("Unknown ground display mode");
      } else if (key=="obstacle_height_enabled") {
        state.obstacle_height.enabled = ParseStrictInt(value) != 0;
      } else if (key=="obstacle_min_height_m") {
        obstacle_range.minimum_m = std::clamp(ParseFiniteFloat(value),0.f,50.f);
      } else if (key=="obstacle_max_height_m") {
        obstacle_range.maximum_m = std::clamp(ParseFiniteFloat(value),0.f,50.f);
      } else if (key=="obstacle_sensor_mount_m") {
        if (value=="auto") state.obstacle_height.sensor_mount_m.reset();
        else state.obstacle_height.sensor_mount_m = std::clamp(ParseFiniteFloat(value),0.f,20.f);
      } else if (key == "clustering_enabled") {
        state.algorithm_config.clustering.enabled = (ParseStrictInt(value) != 0);
      } else if (key == "clustering_mode") {
        if (value!="euclidean" && value!="euclidean_3d") throw std::invalid_argument("Unknown cluster mode");
        state.algorithm_config.clustering.mode=value;
      } else if (key == "clustering_tolerance_m") {
        state.algorithm_config.clustering.tolerance_m=std::clamp(ParseFiniteFloat(value),.1f,1.5f);
      } else if (key == "clustering_vertical_gap_m") {
        state.algorithm_config.clustering.max_vertical_gap_m=std::clamp(ParseFiniteFloat(value),.1f,2.5f);
      } else if (key == "detection_enabled") {
        state.algorithm_config.detection.enabled = (ParseStrictInt(value) != 0);
      } else if (key == "detection_model") {
        if (!lidar_viewer::algorithms::IsDetectorModel(value)) throw std::invalid_argument("Unknown detector model");
        state.algorithm_config.detection.model=value;state.detector_model_loaded=true;
      } else if(key=="detection_cpu_threads") {
        state.algorithm_config.detection.cpu_threads=std::clamp(lidar_viewer::settings::ParseStrictInt(value),0,64);
      } else if (key == "detection_min_score") {
        state.algorithm_config.detection.min_confidence=std::clamp(ParseFiniteFloat(value),.1f,1.f);
      } else if (key == "detection_classes") {
        const int mask=ParseStrictInt(value);
        if (mask<0 || mask>31) throw std::invalid_argument("Invalid detection classes");
        state.algorithm_config.detection.classes=static_cast<std::uint32_t>(mask);
      } else if (key == "object_method") {
        const int method=ParseStrictInt(value);
        if (method<0 || static_cast<std::size_t>(method)>=kObjectModels.size())
          throw std::invalid_argument("Unknown object method");
        state.object_method=method;
      } else if (key == "calibration_yaw_deg") {
        state.calibration.yaw_deg = std::clamp(ParseFiniteFloat(value), -180.0f, 180.0f);
      } else if (key == "calibration_pitch_deg") {
        state.calibration.pitch_deg = std::clamp(ParseFiniteFloat(value), -180.0f, 180.0f);
      } else if (key == "calibration_roll_deg") {
        state.calibration.roll_deg = std::clamp(ParseFiniteFloat(value), -180.0f, 180.0f);
      } else if (key == "calibration_z_m") {
        state.calibration.z_m = std::clamp(ParseFiniteFloat(value), -5.0f, 5.0f);
      } else if (key == "imu_level_enabled") {
        state.imu_level_enabled = ParseStrictInt(value) != 0;
      } else if (key=="tracking_enabled") {
        state.tracking_params.enabled=ParseStrictInt(value)!=0;
      } else if (key=="tracking_max_missed_s") {
        state.tracking_params.max_missed_s=std::clamp(ParseFiniteFloat(value),.1f,2.f);
      } else if (key=="tracking_confirmation_hits") {
        state.tracking_params.confirmation_hits=std::clamp(ParseStrictInt(value),1,10);
      } else if (key=="tracking_show_trails") {
        state.tracking_params.show_trails=ParseStrictInt(value)!=0;
      } else if (key=="tracking_show_speed") {
        state.tracking_params.show_speed=ParseStrictInt(value)!=0;
      } else if (key=="imu_mount_auto_axes") {
        state.imu_mount.auto_axes=ParseStrictInt(value)!=0;
      } else if (key == "imu_mount_confirmed") {
        state.imu_mount.confirmed = ParseStrictInt(value) != 0;
      } else if (key == "imu_mount_imu_frame") {
        state.imu_mount.imu_frame = value;
      } else if (key == "imu_mount_lidar_frame") {
        state.imu_mount.lidar_frame = value;
      } else if (key == "imu_mount_roll_deg") {
        state.imu_mount.roll_deg = std::clamp(ParseFiniteFloat(value), -180.0f, 180.0f);
      } else if (key == "imu_mount_pitch_deg") {
        state.imu_mount.pitch_deg = std::clamp(ParseFiniteFloat(value), -180.0f, 180.0f);
      } else if (key == "imu_mount_yaw_deg") {
        state.imu_mount.yaw_deg = std::clamp(ParseFiniteFloat(value), -180.0f, 180.0f);
      }
    } catch (const std::exception & error) {
      std::cerr << "Ignoring invalid setting '" << key << "' at " << path << ':'
                << line_number << ": " << error.what() << '\n';
    }
  }

  if (height_max - height_min > 1e-3f) {
    state.height_color_min = height_min;
    state.height_color_max = height_max;
  } else {
    std::cerr << "Ignoring invalid height color range in " << path << '\n';
  }
  if (obstacle_range.Valid()) state.obstacle_height.range = obstacle_range;
  else std::cerr << "Ignoring invalid obstacle height range in " << path << '\n';
  if (in.bad()) {
    std::cerr << "Failed to completely read settings file " << path << '\n';
  }

  if (!in.bad()) {
    try { state.roi = lidar_viewer::ParseRoiSettings(settings_text, state.roi); }
    catch (const std::exception & error) {
      std::cerr << "Ignoring invalid ROI settings in " << path << ": " << error.what() << '\n';
    }
    try {state.display_roi=lidar_viewer::ParseRoiSettings(settings_text,state.display_roi,"display_roi_");}
    catch (const std::exception & error) {
      std::cerr << "Ignoring invalid display ROI settings in " << path << ": " << error.what() << '\n';
    }
  }
  MarkGridDirty(state);
}

void LoadSettings(ViewerState & state)
{
  const auto app_scale=state.ui_scale;
  if(const auto * example=lidar_viewer::FindExampleProfile(state.dataset_profile)) {
    state.calibration=example->default_alignment;
    if(example->default_ground_z) state.algorithm_config.ground_removal.gseg3d_ground_height_m=*example->default_ground_z;
  }
  state.display_roi={};state.selected_display_roi=0;state.display_roi_pending=false;
  state.detector_model_loaded=false;
  state.obstacle_height={};
  state.ground_view=ViewerState::GroundView::All;
#ifdef LIDAR_VIEWER_USER_SETTINGS
  LoadSettingsFile(state,lidar_viewer::ProjectResourcePath(kProfilesDir)/(state.dataset_profile+".cfg"));
#endif
  if (state.dataset_profile == "default") {
    LoadSettingsFile(state, SettingsPath());
  }
  LoadSettingsFile(state, ProfileSettingsPath(state.dataset_profile));
  state.camera.distance=std::clamp(state.camera.distance,
    state.camera.projection_mode==CameraState::ProjectionMode::View2D ? lidar_viewer::kMinTopViewHalfHeight : 1.f,5000.f);
  lidar_viewer::ClampPanorama(state.camera.panorama);
  // Old tiny profiles stored uncalibrated scores without a model identity.
  // Preserve explicitly saved model thresholds; migrate legacy defaults only.
  if (!state.detector_model_loaded && state.algorithm_config.detection.model=="short_range")
    state.algorithm_config.detection.min_confidence=std::max(.5f,state.algorithm_config.detection.min_confidence);
  if (kObjectModels[state.object_method])
    state.object_method=ObjectMethodForModel(state.algorithm_config.detection.model);
  state.roi=lidar_viewer::GroundExclusionRoi(std::move(state.roi));
  state.saved_display_roi=state.display_roi;state.display_roi_history.Clear();
  state.roi_purpose=state.display_roi.enabled ? ViewerState::RoiPurpose::Display : ViewerState::RoiPurpose::Ground;
  state.saved_roi=state.roi; state.roi_history.Clear();
  state.analysis_roi=state.roi;
  state.applied_exclusions=state.roi;
  if (state.app_settings_loaded) state.ui_scale=app_scale;
  if (state.detector_cli_override) state.algorithm_config.detection.enabled=true;
  if (state.ground_view==ViewerState::GroundView::Ground ||
      (state.ground_view==ViewerState::GroundView::Obstacles && !state.obstacle_height.enabled)) {
    state.ground_removal_enabled=true;
  }
}


void LoadAppSettings(ViewerState & state)
{
  try {
    std::ifstream file(lidar_viewer::UserConfigurationDirectory()/"app_settings.cfg");
    std::string line;
    while (std::getline(file,line)) {
      if (line.rfind("ui_scale=",0)==0)
        state.ui_scale=std::clamp(lidar_viewer::settings::ParseFiniteFloat(line.substr(9)),.75f,1.5f);
      else if (line.rfind("inspector_width=",0)==0)
        state.inspector_width=std::clamp(lidar_viewer::settings::ParseFiniteFloat(line.substr(16)),280.f,520.f);
      else if (line=="theme=light" || line=="theme=dark")
        ui::ApplicationTheme()=line=="theme=light" ? ui::Theme::Light : ui::Theme::Dark;
    }
  } catch (const std::exception & error) {state.app_settings_error=error.what();}
  state.app_settings_loaded=true;
}

void SaveAppSettings(ViewerState & state)
{
  try {
    const auto folder=lidar_viewer::UserConfigurationDirectory();fs::create_directories(folder);
    lidar_viewer::settings::AtomicWriteText(folder/"app_settings.cfg","ui_scale="+std::to_string(state.ui_scale)+
      "\ninspector_width="+std::to_string(state.inspector_width)+"\ntheme="+ui::ThemeName()+"\n");
    state.app_settings_dirty=false;state.app_settings_error.clear();
  } catch (const std::exception & error) {state.app_settings_error=error.what();}
}

void AdvanceFrame(ViewerState & state, int direction)
{
  if (state.live_mode || state.file_groups.empty() || state.loading_bag_source) return;
  const auto & group = CurrentFileGroup(state);
  const auto index=state.requested_frame.value_or(state.geometry_index.value_or(state.current_index));
  if (group.first_index == group.last_index || index < group.first_index || index > group.last_index) return;
  if (direction > 0) {
    if (index < group.last_index || state.loop_playback) TryLoadFrame(state, NextGroupFrame(group, index));
  } else {
    if (index > group.first_index || state.loop_playback)
      TryLoadFrame(state, index == group.first_index ? group.last_index : index - 1);
  }
}

bool AdvancePlayback(ViewerState & state, bool detector_result_ready)
{
  if (!state.is_playing || state.dataset_edit_future.valid() || state.timeline_dragging ||
      state.requested_frame || state.file_groups.empty() || GeometryPending(state) ||
      DetectorFramePending(state) || detector_result_ready) {
    return false;
  }
  const auto & group = CurrentFileGroup(state);
  if (group.first_index == group.last_index ||
      (state.current_index == group.last_index && !state.loop_playback)) {
    state.is_playing = false;
    return false;
  }
  const double now = glfwGetTime();
  const double interval = 1.0 / std::max(0.1, state.playback_fps);
  const double due = state.last_frame_advance_time + interval;
  if (now < due) return false;
  const auto previous = state.current_index;
  TryLoadFrame(state, NextGroupFrame(group, previous), FrameRequestOrigin::Playback);
  // Preserve the fractional delay from the render tick. Rebase after a long
  // stall so slow disk reads or inference cannot trigger catch-up playback.
  if (state.is_playing) state.last_frame_advance_time = now - due < interval ? due : now;
  return state.current_index != previous;
}

void CancelAutomaticAdvance(ViewerState & state)
{
  // Pause freezes autoplay but still lets an explicit seek or an ROI Apply finish.
  if (state.requested_frame != state.manual_frame_target) state.requested_frame.reset();
  if (state.geometry_index && state.geometry_index != state.manual_frame_target && !state.applying_exclusions)
    CancelGeometry(state);
}

void TogglePlayback(ViewerState & state)
{
  if (state.roi_gesture.active) {
    if (state.live_mode) state.roi_gesture.resume_live=!state.roi_gesture.resume_live;
    else state.roi_gesture.resume_playback=!state.roi_gesture.resume_playback;
    return;
  }
  if (state.live_mode) {SetLivePaused(state,!state.live_paused);return;}
  if (state.file_groups.empty() || state.loading_bag_source) return;
  const auto & group = CurrentFileGroup(state);
  if (group.first_index == group.last_index) return;
  state.is_playing=!state.is_playing;
  if (!state.is_playing) {
    CancelAutomaticAdvance(state);
  } else if (state.current_index == group.last_index && !state.requested_frame && !state.geometry_index) {
    TryLoadFrame(state, group.first_index, FrameRequestOrigin::Playback);
  }
  state.last_frame_advance_time=glfwGetTime();
}

void HandlePlaybackShortcuts(ViewerState & state)
{
  // Window focus alone must not swallow transport keys. ImGui routing owns
  // them so a focused button/checkbox cannot also activate on the same Space.
  // Active text editors and popup navigation keep their normal keyboard input.
  if (state.loading_bag_source || state.bag_picker.Active() || ImGui::GetIO().WantTextInput ||
      ImGui::IsPopupOpen(nullptr,ImGuiPopupFlags_AnyPopup)) return;
  constexpr auto flags=ImGuiInputFlags_RouteGlobal|ImGuiInputFlags_RouteOverFocused;
  if (ImGui::Shortcut(ImGuiKey_Space,flags)) TogglePlayback(state);
  for (const auto & step:std::array<std::pair<ImGuiKey,int>,4>{{
      {ImGuiKey_RightArrow,1},{ImGuiKey_N,1},{ImGuiKey_LeftArrow,-1},{ImGuiKey_P,-1}}})
    if (ImGui::Shortcut(step.first,flags|ImGuiInputFlags_Repeat)) AdvanceFrame(state,step.second);
}

bool PointerInScene(GLFWwindow *, const ViewerState & state)
{
  const auto & studio = state.studio_parent ? *state.studio_parent : state;
  if (studio.page == StudioPage::Mapping || studio.page == StudioPage::Training) return false;
  // Use the position from the most recent motion event. A native pointer query
  // can already be ahead of a queued mouse-down when processing a busy frame.
  const double x=state.camera.last_x, y=state.camera.last_y;
  const auto & rect = state.ui_layout.viewport;
  return x >= rect.x && x < rect.x + rect.w && y >= rect.y && y < rect.y + rect.h;
}

void FreezeForRoi(ViewerState & state)
{
  state.is_playing=false;CancelAutomaticAdvance(state);SetLivePaused(state,true);
}

void FinishRoiGesture(ViewerState & state, bool cancel);

void SelectStudioPage(ViewerState & state, StudioPage page)
{
  auto & studio = state.studio_parent ? *state.studio_parent : state;
  if (studio.page == page) return;
  if (state.roi_gesture.active) FinishRoiGesture(state,true);
  studio.page = page;
  if (page != StudioPage::Scans) studio.open_benchmark = false;
}

void SelectRoiTool(ViewerState & state, ViewerState::RoiTool tool)
{
  if (state.roi_gesture.active) FinishRoiGesture(state,true);
  state.roi_tool=tool;
  if (tool!=ViewerState::RoiTool::Navigate) {
    SetProjectionMode(state,CameraState::ProjectionMode::View2D);
    state.roi_tab_requested=true;
    if (tool==ViewerState::RoiTool::Draw && !EditedRoi(state).boxes.empty()) {
      const auto & selected=EditedRoi(state).boxes[SelectedRoi(state)];
      state.roi_new_z=selected.center.z;state.roi_new_height=selected.size.z;
    }
  }
}

void FinishRoiGesture(ViewerState & state, bool cancel)
{
  if (!state.roi_gesture.active) return;
  if (state.roi_tool==ViewerState::RoiTool::Draw && !EditedRoi(state).boxes.empty()) {
    const auto & box=EditedRoi(state).boxes[SelectedRoi(state)];
    if (box.size.x<.1f || box.size.y<.1f) cancel=true;
  }
  if (cancel) EditedRoi(state)=state.roi_gesture.before;
  else if (!lidar_viewer::SameRoi(state.roi_gesture.before,EditedRoi(state))) EditedRoiHistory(state).Record(state.roi_gesture.before);
  state.roi_gesture.active=false; MarkRoiPending(state); state.roi_reveal_selection=true;
  state.is_playing=state.roi_gesture.resume_playback;
  if (state.roi_gesture.resume_live) SetLivePaused(state,false);
  if (SelectedRoi(state)>=EditedRoi(state).boxes.size()) SelectedRoi(state)=EditedRoi(state).boxes.empty() ? 0 : EditedRoi(state).boxes.size()-1;
  RebuildRoiGeometry(state);
  if (state.roi_tool==ViewerState::RoiTool::Draw) state.roi_tool=ViewerState::RoiTool::Move;
}

std::optional<Vec3> RoiPointerPoint(const ViewerState & state, double x, double y, float z)
{
  const auto & view=state.ui_layout.viewport;
  if (view.w<1 || view.h<1) return {};
  return lidar_viewer::RoiPointFromTopView(static_cast<float>(2*(x-view.x)/view.w-1),
    static_cast<float>(1-2*(y-view.y)/view.h),view.w/view.h,lidar_viewer::TopViewHalfHeight(state.camera.distance),
    state.camera.target,state.camera.yaw,state.roi_frame,z);
}

void DuplicateSelectedRoi(ViewerState & state)
{
  if (EditedRoi(state).boxes.empty() || EditedRoi(state).boxes.size()>=lidar_viewer::kMaxRoiBoxes) return;
  auto copy=lidar_viewer::DuplicateRoi(EditedRoi(state).boxes[SelectedRoi(state)],EditedRoi(state));
  EditedRoiHistory(state).Record(EditedRoi(state)); EditedRoi(state).boxes.push_back(std::move(copy));
  SelectedRoi(state)=EditedRoi(state).boxes.size()-1; MarkRoiPending(state); state.roi_reveal_selection=true;
}

void DeleteSelectedRoi(ViewerState & state)
{
  auto & boxes=EditedRoi(state).boxes;
  if (SelectedRoi(state)>=boxes.size()) return;
  EditedRoiHistory(state).Record(EditedRoi(state));
  boxes.erase(boxes.begin()+static_cast<std::ptrdiff_t>(SelectedRoi(state)));
  // Keep the next row selected; only step back when deleting the last row.
  SelectedRoi(state)=boxes.empty() ? 0 : std::min(SelectedRoi(state),boxes.size()-1);
  state.roi_numeric_edit=false;state.roi_reveal_selection=true;
  MarkRoiPending(state);
}

void RestoreRoiHistory(ViewerState & state, bool redo)
{
  if (state.roi_gesture.active) {FinishRoiGesture(state,true); return;}
  if (redo ? EditedRoiHistory(state).Redo(EditedRoi(state)) : EditedRoiHistory(state).Undo(EditedRoi(state))) {
    SelectedRoi(state)=EditedRoi(state).boxes.empty() ? 0 : std::min(SelectedRoi(state),EditedRoi(state).boxes.size()-1);
    MarkRoiPending(state); state.roi_numeric_edit=false; state.roi_reveal_selection=true;
    RebuildRoiGeometry(state);
  }
}

struct RoiHandlePoint {ImVec2 screen; int x, y; bool rotate{false};};

ImVec2 RoiScreenPoint(const ViewerState & state, Vec3 raw)
{
  const auto p=state.roi_frame.Transform(raw)-state.camera.target;
  const auto & v=state.ui_layout.viewport;
  const float pixels=v.h/(2*lidar_viewer::TopViewHalfHeight(state.camera.distance));
  const float c=std::cos(state.camera.yaw),s=std::sin(state.camera.yaw);
  return {v.x+v.w*.5f+(p.x*c+p.y*s)*pixels,v.y+v.h*.5f-(-p.x*s+p.y*c)*pixels};
}

std::vector<RoiHandlePoint> RoiHandlePoints(const ViewerState & state)
{
  if (state.roi_tool!=ViewerState::RoiTool::Move || EditedRoi(state).boxes.empty() ||
      state.camera.projection_mode!=CameraState::ProjectionMode::View2D) return {};
  const auto & box=EditedRoi(state).boxes[SelectedRoi(state)];
  if(!box.enabled || !EditedRoi(state).show_boxes) return {};
  const float a=box.yaw_deg*kPi/180.f,c=std::cos(a),s=std::sin(a);
  std::vector<RoiHandlePoint> result;
  for (const auto axes : {std::array<int,2>{-1,-1},{0,-1},{1,-1},{1,0},{1,1},{0,1},{-1,1},{-1,0}}) {
    const float x=axes[0]*box.size.x*.5f,y=axes[1]*box.size.y*.5f;
    result.push_back({RoiScreenPoint(state,box.center+Vec3{x*c-y*s,x*s+y*c,0}),axes[0],axes[1]});
  }
  const auto center=RoiScreenPoint(state,box.center),edge=result[5].screen;
  const float dx=edge.x-center.x,dy=edge.y-center.y,length=std::max(1.f,std::hypot(dx,dy));
  result.push_back({{edge.x+dx/length*30*state.ui_layout.scale,edge.y+dy/length*30*state.ui_layout.scale},0,0,true});
  return result;
}

void MouseButtonCallback(GLFWwindow * window, int button, int action, int)
{
  auto * state = static_cast<ViewerState *>(glfwGetWindowUserPointer(window));
  if (!state) return;
  if (action == GLFW_RELEASE) {
    if (button == GLFW_MOUSE_BUTTON_LEFT) {
      state->camera.dragging_left=false;
      if (state->roi_gesture.active) FinishRoiGesture(*state,false);
    }
    if (button == GLFW_MOUSE_BUTTON_RIGHT) state->camera.dragging_right = false;
    return;
  }
  if (!PointerInScene(window, *state) ||
      (ImGui::GetCurrentContext() && ImGui::GetIO().WantCaptureMouse)) return;
  if (button==GLFW_MOUSE_BUTTON_LEFT && state->roi_tool!=ViewerState::RoiTool::Navigate) {
    if (state->camera.projection_mode!=CameraState::ProjectionMode::View2D) return;
    const double x=state->camera.last_x,y=state->camera.last_y;
    auto & gesture=state->roi_gesture;
    gesture.before=EditedRoi(*state);
    gesture.kind=ViewerState::RoiGesture::Kind::Move;
    if (state->roi_tool==ViewerState::RoiTool::Draw) {
      if (EditedRoi(*state).boxes.size()>=lidar_viewer::kMaxRoiBoxes) return;
      const auto point=RoiPointerPoint(*state,x,y,state->roi_new_z);
      if (!point) {state->ui_error="Cannot draw on the LiDAR XY plane at this tilt."; return;}
      gesture.start=*point;
      const auto right_point=RoiPointerPoint(*state,x+10,y,state->roi_new_z);
      if (!right_point) return;
      const auto right=*right_point-*point;
      const float yaw=std::atan2(right.y,right.x)*180.f/kPi;
      const auto mode=state->roi_purpose==ViewerState::RoiPurpose::Display ?
        lidar_viewer::RoiBoxMode::Include : lidar_viewer::RoiBoxMode::Exclude;
      auto box=lidar_viewer::RoiFromDrag(*point,*point,state->roi_new_z,state->roi_new_height,
        lidar_viewer::NextRoiName(EditedRoi(*state),mode),yaw,mode);
      EditedRoi(*state).boxes.push_back(box); SelectedRoi(*state)=EditedRoi(*state).boxes.size()-1;
      EditedRoi(*state).enabled=true; EditedRoi(*state).show_boxes=true; gesture.original=box;
    } else {
      bool found=false;
      for (const auto & handle : RoiHandlePoints(*state)) {
        if (std::hypot(handle.screen.x-x,handle.screen.y-y)>11*state->ui_layout.scale) continue;
        const auto & box=EditedRoi(*state).boxes[SelectedRoi(*state)];
        const auto point=RoiPointerPoint(*state,x,y,box.center.z);
        if (!point) return;
        gesture.original=box;gesture.start=*point;
        gesture.kind=handle.rotate ? ViewerState::RoiGesture::Kind::Rotate : ViewerState::RoiGesture::Kind::Resize;
        gesture.handle_x=handle.x;gesture.handle_y=handle.y;found=true;break;
      }
      for (std::size_t n=0;n<EditedRoi(*state).boxes.size();++n) {
        if (found) break;
        const auto i=n==0 ? SelectedRoi(*state) : (n<=SelectedRoi(*state) ? n-1 : n);
        const auto & box=EditedRoi(*state).boxes[i];
        if(!box.enabled || !EditedRoi(*state).show_boxes) continue;
        const auto point=RoiPointerPoint(*state,x,y,box.center.z);
        auto hit_box=box; hit_box.enabled=true;hit_box.mode=lidar_viewer::RoiBoxMode::Include;
        if (point && lidar_viewer::PreparedRoi({true,true,{hit_box}}).Contains(*point)) {
          SelectedRoi(*state)=i; gesture.start=*point; gesture.original=box; found=true; break;
        }
      }
      if (!found) {state->camera.dragging_left=true;return;}
    }
    gesture.resume_playback=state->is_playing;
    gesture.resume_live=state->live_mode && !state->live_paused;
    gesture.active=true; FreezeForRoi(*state); RebuildRoiGeometry(*state);
    return;
  }
  if (button == GLFW_MOUSE_BUTTON_LEFT) state->camera.dragging_left = true;
  if (button == GLFW_MOUSE_BUTTON_RIGHT) state->camera.dragging_right = true;
}

void CursorCallback(GLFWwindow * window, double x, double y)
{
  auto * state = static_cast<ViewerState *>(glfwGetWindowUserPointer(window));
  if (!state) return;
  const double dx = x - state->camera.last_x, dy = y - state->camera.last_y;
  state->camera.last_x = x;
  state->camera.last_y = y;
  if (state->roi_gesture.active) {
    const auto point=RoiPointerPoint(*state,x,y,state->roi_gesture.original.center.z);
    if (point) {
      auto box=EditedRoi(*state).boxes[SelectedRoi(*state)];
      try {
        if (state->roi_tool==ViewerState::RoiTool::Draw)
          box=lidar_viewer::RoiFromDrag(state->roi_gesture.start,*point,box.center.z,box.size.z,box.name,
            state->roi_gesture.original.yaw_deg,box.mode);
        else if (state->roi_gesture.kind==ViewerState::RoiGesture::Kind::Resize) {
          const auto & original=state->roi_gesture.original;
          const float angle=original.yaw_deg*kPi/180.f,c=std::cos(angle),s=std::sin(angle);
          const float hx=state->roi_gesture.handle_x*original.size.x*.5f,hy=state->roi_gesture.handle_y*original.size.y*.5f;
          const auto handle=original.center+Vec3{hx*c-hy*s,hx*s+hy*c,0};
          box=lidar_viewer::ResizeRoi(original,handle+(*point-state->roi_gesture.start),state->roi_gesture.handle_x,state->roi_gesture.handle_y);
        }
        else if (state->roi_gesture.kind==ViewerState::RoiGesture::Kind::Rotate)
          box=lidar_viewer::RotateRoi(state->roi_gesture.original,state->roi_gesture.start,*point,
            glfwGetKey(window,GLFW_KEY_LEFT_SHIFT)==GLFW_PRESS || glfwGetKey(window,GLFW_KEY_RIGHT_SHIFT)==GLFW_PRESS);
        else box.center=state->roi_gesture.original.center+(*point-state->roi_gesture.start);
        lidar_viewer::ValidateRoiBox(box);
        EditedRoi(*state).boxes[SelectedRoi(*state)]=box; RebuildRoiGeometry(*state);
      } catch (const std::exception & error) {state->ui_error=error.what();}
    }
    return;
  }
  if (!PointerInScene(window, *state) ||
      (ImGui::GetCurrentContext() && ImGui::GetIO().WantCaptureMouse)) return;
  const float scale = state->camera.projection_mode==CameraState::ProjectionMode::View2D ?
    2*lidar_viewer::TopViewHalfHeight(state->camera.distance)/std::max(state->ui_layout.viewport.h,1.f) :
    std::max(kPanBaseScale * state->camera.distance,0.01f);
  if(state->camera.projection_mode==CameraState::ProjectionMode::Panorama) {
    if(state->camera.dragging_left || state->camera.dragging_right) {
      const auto & view=state->ui_layout.viewport;
      const float pane_height=state->camera.panorama.four_views ? view.h*.5f : view.h;
      lidar_viewer::PanPanorama(state->camera.panorama,static_cast<float>(dx)/std::max(1.f,view.w),
        static_cast<float>(dy)/std::max(1.f,pane_height));
    }
    return;
  }
  if (state->camera.dragging_left) {
    if (state->camera.projection_mode == CameraState::ProjectionMode::View2D) {
      state->camera.target = lidar_viewer::PanTopView(
        state->camera.target, state->camera.yaw, static_cast<float>(dx), static_cast<float>(dy), scale);
    } else {
      state->camera.yaw += static_cast<float>(dx) * kOrbitSensitivity;
      state->camera.pitch = std::clamp(state->camera.pitch + static_cast<float>(dy) * kOrbitSensitivity, -1.5f, 1.5f);
    }
  }
  if (state->camera.dragging_right) {
    if (state->camera.projection_mode == CameraState::ProjectionMode::View2D) {
      state->camera.yaw = lidar_viewer::RotateTopView(state->camera.yaw, static_cast<float>(dx) * kOrbitSensitivity);
    } else {
      const Vec3 forward = Normalize(state->camera.target - CameraPosition(state->camera));
      const Vec3 right = Normalize(Cross(forward, {0., 0., 1.}));
      const Vec3 up = Normalize(Cross(right, forward));
      state->camera.target = state->camera.target - right * static_cast<float>(dx) * scale +
        up * static_cast<float>(dy) * scale;
    }
  }
}

void ScrollCallback(GLFWwindow * window, double, double yoffset)
{
  auto * state = static_cast<ViewerState *>(glfwGetWindowUserPointer(window));
  if (!state || !PointerInScene(window, *state) ||
      (ImGui::GetCurrentContext() && ImGui::GetIO().WantCaptureMouse)) return;
  const auto distance=state->camera.distance*static_cast<float>(std::pow(0.9,yoffset));
  if(state->camera.projection_mode==CameraState::ProjectionMode::Panorama) {
    const auto & view=state->ui_layout.viewport;
    const bool four_views=state->camera.panorama.four_views;
    const float pane_height=four_views ? view.h*.5f : view.h;
    const double y=state->camera.last_y-view.y;
    const double pane_y=four_views && y>=pane_height ? y-pane_height : y;
    lidar_viewer::ZoomPanorama(state->camera.panorama,static_cast<float>(std::pow(.9,yoffset)),
      static_cast<float>(2*(state->camera.last_x-view.x)/std::max(view.w,1.f)-1),
      static_cast<float>(1-2*pane_y/std::max(pane_height,1.f)));
    return;
  }
  if (state->camera.projection_mode==CameraState::ProjectionMode::View2D) {
    const auto & view=state->ui_layout.viewport;
    if (view.w<1 || view.h<1 || state->roi_gesture.active) return;
    const float before=lidar_viewer::TopViewHalfHeight(state->camera.distance);
    state->camera.distance=lidar_viewer::TopViewHalfHeight(distance);
    // Keep the point under the cursor stationary while magnifying the view.
    const float nx=static_cast<float>(2*(state->camera.last_x-view.x)/view.w-1);
    const float ny=static_cast<float>(1-2*(state->camera.last_y-view.y)/view.h);
    state->camera.target=lidar_viewer::PanTopView(state->camera.target,state->camera.yaw,
      -nx*view.w/view.h,ny,before-state->camera.distance);
  } else state->camera.distance=std::clamp(distance,1.f,5000.f);
}

void KeyCallback(GLFWwindow * window, int key, int, int action, int mods)
{
  if (action != GLFW_PRESS && action != GLFW_REPEAT) return;
  auto * state = static_cast<ViewerState *>(glfwGetWindowUserPointer(window));
  if (!state || state->bag_topic_choice) return;
  auto & studio = state->studio_parent ? *state->studio_parent : *state;
  if (studio.page == StudioPage::Mapping || studio.page == StudioPage::Training) {
    if (action == GLFW_PRESS && key == GLFW_KEY_ESCAPE && ImGui::GetCurrentContext() &&
      !ImGui::GetIO().WantTextInput && !ImGui::IsPopupOpen(nullptr,ImGuiPopupFlags_AnyPopup)) {
      if (studio.open_app_settings) {
        studio.open_app_settings = false;
        if (studio.app_settings_dirty) SaveAppSettings(studio);
      } else {
        SelectStudioPage(*state,studio.page == StudioPage::Mapping ? StudioPage::Scans : StudioPage::Samples);
      }
    }
    return;
  }
  if(action==GLFW_PRESS && key==GLFW_KEY_ESCAPE) {
    if(!state->review_window && studio.open_data_panel &&
        (!ImGui::GetCurrentContext() || (!ImGui::GetIO().WantTextInput && !ImGui::IsPopupOpen(nullptr,ImGuiPopupFlags_AnyPopupId)))) {
      if(studio.example_dataset && studio.example_dataset->Progress().Active()) studio.example_dataset->Cancel();else studio.open_data_panel=false;
      studio.example_pending=false;
      return;
    }
  }
  if (key == GLFW_KEY_O && (mods & GLFW_MOD_CONTROL) && action == GLFW_PRESS) {
    if(state->review_window) state->open_dataset_review=true;else StartBagPicker(*state);
    return;
  }
  if ((mods&GLFW_MOD_CONTROL) && key==GLFW_KEY_S && action==GLFW_PRESS) {
    state->save_requested=true; return;
  }
  const bool typing=ImGui::GetCurrentContext() && ImGui::GetIO().WantTextInput;
  const bool popup=ImGui::GetCurrentContext() && ImGui::IsPopupOpen(nullptr,ImGuiPopupFlags_AnyPopup);
  if((mods&GLFW_MOD_CONTROL) && key==GLFW_KEY_E && action==GLFW_PRESS && !popup && !state->review_window && state->dataset_profile!="dataset" && !state->base_frame.annotations) {
    StartRoiExport(*state,true);return;
  }
  if (!typing && !popup && action==GLFW_PRESS) {
    const bool dataset=!state->frames.empty() && state->frames.front().dataset_sample;
    if(state->review_window || state->dataset_profile=="dataset" || dataset) {
      if(key==GLFW_KEY_DELETE && !state->dataset_edit_future.valid() && dataset && !state->loading_bag_source && !state->requested_frame && !GeometryPending(*state)) {
        state->dataset_delete_requested=state->frames[state->current_index].path;return;
      }
      if((mods&GLFW_MOD_CONTROL) && key==GLFW_KEY_Z) {if(!state->dataset_edit_future.valid()) state->dataset_restore_requested=true;return;}
    }
    if((state->review_window || state->dataset_profile=="dataset" || state->base_frame.annotations) && (key==GLFW_KEY_R || key==GLFW_KEY_DELETE ||
        ((mods&GLFW_MOD_CONTROL) && (key==GLFW_KEY_D || key==GLFW_KEY_E)))) return;
    if (key==GLFW_KEY_ESCAPE && studio.open_app_settings) {
      studio.open_app_settings = false;
      if (studio.app_settings_dirty) SaveAppSettings(studio);
      return;
    }
    if (key==GLFW_KEY_ESCAPE && state->input_load) {state->input_load->Cancel();return;}
    if(key==GLFW_KEY_ESCAPE && state->studio_parent) {SelectStudioPage(*state,StudioPage::Scans);return;}
    if(key==GLFW_KEY_F && state->review_window) {state->fit_view_requested=true;return;}
    if (state->loading_bag_source) return;
    if (key==GLFW_KEY_ESCAPE && (state->roi_gesture.active || state->roi_tool!=ViewerState::RoiTool::Navigate)) {
      FinishRoiGesture(*state,true); state->roi_tool=ViewerState::RoiTool::Navigate; return;
    }
    if (key==GLFW_KEY_R && !(mods&GLFW_MOD_CONTROL)) {SelectRoiTool(*state,ViewerState::RoiTool::Draw); return;}
    if ((mods&GLFW_MOD_CONTROL) && key==GLFW_KEY_Z) {RestoreRoiHistory(*state,(mods&GLFW_MOD_SHIFT)!=0); return;}
    if ((mods&GLFW_MOD_CONTROL) && key==GLFW_KEY_Y) {RestoreRoiHistory(*state,true); return;}
    if ((mods&GLFW_MOD_CONTROL) && key==GLFW_KEY_D && state->roi_tab_active) {
      try {DuplicateSelectedRoi(*state);} catch (const std::exception & error) {state->ui_error=error.what();} return;
    }
    if (key==GLFW_KEY_DELETE && state->roi_tab_active) {DeleteSelectedRoi(*state); return;}
  }
  if (ImGui::GetCurrentContext() && ImGui::GetIO().WantCaptureKeyboard) return;
  switch (key) {
    case GLFW_KEY_ESCAPE:
      if(state->studio_parent) SelectStudioPage(*state,StudioPage::Scans);else glfwSetWindowShouldClose(window, GLFW_TRUE);break;
    case GLFW_KEY_F: state->fit_view_requested = true; break;
    case GLFW_KEY_C:
      if(state->camera.projection_mode==CameraState::ProjectionMode::Panorama)
        state->camera.panorama.color_mode=1-state->camera.panorama.color_mode;
      else state->color_mode = (state->color_mode + 1) % 3;
      break;
    case GLFW_KEY_Q:
    case GLFW_KEY_E:
      if (state->camera.projection_mode == CameraState::ProjectionMode::View2D)
        state->camera.yaw = lidar_viewer::RotateTopView(state->camera.yaw, (key == GLFW_KEY_Q ? -1.f : 1.f) * kPi / 36);
      break;
    case GLFW_KEY_LEFT_BRACKET: state->camera.point_size = std::max(1.f, state->camera.point_size - 1.f); break;
    case GLFW_KEY_RIGHT_BRACKET: state->camera.point_size = std::min(8.f, state->camera.point_size + 1.f); break;
    default: break;
  }
}

void ConfigureInterface(GLFWwindow * window, ViewerState & state)
{
  IMGUI_CHECKVERSION();
  ImGui::CreateContext();
  auto & io = ImGui::GetIO();
  io.ConfigFlags |= ImGuiConfigFlags_NavEnableKeyboard;
  io.IniFilename = nullptr;
  io.LogFilename = nullptr;
  float sx = 1.f, sy = 1.f;
  glfwGetWindowContentScale(window, &sx, &sy);
  state.font_raster_scale = std::clamp(std::max(sx, sy), 1.f, 3.f);
  bool font_loaded=false;
  for (const auto * font : {"/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf", "C:/Windows/Fonts/segoeui.ttf",
      "/System/Library/Fonts/Supplemental/Arial.ttf"}) {
    if (fs::is_regular_file(font)) {font_loaded=io.Fonts->AddFontFromFileTTF(font,17.f*state.font_raster_scale)!=nullptr; if(font_loaded) break;}
  }
  if (!font_loaded) io.Fonts->AddFontDefault();
  const char * cjk = "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc";
  if (fs::exists(cjk)) {
    ImFontConfig merged;
    merged.MergeMode = true;
    io.Fonts->AddFontFromFileTTF(cjk, 17.f * state.font_raster_scale, &merged, io.Fonts->GetGlyphRangesKorean());
  }
  auto & style = ImGui::GetStyle();
  ui::ApplyThemeColors(style);
  style.WindowPadding = {16, 16};
  style.FramePadding = {10, 7};
  style.ItemSpacing = {10, 10};
  style.ItemInnerSpacing = {8, 6};
  style.WindowRounding = 10;
  style.FrameRounding = 6;
  style.GrabRounding = 5;
  style.PopupRounding = 8;
  style.TabRounding = 6;
  style.WindowBorderSize = 1;
  style.FrameBorderSize = 0;
  style.ScrollbarSize = 10;
  if (!ImGui_ImplGlfw_InitForOpenGL(window, true) || !ImGui_ImplOpenGL3_Init("#version 330")) {
    throw std::runtime_error("Failed to initialize the interface");
  }
}

void BeginPanel(const char * name, const lidar_viewer::UiRect & rect, bool scroll = true, ImGuiWindowFlags flags = 0)
{
  ImGui::SetNextWindowPos({rect.x, rect.y});
  ImGui::SetNextWindowSize({rect.w, rect.h});
  ImGui::Begin(name, nullptr, ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoMove |
    ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_NoCollapse |
    (scroll ? 0 : ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse) | flags);
}

void SectionTitle(const char * title)
{
  ImGui::Spacing();
  ImGui::TextUnformatted(title);
}

void Metric(const char * label, const std::string & value)
{
  if (ImGui::BeginTable(label, 2, ImGuiTableFlags_SizingStretchProp)) {
    ImGui::TableSetupColumn("Label", ImGuiTableColumnFlags_WidthStretch, .52f);
    ImGui::TableSetupColumn("Value", ImGuiTableColumnFlags_WidthStretch, .48f);
    ImGui::TableNextRow();
    ImGui::TableSetColumnIndex(0); ImGui::TextDisabled("%s", label);
    ImGui::TableSetColumnIndex(1); ImGui::TextUnformatted(value.c_str());
    ImGui::EndTable();
  }
}

void Tip(const char * value)
{
  if (ImGui::IsItemHovered(ImGuiHoveredFlags_DelayShort|ImGuiHoveredFlags_AllowWhenDisabled)) {
    ImGui::BeginTooltip();
    ImGui::PushTextWrapPos(std::min(22*ImGui::GetFontSize(),ImGui::GetIO().DisplaySize.x-32));
    ImGui::TextUnformatted(value);
    ImGui::PopTextWrapPos();
    ImGui::EndTooltip();
  }
}

std::string BagLabel(const ViewerState & state,const BagSource & source)
{
  for(const auto & example:lidar_viewer::DrivingExamples())
    if(source.path.filename()==example.id) return example.title;
  return (source.recording_date.empty() ? "Unknown date" :
    source.recording_date + "  " + source.recording_time) + "  |  " + SourceDuration(state,source) + "  |  " + source.display_name;
}

void TraceUi(const char * id);

void BuildRecordingLibrary(ViewerState & state)
{
  const bool multiple_sequences = state.file_groups.size() > 1;
  const bool has_recordings = !state.bag_sources.empty();
  const float scale = state.ui_layout.scale;
  if (has_recordings) {
    std::vector<std::string> dates;
    for (const auto & source : state.bag_sources) {
      const auto date = source.recording_date.empty() ? "Unknown date" : source.recording_date;
      if (std::find(dates.begin(), dates.end(), date) == dates.end()) dates.push_back(date);
    }
    ImGui::SetNextItemWidth(175.f * state.ui_layout.scale);
    if (ImGui::BeginCombo("##BagDate", state.bag_date_filter.empty() ? "All dates" : state.bag_date_filter.c_str())) {
      if (ImGui::Selectable("All dates", state.bag_date_filter.empty())) state.bag_date_filter.clear();
      for (const auto & date : dates)
        if (ImGui::Selectable(date.c_str(), state.bag_date_filter == date)) state.bag_date_filter = date;
      ImGui::EndCombo();
    }
    ImGui::SameLine();
    ImGui::SetNextItemWidth(-1);
    ImGui::InputTextWithHint("##BagSearch", "Search recordings", state.bag_search.data(), state.bag_search.size());
    TraceUi("bag_search");
  }

  std::optional<fs::path> remove_source;
  if (multiple_sequences || has_recordings) {
    const float table_row_height = ImGui::GetTextLineHeight() + 2 * ImGui::GetStyle().CellPadding.y;
    const float table_height = has_recordings ? (state.bag_sources.size() + 1) * table_row_height : 0.f;
    const float sequence_height = multiple_sequences ?
      (state.file_groups.size() + 1) * ImGui::GetTextLineHeightWithSpacing() : 0.f;
    const float height = std::min(350.f * scale, table_height + sequence_height + 8.f * scale);
    ImGui::BeginChild("Recording rows", {0, height});
    if (multiple_sequences) {
      ImGui::SeparatorText("Sequences in this folder");
      ImGuiListClipper clipper;
      clipper.Begin(static_cast<int>(state.file_groups.size()));
      while (clipper.Step()) for (int i = clipper.DisplayStart; i < clipper.DisplayEnd; ++i) {
        const auto & sequence = state.file_groups[i];
        ImGui::PushID(i);
        if (ImGui::Selectable(sequence.display_name.c_str(), static_cast<std::size_t>(i) == state.current_file_group)) {
          state.is_playing = false;
          TryLoadFrame(state, sequence.first_index);
          state.open_data_panel = false;
        }
        TraceUi(("sequence_" + std::to_string(i)).c_str());
        Tip(sequence.path.u8string().c_str());
        ImGui::PopID();
      }
    }
    if (has_recordings) {
      std::string needle = state.bag_search.data();
      auto lower = [](unsigned char c) { return static_cast<char>(std::tolower(c)); };
      std::transform(needle.begin(), needle.end(), needle.begin(), lower);
      std::size_t shown = 0;
      if (ImGui::BeginTable("##BagRecordings",4,ImGuiTableFlags_SizingStretchProp)) {
        ImGui::TableSetupColumn("Recorded",ImGuiTableColumnFlags_WidthFixed,175.f*state.ui_layout.scale);
        ImGui::TableSetupColumn("Duration",ImGuiTableColumnFlags_WidthFixed,85.f*state.ui_layout.scale);
        ImGui::TableSetupColumn("Recording",ImGuiTableColumnFlags_WidthStretch);
        ImGui::TableSetupColumn("##Actions",ImGuiTableColumnFlags_WidthFixed,24.f*state.ui_layout.scale);
        ImGui::TableHeadersRow();
        for (std::size_t i = 0; i < state.bag_sources.size(); ++i) {
          const auto & source = state.bag_sources[i];
          const auto date = source.recording_date.empty() ? "Unknown date" : source.recording_date;
          if (!state.bag_date_filter.empty() && date != state.bag_date_filter) continue;
          std::string searchable = source.display_name;
          std::transform(searchable.begin(), searchable.end(), searchable.begin(), lower);
          if (!needle.empty() && searchable.find(needle) == std::string::npos) continue;
          ++shown;
          const bool selected = state.current_bag_source && *state.current_bag_source == i;
          const bool unavailable=state.unavailable_sources.count(source.path)!=0;
          ImGui::PushID(source.path.u8string().c_str());
          ImGui::TableNextRow();ImGui::TableSetColumnIndex(3);
          const float action_x=ImGui::GetCursorScreenPos().x;
          ImGui::TableSetColumnIndex(0);
          const float row_width=action_x-ImGui::GetCursorScreenPos().x-ImGui::GetStyle().CellPadding.x;
          const auto recorded=date+(source.recording_time.empty() ? "" : "  "+source.recording_time);
          if (unavailable) ImGui::PushStyleColor(ImGuiCol_Text,ImGui::GetStyleColorVec4(ImGuiCol_TextDisabled));
          ImGui::BeginDisabled(unavailable);
          if (ImGui::Selectable(recorded.c_str(),selected,ImGuiSelectableFlags_SpanAllColumns,{row_width,0})) {
            OpenBagSource(state,i);
            state.open_data_panel = false;
          }
          ImGui::EndDisabled();
          Tip(source.path.string().c_str());
          ImGui::TableSetColumnIndex(1);ImGui::TextUnformatted(SourceDuration(state,source).c_str());
          Tip("Whole recording duration from bag metadata. --:--:-- means timing is unavailable.");
          ImGui::TableSetColumnIndex(2);
          ImGui::TextUnformatted((unavailable ? "[Unavailable] "+source.display_name : source.display_name).c_str());
          Tip(source.path.string().c_str());
          if (unavailable) ImGui::PopStyleColor();
          ImGui::TableSetColumnIndex(3);
          const float height=ImGui::GetTextLineHeight();const float icon=std::min(height,16.f*state.ui_layout.scale);
          ImGui::PushStyleColor(ImGuiCol_Button,{0,0,0,0});
          const bool removed=ImGui::Button("##Remove",{22.f*state.ui_layout.scale,height});
          ImGui::PopStyleColor();
          const auto origin=ImGui::GetItemRectMin();
          const bool hovered=ImGui::IsItemHovered();
          if (hovered) ImGui::GetWindowDrawList()->AddRectFilled(origin,ImGui::GetItemRectMax(),IM_COL32(100,40,43,180),3);
          lidar_viewer::DrawUiIcon(ImGui::GetWindowDrawList(),lidar_viewer::UiIcon::Trash,
            {origin.x+3.f*state.ui_layout.scale,origin.y+(height-icon)*.5f},icon,
            hovered ? IM_COL32(255,150,140,255) : ImGui::GetColorU32(ImGuiCol_TextDisabled));
          Tip("Remove from list. Original files are kept. Restore removed to undo.");
          if (removed) remove_source=source.path;
          if (ImGui::IsItemVisible() && std::getenv("LIDAR_VIEWER_CATALOG_TRACE") && ImGui::GetFrameCount()%8==0)
            std::cout<<"Source row: "<<source.path<<" | select "<<action_x-row_width+8<<' '<<origin.y+height*.5f
              <<" | remove "<<origin.x+11.f*state.ui_layout.scale<<' '<<origin.y+height*.5f
              <<" | available "<<!unavailable<<std::endl;
          ImGui::PopID();
        }
        ImGui::EndTable();
      }
      if (!shown) ImGui::TextDisabled("No matching recordings.");
    }
    ImGui::EndChild();
  } else {
    ImGui::TextDisabled("No recordings yet");
  }
  if (!state.hidden_sources.empty()) {
    ImGui::Separator();
    if (ImGui::SmallButton(("Restore removed ("+std::to_string(state.hidden_sources.size())+")").c_str())) {
      try {RestoreBagSources(state);state.ui_error.clear();}
      catch (const std::exception & error) {state.ui_error=error.what();}
    }
    if (std::getenv("LIDAR_VIEWER_CATALOG_TRACE") && ImGui::GetFrameCount()%8==0) {
      const auto a=ImGui::GetItemRectMin(),b=ImGui::GetItemRectMax();
      std::cout<<"Restore removed UI: "<<(a.x+b.x)*.5f<<' '<<(a.y+b.y)*.5f<<std::endl;
    }
    Tip("Restore recordings removed from this list. Use Open file to open a removed recording directly.");
  }
  if (remove_source) {
    try {RemoveBagSource(state,*remove_source);state.ui_error.clear();}
    catch (const std::exception & error) {state.ui_error=std::string("Could not remove recording: ")+error.what();}
  }
}

void BuildFolderPicker(ViewerState & state)
{
  constexpr auto popup = "Add folder to library###Add data folder";
  if (state.open_folder_picker) {
    state.open_folder_picker = false;
    fs::path initial = !state.frames.empty() ? state.frames.front().path.parent_path() :
      (!state.data_folders.empty() ? state.data_folders.front() : ExpandFolderPath("~"));
    BrowseFolder(state, initial);
    ImGui::OpenPopup(popup);
  }
  const auto display = ImGui::GetIO().DisplaySize;
  ImGui::SetNextWindowPos({display.x * .5f, display.y * .5f}, ImGuiCond_Appearing, {.5f, .5f});
  ImGui::SetNextWindowSize({std::min(700.f * state.ui_layout.scale, display.x - 32.f),
    std::min(560.f * state.ui_layout.scale, display.y - 32.f)}, ImGuiCond_Appearing);
  if (!ImGui::BeginPopupModal(popup, nullptr, ImGuiWindowFlags_NoSavedSettings)) return;
  bool scanning = state.folder_scan_future.valid();
  if (scanning && !state.opening_input_folder &&
      state.folder_scan_future.wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
    try {
      auto found = state.folder_scan_future.get();
      if (found.sources.empty()) throw std::runtime_error("No LiDAR captures or ROS 2 bags found in this folder or its subfolders");
      auto folders = state.data_folders;
      if (std::find(folders.begin(), folders.end(), found.folder) == folders.end()) folders.push_back(found.folder);
      auto merged = FilterBagSources(MergeBagSources(state.bag_sources, found.sources),state.hidden_sources);
      fs::create_directories(state.data_folders_config.parent_path());
      SaveBagFolders(state.data_folders_config, folders);
      const auto added = merged.size() - state.bag_sources.size();
      state.data_folders = std::move(folders);
      state.bag_sources = std::move(merged);
      RestoreSelectedSourceIndex(state);
      state.bag_date_filter.clear();
      state.bag_search.fill('\0');
      state.open_data_panel = true;
      state.open_data_examples = false;
      SetTransientStatus(state, std::to_string(added) + (added == 1 ? " recording added to the library" : " recordings added to the library"));
      std::cout << "Data folder added: " << found.folder << " | " << state.bag_sources.size()
                << " bags in library" << std::endl;
      ImGui::CloseCurrentPopup();
    } catch (const std::exception & error) {
      state.folder_error = error.what();
    }
    scanning = false;
  }
  ImGui::TextWrapped("Add a folder to list its LiDAR captures and ROS 2 bags in Recordings. Subfolders are included.");
  ImGui::BeginDisabled(scanning);
  ImGui::SetNextItemWidth(-85.f * state.ui_layout.scale);
  const bool entered = ImGui::InputText("##FolderPath", state.folder_path_input.data(),
    state.folder_path_input.size(), ImGuiInputTextFlags_EnterReturnsTrue);
  ImGui::SameLine();
  if (ImGui::Button("Go###Open") || entered) BrowseFolder(state, ExpandFolderPath(state.folder_path_input.data()));
  if (ImGui::Button("Up")) BrowseFolder(state, state.browsing_folder.parent_path());
  ImGui::SameLine();
  if (ImGui::Button("Home")) BrowseFolder(state, ExpandFolderPath("~"));
  const float reserve = 118.f * state.ui_layout.scale;
  ImGui::BeginChild("Folders", {0, std::max(40.f, ImGui::GetContentRegionAvail().y - reserve)}, true);
  fs::path navigate;
  for (const auto & folder : state.folder_children) {
    if (ImGui::Selectable((folder.filename().string() + " /").c_str(), false,
      ImGuiSelectableFlags_AllowDoubleClick) && ImGui::IsMouseDoubleClicked(0)) navigate = folder;
  }
  if (state.folder_children.empty()) ImGui::TextDisabled("No subfolders");
  ImGui::EndChild();
  if (!navigate.empty()) BrowseFolder(state, navigate);
  ImGui::TextDisabled("Double-click to browse a subfolder.");
  ImGui::EndDisabled();
  if (!state.folder_error.empty()) ImGui::TextColored(ui::ErrorColor(), "%s", state.folder_error.c_str());
  if (scanning) ImGui::TextUnformatted("Searching for recordings...");
  ImGui::BeginDisabled(scanning);
  const bool add_folder = ImGui::Button("Add to library###Add this folder");
  TraceUi("folder_add");
  if (add_folder) {
    try {
      const auto folder = fs::canonical(ExpandFolderPath(state.folder_path_input.data()));
      if (!fs::is_directory(folder)) throw std::runtime_error("Choose an existing directory");
      state.folder_error.clear();
      state.folder_scan_future = std::async(std::launch::async, [folder]() {
        return ViewerState::FolderScanResult{folder, DiscoverBagSources(folder)};
      });
    } catch (const std::exception & error) { state.folder_error = error.what(); }
  }
  ImGui::SameLine();
  if (ImGui::Button("Cancel")) ImGui::CloseCurrentPopup();
  ImGui::EndDisabled();
  ImGui::EndPopup();
}

void BuildLiveDialog(ViewerState & state)
{
  const auto display = ImGui::GetIO().DisplaySize;
  ImGui::SetNextWindowPos({display.x * .5f, display.y * .5f}, ImGuiCond_Appearing, {.5f, .5f});
  const float s = state.ui_layout.scale;
  ImGui::SetNextWindowSize({std::min(540.f * s, display.x - 32.f), 0}, ImGuiCond_Appearing);
  if (!ImGui::BeginPopupModal("Live sensors", nullptr, ImGuiWindowFlags_AlwaysAutoResize | ImGuiWindowFlags_NoSavedSettings)) return;
  const bool connected = state.live.Active();
  if (auto result=state.live_calibration_picker.Poll()) {
    if (!result->error.empty()) state.ui_error = result->error;
    if (!result->path.empty()) {
      const auto name = result->path.u8string();
      if (name.size() >= state.live_calibration.size()) state.ui_error = "Calibration path is too long";
      else {
        state.live_calibration.fill(0);
        std::copy(name.begin(), name.end(), state.live_calibration.begin());
      }
    }
  }
  const bool ros_available = lidar_viewer::LiveSession::Available();
  ImGui::BeginDisabled(connected || state.live_calibration_picker.Active());
  if (ros_available) {
    if (ImGui::RadioButton("Direct Ethernet", !state.live_select_ros)) state.live_select_ros = false;
    TraceUi("live_direct_source");
    ImGui::SameLine();
    if (ImGui::RadioButton("ROS 2 topics", state.live_select_ros)) state.live_select_ros = true;
    TraceUi("live_ros_source");
    ImGui::Spacing();
  }
  const bool ros = state.live_select_ros && ros_available;
  if (ros) {
    ImGui::TextUnformatted("LiDAR PointCloud2 topic");
    ImGui::SetNextItemWidth(-1); ImGui::InputText("##LivePointsTopic", state.live_points_topic.data(), state.live_points_topic.size());
    ImGui::TextUnformatted("IMU topic (optional)");
    ImGui::SetNextItemWidth(-1); ImGui::InputText("##LiveImuTopic", state.live_imu_topic.data(), state.live_imu_topic.size());
  } else {
    ImGui::TextUnformatted("LiDAR model");
    ImGui::SetNextItemWidth(-1);
    const bool models_open = ImGui::BeginCombo("##DirectModel", lidar_viewer::DirectLidarModelName(state.live_sensor_model), ImGuiComboFlags_HeightLarge);
    TraceUi("live_direct_model");
    if (models_open) {
      for (const auto & model : kDirectModels) {
        if (ImGui::Selectable(lidar_viewer::DirectLidarModelName(model.first), state.live_sensor_model == model.first))
          state.live_sensor_model = model.first;
        TraceUi((std::string("live_model_") + model.second).c_str());
      }
      ImGui::EndCombo();
    }
    if (state.live_udp_port > 0) ImGui::TextDisabled("Listening port: UDP %d", state.live_udp_port);
    else if (state.live_sensor_model == LidarModel::Auto) ImGui::TextDisabled("Automatic ports: UDP 2368, 7502, 6699, 56301");
    else ImGui::TextDisabled("Default port: UDP %u", static_cast<unsigned>(lidar_viewer::DirectLidarDefaultPort(state.live_sensor_model)));
    if (state.live_sensor_model == LidarModel::HesaiAt128 && state.live_calibration[0] == '\0')
      ImGui::TextDisabled("Sensor angle correction file required (.dat)");
    if (state.live_sensor_model == LidarModel::OusterOs && state.live_sensor_ipv4[0] == '\0' && state.live_calibration[0] == '\0')
      ImGui::TextDisabled("Sensor IPv4 or metadata file required (.json)");
    if (ImGui::CollapsingHeader("Network and calibration")) {
      TraceUi("live_direct_network");
      ImGui::TextUnformatted("UDP port (0 = model default)");
      ImGui::SetNextItemWidth(-1); ImGui::InputInt("##UdpPort", &state.live_udp_port, 0);
      TraceUi("live_udp_port");
      ImGui::TextUnformatted("Auxiliary UDP port (0 = model default)");
      ImGui::SetNextItemWidth(-1); ImGui::InputInt("##AuxUdpPort", &state.live_auxiliary_port, 0);
      Tip("Record IMU, position or device information packets on this port.");
      ImGui::TextUnformatted("Sensor IPv4 (optional)");
      ImGui::SetNextItemWidth(-1); ImGui::InputTextWithHint("##SensorIpv4", "Use the first supported sender", state.live_sensor_ipv4.data(), state.live_sensor_ipv4.size());
      ImGui::TextUnformatted("Multicast group (optional)");
      ImGui::SetNextItemWidth(-1); ImGui::InputTextWithHint("##MulticastIpv4", "Leave empty for unicast or broadcast", state.live_multicast_ipv4.data(), state.live_multicast_ipv4.size());
      ImGui::TextUnformatted("Calibration");
      ImGui::SetNextItemWidth(std::max(140.f*s, ImGui::GetContentRegionAvail().x-90.f*s));
      ImGui::InputTextWithHint("##LiveCalibration", "Hesai .csv / .dat or Ouster .json", state.live_calibration.data(), state.live_calibration.size());
      ImGui::SameLine();
      if (ImGui::Button("Browse...")) {
        try {state.live_calibration_picker.OpenFile(lidar_viewer::UserHome());}
        catch (const std::exception & error) {state.ui_error = error.what();}
      }
    } else {
      TraceUi("live_direct_network");
    }
  }
  ImGui::EndDisabled();
  ImGui::BeginDisabled(state.live_stats.record_busy);
  ImGui::TextUnformatted("Recording parent folder");
  ImGui::SetNextItemWidth(-1); ImGui::InputText("##LiveRecordingFolder", state.live_record_folder.data(), state.live_record_folder.size());
  ImGui::EndDisabled();
  ImGui::TextDisabled("%s", ros ? "ROS 2 bag (.mcap)" : "LiDAR packet capture (.pcap)");
  if (state.live_mode) {
    ImGui::Separator();
    if (state.live_using_ros) {
      ImGui::Text("Received: %llu clouds / %llu IMU samples", static_cast<unsigned long long>(state.live_stats.clouds),
        static_cast<unsigned long long>(state.live_stats.imu_samples));
    } else if (state.live_stats.sensor_model != LidarModel::Auto) {
      ImGui::Text("%s  |  %s", lidar_viewer::DirectLidarModelName(state.live_stats.sensor_model), state.live_stats.sensor_address.c_str());
      if (state.live_stats.factory_calibration) ImGui::TextDisabled("Sensor calibration loaded");
      else if (state.live_stats.sensor_model != LidarModel::LivoxMid360 && state.live_stats.sensor_model != LidarModel::RobosenseM1 &&
          state.live_stats.sensor_model != LidarModel::RobosenseM2 && state.live_stats.sensor_model != LidarModel::RobosenseM3)
        ImGui::TextDisabled("Nominal beam angles");
      ImGui::Text("UDP received: %llu  |  Sequence gaps: %llu", static_cast<unsigned long long>(state.live_stats.packets),
        static_cast<unsigned long long>(state.live_stats.sequence_gaps));
      if (state.live_stats.auxiliary_port) ImGui::TextDisabled("Auxiliary UDP port %u", static_cast<unsigned>(state.live_stats.auxiliary_port));
      if (!state.live_stats.auxiliary_error.empty()) ImGui::TextWrapped("Auxiliary packets: %s", state.live_stats.auxiliary_error.c_str());
    }
    if (state.live_stats.clouds) ImGui::Text("LiDAR: %.1f Hz  |  %.0f ms since last scan", state.live_stats.cloud_hz, state.live_stats.cloud_age_ms);
    if (!state.live_stats.error.empty()) ImGui::TextWrapped("%s", state.live_stats.error.c_str());
  }
  ImGui::Separator();
  ImGui::BeginDisabled(state.live_calibration_picker.Active());
  const bool connect_clicked = ImGui::Button(connected ? "Disconnect" : "Connect", {120.f * s, 0});
  TraceUi("live_connect");
  if (connect_clicked) {
    try {
      if (connected) {
        state.live.Disconnect();
        if (state.geometry_live_sequence) CancelGeometry(state);
        RefreshLiveStats(state);
        std::cout << "Live disconnected" << std::endl;
      } else ConnectLive(state);
      state.ui_error.clear();
      ImGui::CloseCurrentPopup();
    } catch (const std::exception & error) {state.ui_error=error.what();}
  }
  ImGui::EndDisabled();
  ImGui::SameLine();
  if (ImGui::Button("Close")) ImGui::CloseCurrentPopup();
  if (!state.ui_error.empty()) ImGui::TextWrapped("%s", state.ui_error.c_str());
  ImGui::EndPopup();
}

void BuildLiveTransport(ViewerState & state, bool input_busy)
{
  const float s = state.ui_layout.scale;
  const auto & stats = state.live_stats;
  const char * status = "Live";
  ImVec4 color = ui::SuccessColor();
  if (!stats.connected) {
    status = "Disconnected";
    color = ui::WarningColor();
  } else if (state.live_paused && state.live_has_frame) {
    status = "Frozen";
    color = ui::InfoColor();
  } else if (!state.live_has_frame) {
    color = ui::InfoColor();
    if (state.live_paused || !stats.error.empty()) {
      status = "Input issue";
      color = ui::WarningColor();
    } else if (stats.clouds) status = "Displaying first scan";
    else if (!state.live_using_ros && !stats.packets) status = "Waiting for packets";
    else status = "Waiting for first scan";
  } else if (stats.cloud_age_ms > 1000) {
    status = "No recent scans";
    color = ui::WarningColor();
  }
  ImGui::AlignTextToFramePadding();
  ImGui::TextColored(color, "%s", status);
  if (!stats.error.empty() && state.live_has_frame) Tip(stats.error.c_str());
  ImGui::SameLine();
  ImGui::TextDisabled("%s%s", !state.live_using_ros && stats.sensor_model != LidarModel::Auto ? "Ethernet | " : "",
    state.live_source.c_str());
  Tip(state.live_route.c_str());

  const bool show_live_controls = stats.connected || stats.record_busy;
  if (show_live_controls) {
    ImGui::BeginDisabled(!stats.connected || (!state.live_has_frame && !state.live_paused));
    ImGui::PushStyleColor(ImGuiCol_Button, ui::SelectionColor());
    if (lidar_viewer::ActionButton("##FreezeLive", state.live_paused ? lidar_viewer::UiIcon::Play : lidar_viewer::UiIcon::Pause,
        state.live_paused ? "Resume" : "Freeze", {100*s, 0}, s)) TogglePlayback(state);
    TraceUi("live_freeze");
    ImGui::PopStyleColor();
    ImGui::EndDisabled();
    Tip("Freeze or resume the displayed scan [Space]. The receiver and recorder keep running.");

    ImGui::SameLine();
    ImGui::BeginDisabled(stats.record_stopping || (!stats.record_busy &&
      (!stats.connected || (!state.live_using_ros && !stats.packets))));
    ImGui::PushStyleColor(ImGuiCol_Button, stats.record_busy && !stats.record_stopping ?
      ui::Tone({.55f,.19f,.19f,1}, {.97f,.82f,.81f,1}) : ImGui::GetStyleColorVec4(ImGuiCol_Button));
    const char * record_label = stats.record_stopping ? "Saving...###LiveRecord" :
      stats.record_busy ? "Stop recording###LiveRecord" : "Record###LiveRecord";
    const float record_width = ImGui::CalcTextSize("Stop recording").x + 2*ImGui::GetStyle().FramePadding.x;
    const bool record = ImGui::Button(record_label, {record_width, 0});
    TraceUi("live_record");
    ImGui::PopStyleColor();
    ImGui::EndDisabled();
    if (stats.connected && !state.live_using_ros && !stats.packets) Tip("Wait for LiDAR packets before recording.");
    if (record) {
      try {ToggleLiveRecording(state); state.ui_error.clear();}
      catch (const std::exception & error) {state.ui_error = error.what();}
    }
  }

  const bool saved_pcap = !state.live_using_ros && !stats.record_busy && !state.live_saved_pcap.empty();
  const bool playable_pcap = saved_pcap && stats.recorded_point_packets > 0;
  if (playable_pcap) {
    if (show_live_controls) ImGui::SameLine();
    ImGui::BeginDisabled(input_busy);
    const bool open = lidar_viewer::ActionButton("##OpenLivePcap", lidar_viewer::UiIcon::Folder, "Open PCAP", {125*s, 0}, s);
    TraceUi("live_open_recording");
    ImGui::EndDisabled();
    Tip(stats.connected ? "Switch from live input to the saved capture." : "Open the saved capture in the viewer.");
    if (open) {
      try {
        std::error_code error;
        if (!fs::is_regular_file(state.live_saved_pcap, error)) {
          state.live_saved_pcap.clear();
          throw std::runtime_error("The saved PCAP is no longer available. Check the recording folder.");
        }
        state.live.Disconnect();
        if (state.geometry_live_sequence) CancelGeometry(state);
        RefreshLiveStats(state);
        OpenInputPath(state, state.live_saved_pcap);
      } catch (const std::exception & error) {state.ui_error = error.what();}
    }
  }
  if (saved_pcap && !playable_pcap) {
    if (stats.record_dropped) {
      ImGui::TextColored(ui::WarningColor(), "No LiDAR point packets saved | %llu packets dropped",
        static_cast<unsigned long long>(stats.record_dropped));
    } else ImGui::TextColored(ui::WarningColor(), "Raw PCAP saved | No LiDAR point packets");
    TraceUi("live_capture_no_points");
    Tip(stats.recording_path.u8string().c_str());
  } else if (stats.record_dropped) {
    ImGui::TextColored(ui::ErrorColor(), "Recording issue | %llu %s dropped", static_cast<unsigned long long>(stats.record_dropped),
      state.live_using_ros ? "messages" : "packets");
    Tip(stats.record_error.c_str());
  } else if (!stats.record_error.empty()) {
    ImGui::TextColored(ui::ErrorColor(), "%s", stats.record_error.c_str());
    Tip(stats.record_error.c_str());
  } else if (!stats.recording_path.empty() && (stats.record_busy || saved_pcap || (state.live_using_ros && stats.recorded_messages))) {
    const auto name = state.live_using_ros ? stats.recording_path.filename() :
      stats.recording_path.parent_path().filename() / stats.recording_path.filename();
    if (stats.record_busy) ImGui::TextDisabled("%s", name.u8string().c_str());
    else ImGui::TextDisabled("Saved %s | %.1f MiB", name.u8string().c_str(), stats.recorded_bytes / 1048576.);
    Tip(stats.recording_path.u8string().c_str());
  }
}

void BuildLiveWaitingPanel(ViewerState & state)
{
  if (!state.live_mode || state.live_has_frame || state.loading_bag_source ||
      ImGui::IsPopupOpen(nullptr, ImGuiPopupFlags_AnyPopup)) return;
  const auto & view = state.ui_layout.viewport;
  const float s = state.ui_layout.scale;
  const auto & stats = state.live_stats;
  const bool issue = !stats.connected || state.live_paused || !stats.error.empty();
  const char * title = !stats.connected ? "Live connection ended" : issue ? "Live input needs attention" : "Waiting for the first LiDAR scan";
  const auto & detail = !stats.error.empty() ? stats.error :
    (state.live_paused && !state.ui_error.empty() ? state.ui_error : state.live_route);
  const float width = std::min(450*s, view.w - 24*s);
  const auto & style = ImGui::GetStyle();
  const float text_width = width - 2*style.WindowPadding.x;
  if (text_width < 150*s) return;
  const float line = ImGui::GetTextLineHeight();
  const float detail_height = std::clamp(ImGui::CalcTextSize(detail.c_str(), nullptr, false, text_width).y, line, 3*line);
  const float height = 2*style.WindowPadding.y + line + detail_height + ImGui::GetFrameHeight() + 2*style.ItemSpacing.y;
  if (view.h < height + 24*s) return;
  ImGui::PushStyleColor(ImGuiCol_WindowBg, ui::OverlayBackground());
  BeginPanel("Live connection", {view.x + (view.w-width)*.5f, view.y + (view.h-height)*.5f, width, height}, false);
  ImGui::TextColored(issue ? ui::WarningColor() : ui::InfoColor(), "%s", title);
  ImGui::BeginChild("##LiveRoute", {0, detail_height}, ImGuiChildFlags_None,
    ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse);
  ImGui::TextWrapped("%s", detail.c_str());
  Tip(detail.c_str());
  ImGui::EndChild();
  if (lidar_viewer::ActionButton("##LiveWaitingSettings", lidar_viewer::UiIcon::Settings, "Live settings", {145*s, 0}, s)) {
    state.open_live_dialog = true;
  }
  TraceUi("live_waiting_settings");
  ImGui::End();
  ImGui::PopStyleColor();
}

void FocusSelectedRoi(ViewerState & state)
{
  if (EditedRoi(state).boxes.empty()) return;
  const auto & box=EditedRoi(state).boxes[SelectedRoi(state)];
  state.camera.target=state.roi_frame.Transform(box.center);
  state.camera.distance=std::clamp(1.25f*std::max({box.size.x,box.size.y,box.size.z}),
    state.camera.projection_mode==CameraState::ProjectionMode::View2D ? lidar_viewer::kMinTopViewHalfHeight : 2.f,5000.f);
}

std::string CountText(std::uint64_t count)
{
  auto text=std::to_string(count);
  for (std::ptrdiff_t i=static_cast<std::ptrdiff_t>(text.size())-3;i>0;i-=3)
    text.insert(static_cast<std::size_t>(i),",");
  return text;
}

std::string LoadEta(const lidar_viewer::InputLoadProgress & progress,bool canceled)
{
  if(canceled) return "Stopping reader...";
  if(progress.stage!=lidar_viewer::InputLoadStage::Opening && progress.stage!=lidar_viewer::InputLoadStage::Indexing &&
     progress.stage!=lidar_viewer::InputLoadStage::IndexingPcap)
    return "Finalizing...";
  if(!progress.indexing_eta_seconds) return "ETA calculating...";
  if(*progress.indexing_eta_seconds<=0) return "Finalizing...";
  const auto seconds=static_cast<std::uint64_t>(std::ceil(*progress.indexing_eta_seconds));
  std::ostringstream out;out<<"ETA ~";
  if(seconds>=3600) out<<seconds/3600<<':'<<std::setw(2)<<std::setfill('0')<<(seconds/60)%60;
  else out<<seconds/60;
  out<<':'<<std::setw(2)<<std::setfill('0')<<seconds%60;
  return out.str();
}

void BuildInputLoading(ViewerState & state)
{
  if (!state.loading_bag_source || !state.input_load) return;
  const auto & view=state.ui_layout.viewport;
  const float s=state.ui_layout.scale;
  if (view.w<280*s || view.h<170*s) return;
  const auto progress=state.input_load->Snapshot();
  const bool canceled=state.input_load->Cancelled();
  const float width=std::min(520*s,view.w-24*s), height=std::min(264*s,view.h-20*s);
  ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding,{20*s,16*s});
  BeginPanel("Input loading",{view.x+(view.w-width)*.5f,view.y+(view.h-height)*.5f,width,height});
  ImGui::TextColored(ui::InfoColor(),"%s",canceled ? "Canceling..." : lidar_viewer::InputLoadStageName(progress.stage));
  ImGui::Spacing();
  const auto & source=state.bag_sources[*state.loading_bag_source];
  // Long paths stay available on hover without expanding the loading card.
  ImGui::TextUnformatted(source.display_name.c_str());
  Tip(source.path.u8string().c_str());
  ImGui::Spacing();
  const bool pcap=progress.stage==lidar_viewer::InputLoadStage::IndexingPcap;
  const bool measured=(pcap || progress.stage==lidar_viewer::InputLoadStage::Indexing) && progress.total_messages>0;
  char overlay[80];
  if (measured) std::snprintf(overlay,sizeof(overlay),"%.0f%% of %s scanned",
    std::min(100.,100.*progress.messages/progress.total_messages),pcap ? "capture" : "messages");
  else std::snprintf(overlay,sizeof(overlay),"%s",canceled ? "Stopping reader..." : "Working...");
  ImGui::PushStyleColor(ImGuiCol_PlotHistogram,{.25f,.68f,.78f,1});
  ImGui::ProgressBar(measured ? std::min(1.f,static_cast<float>(progress.messages)/progress.total_messages) :
    -static_cast<float>(ImGui::GetTime()*.6),{-1,12*s},"");
  ImGui::PopStyleColor();
  ImGui::TextDisabled("%s",overlay);
  if (progress.total_frames) ImGui::Text("%s / %s LiDAR frames",CountText(progress.frames).c_str(),CountText(progress.total_frames).c_str());
  else ImGui::Text("%s LiDAR frames",CountText(progress.frames).c_str());
  if(pcap) ImGui::TextDisabled("%s",LoadEta(progress,canceled).c_str());
  else ImGui::TextDisabled("%s IMU samples  |  %s",CountText(progress.imu_samples).c_str(),LoadEta(progress,canceled).c_str());
  ImGui::Spacing();
  ImGui::BeginDisabled(canceled);
  if (ImGui::Button("Cancel opening",{140*s,0})) state.input_load->Cancel();
  ImGui::EndDisabled();ImGui::SameLine();ImGui::TextDisabled("Esc");
  ImGui::End();ImGui::PopStyleVar();
}

void TraceUi(const char * id)
{
  if (!std::getenv("LIDAR_VIEWER_UI_TRACE") || ImGui::GetFrameCount()%2 || !ImGui::IsItemVisible()) return;
  const auto a=ImGui::GetItemRectMin(),b=ImGui::GetItemRectMax();
  std::cout<<"UI "<<id<<' '<<a.x<<' '<<a.y<<' '<<b.x<<' '<<b.y<<std::endl;
}

void BuildBagTopicChoice(ViewerState & state, float scale)
{
  if (!state.bag_topic_choice) return;
  auto & choice = *state.bag_topic_choice;
  constexpr auto window = "Bag LiDAR topics";
  if (!ImGui::IsPopupOpen(window)) ImGui::OpenPopup(window);
  const auto display = ImGui::GetIO().DisplaySize;
  const float width = std::min(520.f*scale,display.x-25);
  ImGui::SetNextWindowPos({display.x*.5f,display.y*.5f},ImGuiCond_Appearing,{.5f,.5f});
  ImGui::SetNextWindowSizeConstraints({width,0},{width,display.y-25});
  if (!ImGui::BeginPopupModal(window,nullptr,ImGuiWindowFlags_AlwaysAutoResize | ImGuiWindowFlags_NoSavedSettings)) return;
  ImGui::TextWrapped("%s",FileDisplayName(choice.path).c_str());
  ImGui::Spacing();
  const bool multiple = choice.topics.size()>1;
  if (multiple) {
    if (ImGui::SmallButton("Select all")) std::fill(choice.selected.begin(),choice.selected.end(),true);
    TraceUi("bag_topics_all");
    ImGui::SameLine();
    if (ImGui::SmallButton("Clear")) std::fill(choice.selected.begin(),choice.selected.end(),false);
    TraceUi("bag_topics_clear");
  }
  const float row_height = ImGui::GetFrameHeight()+2*ImGui::GetStyle().CellPadding.y;
  const float height = std::min((choice.topics.size()+1)*row_height,display.y*.4f);
  if (ImGui::BeginTable("Point-cloud topics",multiple ? 3 : 2,
      ImGuiTableFlags_ScrollY | ImGuiTableFlags_RowBg | ImGuiTableFlags_SizingStretchProp, {0,height})) {
    ImGui::TableSetupColumn("Topic",ImGuiTableColumnFlags_WidthStretch);
    ImGui::TableSetupColumn("Scans",ImGuiTableColumnFlags_WidthFixed,64*scale);
    if (multiple) ImGui::TableSetupColumn("Reference",ImGuiTableColumnFlags_WidthFixed,82*scale);
    ImGui::TableSetupScrollFreeze(0,1);
    ImGui::TableHeadersRow();
    ImGuiListClipper clipper;
    clipper.Begin(static_cast<int>(choice.topics.size()));
    while (clipper.Step()) {
      for (int i = clipper.DisplayStart; i < clipper.DisplayEnd; ++i) {
        const auto & topic = choice.topics[i];
        ImGui::PushID(i);
        ImGui::TableNextRow();
        ImGui::TableSetColumnIndex(0);
        bool enabled = choice.selected[i];
        if (ImGui::Checkbox(topic.name.c_str(),&enabled)) choice.selected[i] = enabled;
        TraceUi(("bag_topic_toggle_"+std::to_string(i)).c_str());
        ImGui::SetItemTooltip("%s\n%s",topic.name.c_str(),topic.type.c_str());
        ImGui::TableSetColumnIndex(1);
        ImGui::AlignTextToFramePadding();
        ImGui::TextDisabled("%s",topic.count ? CountText(topic.count).c_str() : "—");
        if (multiple) {
          ImGui::TableSetColumnIndex(2);
          if (ImGui::RadioButton("##Reference",choice.selected[i] && choice.reference==static_cast<std::size_t>(i))) {
            choice.selected[i]=true;
            choice.reference=static_cast<std::size_t>(i);
          }
          TraceUi(("bag_topic_reference_"+std::to_string(i)).c_str());
          ImGui::SetItemTooltip("Use %s as the reference frame and scan timeline",topic.name.c_str());
        }
        ImGui::PopID();
      }
    }
    ImGui::EndTable();
  }
  const auto first = std::find(choice.selected.begin(),choice.selected.end(),true);
  const auto count = static_cast<std::size_t>(std::count(choice.selected.begin(),choice.selected.end(),true));
  if (count && !choice.selected[choice.reference]) choice.reference=static_cast<std::size_t>(first-choice.selected.begin());
  ImGui::Spacing();
  const std::string action = count > 1 ? "Open "+std::to_string(count)+" topics###OpenBagTopics" : "Open topic###OpenBagTopics";
  ImGui::BeginDisabled(!count);
  ImGui::PushStyleColor(ImGuiCol_Button,ui::SelectionColor());
  const bool open = ImGui::Button(action.c_str());
  ImGui::PopStyleColor();
  TraceUi("bag_topics_open");
  ImGui::EndDisabled();
  ImGui::SameLine();
  const bool cancel = ImGui::Button("Cancel") || ImGui::IsKeyPressed(ImGuiKey_Escape);
  if (open || cancel) ImGui::CloseCurrentPopup();
  ImGui::EndPopup();
  if (open) {
    std::vector<std::string> chosen{choice.topics[choice.reference].name};
    for (std::size_t i = 0; i < choice.topics.size(); ++i) {
      if (i != choice.reference && choice.selected[i]) chosen.push_back(choice.topics[i].name);
    }
    const auto source = std::find_if(state.bag_sources.begin(),state.bag_sources.end(),
      [&](const auto & recording) {return recording.path==choice.path;});
    if (source!=state.bag_sources.end()) {
      const bool autoplay = choice.autoplay;
      OpenBagSource(state,static_cast<std::size_t>(source-state.bag_sources.begin()),true,std::move(chosen));
      if (state.loading_bag_source) state.input_load_autoplay=autoplay;
    }
  }
  if (open || cancel) state.bag_topic_choice.reset();
}

void SaveExportFolder(ViewerState & state)
{
  const auto path=ExpandFolderPath(state.export_directory.data()).u8string();
  if(path.find_first_of("\r\n")!=std::string::npos) throw std::runtime_error("Export folder must be a single path");
  const auto config=lidar_viewer::UserConfigurationDirectory();fs::create_directories(config);
  lidar_viewer::settings::AtomicWriteText(config/"roi_export_folder.txt",path);
}

void UpdateRoiExport(ViewerState & state)
{
  try {
    if(!state.export_folder_loaded) {
      state.export_folder_loaded=true;std::ifstream file(lidar_viewer::UserConfigurationDirectory()/"roi_export_folder.txt");std::string path;
      if(std::getline(file,path) && path.size()<state.export_directory.size()) std::copy(path.begin(),path.end(),state.export_directory.begin());
    }
    if (const auto selected=state.export_picker.Poll()) {
      if (!selected->error.empty()) state.export_error=selected->error;
      else if (!selected->path.empty()) {
        const auto path=selected->path.u8string();
        if (path.size()>=state.export_directory.size()) state.export_error="The selected path is too long";
        else {std::fill(state.export_directory.begin(),state.export_directory.end(),0);
          std::copy(path.begin(),path.end(),state.export_directory.begin());SaveExportFolder(state);}
      }
    }
  } catch (const std::exception & error) {state.export_error=error.what();}
  if (!state.export_future.valid() ||
      state.export_future.wait_for(std::chrono::seconds(0))!=std::future_status::ready) return;
  try {
    const auto result=state.export_future.get();
    state.export_samples_ready=!result.canceled && result.frames>0;
    if (state.export_samples_ready) state.export_destination=result.destination;
    state.export_message=result.canceled ? "Export canceled" :
      "Saved "+CountText(result.points)+" points in "+std::to_string(result.frames)+" frames";
    SetTransientStatus(state,state.export_message);
    std::cout<<"ROI export: "<<state.export_message<<" | "<<result.destination.u8string()<<std::endl;
  } catch (const std::exception & error) {
    state.export_samples_ready=false;
    state.export_error=error.what();state.export_message.clear();
    SetTransientStatus(state,"ROI export failed: "+state.export_error);
    std::cerr<<"ROI export failed: "<<state.export_error<<std::endl;
  }
}

void StartRoiExport(ViewerState & state,bool current_frame_only)
{
  if(state.export_future.valid() || state.export_picker.Active()) {SetTransientStatus(state,"Export is already running");return;}
  if(current_frame_only && !state.export_directory[0]) {state.open_roi_export=true;state.export_error="Choose an export folder first";return;}
  try {
    lidar_viewer::RoiExportRequest request;
    request.regions=state.display_roi;request.aligned_coordinates=state.export_aligned;
    request.calibration=state.calibration;request.imu_level_enabled=state.imu_level_enabled;
    request.imu_mount=state.imu_mount;request.global_ground_offset=state.global_ground_offset;
    request.profile=state.dataset_profile;
    request.class_name=state.export_class_name.data();request.roi_names_as_labels=state.export_roi_name_labels;
    const auto parent=ExpandFolderPath(state.export_directory.data());
    if (parent.empty()) throw std::runtime_error("Choose an export folder");
    fs::create_directories(parent);SaveExportFolder(state);
    if (state.live_mode) {
      if (!state.live_has_frame) throw std::runtime_error("Waiting for the first live frame");
      request.live_snapshot=state.base_frame;request.live_sequence=state.live_display_sequence;
      request.live_topic=state.live_using_ros ? state.live_points_topic.data() :
        std::string(lidar_viewer::DirectLidarModelName(state.live_stats.sensor_model)) + " UDP";
    } else {
      if (state.frames.empty()) throw std::runtime_error("Open a recording first");
      if (current_frame_only || state.export_scope==0) request.sources.push_back({state.frames[state.current_index],state.current_index});
      else {
        if (state.export_first<1 || state.export_last<state.export_first || state.export_stride<1 ||
            static_cast<std::size_t>(state.export_last)>state.frames.size())
          throw std::runtime_error("Choose a valid frame range and sampling step");
        for (std::size_t i=static_cast<std::size_t>(state.export_first-1);
            i<static_cast<std::size_t>(state.export_last);i+=static_cast<std::size_t>(state.export_stride))
          request.sources.push_back({state.frames[i],i});
      }
    }
    request.destination=lidar_viewer::AvailableRoiExportDestination(parent,request);
    state.export_total=request.live_snapshot ? 1 : request.sources.size();
    state.export_region_count=static_cast<std::size_t>(std::count_if(request.regions.boxes.begin(),request.regions.boxes.end(),
      [](const auto & b){return b.enabled;}));
    state.export_destination=request.destination;state.export_progress=std::make_shared<lidar_viewer::RoiExportProgress>();
    state.export_samples_ready=false;
    state.export_error.clear();state.export_message.clear();state.export_started_at=glfwGetTime();
    if (!state.export_worker) state.export_worker=std::make_unique<lidar_viewer::BackgroundWorker>();
    state.export_future=state.export_worker->Submit([request=std::move(request),progress=state.export_progress] {
      return lidar_viewer::ExportRoiDataset(request,progress);
    });
  } catch (const std::exception & error) {state.export_error=error.what();if(current_frame_only) {state.open_roi_export=true;SetTransientStatus(state,"Export failed");}}
}

void BuildReviewExportAction(ViewerState & state, bool in_export_dialog)
{
  if (!state.export_samples_ready) return;
  const bool busy = state.point_review && DatasetInputBusy(*state.point_review);
  constexpr auto label = "Review in Samples";
  const float scale = state.ui_layout.scale;
  const float width = in_export_dialog ? ImGui::CalcTextSize(label).x+40*scale : -1.f;
  ImGui::BeginDisabled(busy);
  if (lidar_viewer::ActionButton("##ReviewExport",lidar_viewer::UiIcon::Folder,label,{width,0},scale)) {
    state.pending_sample_folder = state.export_destination;
    if (in_export_dialog) ImGui::CloseCurrentPopup();
    SelectStudioPage(state,StudioPage::Samples);
  }
  TraceUi(in_export_dialog ? "export_review" : "quick_export_review");
  ImGui::EndDisabled();
  ImGui::SetItemTooltip("%s",busy ? "Wait for Samples to finish opening or updating data." :
    state.export_destination.u8string().c_str());
}

void BuildRoiExportDialog(ViewerState & state)
{
  const float s=state.ui_layout.scale;
  if (state.open_roi_export) {
    ImGui::OpenPopup("Export ROI dataset");state.open_roi_export=false;
    if (!state.export_directory[0]) {
      auto parent=lidar_viewer::UserHome()/"Documents";
      if (!fs::is_directory(parent)) parent=lidar_viewer::UserHome();
      const auto path=parent.u8string();
      if (path.size()<state.export_directory.size()) std::copy(path.begin(),path.end(),state.export_directory.begin());
    }
    state.export_last=static_cast<int>(std::min<std::size_t>(state.frames.size(),std::numeric_limits<int>::max()));
  }
  const auto display=ImGui::GetIO().DisplaySize;
  const bool running=state.export_future.valid(),picking=state.export_picker.Active();
  const float width=std::min(600*s,display.x-32*s);
  const float height=std::min((running ? 240.f : 770.f)*s,display.y-32*s);
  ImGui::SetNextWindowPos({display.x*.5f,display.y*.5f},ImGuiCond_Always,{.5f,.5f});
  ImGui::SetNextWindowSize({width,height});
  if (!ImGui::BeginPopupModal("Export ROI dataset",nullptr,
      ImGuiWindowFlags_NoResize|ImGuiWindowFlags_NoMove|ImGuiWindowFlags_NoSavedSettings)) return;
  if (state.export_samples_ready) {
    ImGui::TextColored(ui::SuccessColor(),"%s",state.export_message.c_str());
    ImGui::TextWrapped("%s",state.export_destination.filename().u8string().c_str());
    BuildReviewExportAction(state,true);
    ImGui::SameLine();
    if (ImGui::SmallButton("Copy output path")) ImGui::SetClipboardText(state.export_destination.u8string().c_str());
    TraceUi("export_copy_path");
    ImGui::Separator();
  }
  const auto regions=std::count_if(state.display_roi.boxes.begin(),state.display_roi.boxes.end(),[](const auto & b){return b.enabled;});
  ImGui::TextWrapped("Export points inside %zu checked display regions.",
    running ? state.export_region_count : static_cast<std::size_t>(regions));
  ImGui::TextDisabled("NumPy XYZI + PCD + metadata  |  Original intensity");
  if (!running) {
    const float footer = 32*s+ImGui::GetStyle().ItemSpacing.y*2;
    ImGui::BeginChild("Export settings",{0,-footer},ImGuiChildFlags_None);
    ImGui::Spacing();ImGui::BeginDisabled(picking);
    ImGui::TextUnformatted("Frames");
    if (state.live_mode) ImGui::Text("Current live frame #%llu",static_cast<unsigned long long>(state.live_display_sequence));
    else {
      ImGui::RadioButton("Current frame",&state.export_scope,0);TraceUi("export_current");
      ImGui::SameLine();ImGui::TextDisabled("%zu / %zu",state.current_index+1,state.frames.size());
      ImGui::RadioButton("Frame range",&state.export_scope,1);TraceUi("export_range");
      if (state.export_scope==1) {
        if (ImGui::BeginTable("##ExportRange",3,ImGuiTableFlags_SizingStretchSame|ImGuiTableFlags_NoSavedSettings)) {
          ImGui::TableNextRow();
          ImGui::TableSetColumnIndex(0);ImGui::TextDisabled("First frame");
          ImGui::TableSetColumnIndex(1);ImGui::TextDisabled("Last frame");
          ImGui::TableSetColumnIndex(2);ImGui::TextDisabled("Every N frames");
          ImGui::TableNextRow();
          ImGui::TableSetColumnIndex(0);ImGui::SetNextItemWidth(-1);ImGui::InputInt("##ExportFirst",&state.export_first,0,0);TraceUi("export_first");
          ImGui::TableSetColumnIndex(1);ImGui::SetNextItemWidth(-1);ImGui::InputInt("##ExportLast",&state.export_last,0,0);TraceUi("export_last");
          ImGui::TableSetColumnIndex(2);ImGui::SetNextItemWidth(-1);ImGui::InputInt("##ExportStride",&state.export_stride,0,0);TraceUi("export_stride");
          ImGui::EndTable();
        }
      }
    }
    ImGui::Spacing();ImGui::TextUnformatted("Class label (optional)");ImGui::SetNextItemWidth(-1);
    ImGui::InputTextWithHint("##ExportClass","e.g. person, car, train_front",state.export_class_name.data(),state.export_class_name.size());
    TraceUi("export_class_name");
    ImGui::Checkbox("Use ROI names when class is empty",&state.export_roi_name_labels);TraceUi("export_roi_labels");
    ImGui::TextDisabled("ROI names are always preserved. Class labels are annotation hints.");
    ImGui::Spacing();ImGui::TextUnformatted("Coordinates");
    if (ImGui::RadioButton("Sensor coordinates (original)",!state.export_aligned)) state.export_aligned=false;
    TraceUi("export_sensor");
    if (ImGui::RadioButton("Aligned coordinates (as in viewer)",state.export_aligned)) state.export_aligned=true;
    TraceUi("export_aligned");
    ImGui::TextDisabled("Frame time and coordinate transforms are saved with each sample.");
    ImGui::Spacing();ImGui::TextUnformatted("Destination folder");
    ImGui::SetNextItemWidth(ImGui::GetContentRegionAvail().x-96*s);
    ImGui::InputText("##ExportDirectory",state.export_directory.data(),state.export_directory.size());TraceUi("export_directory");
    ImGui::SameLine();
    if (ImGui::Button("Browse...",{88*s,0})) {
      try {state.export_picker.OpenDirectory(ExpandFolderPath(state.export_directory.data()));}
      catch (const std::exception & error) {state.export_error=error.what();}
    }
    TraceUi("export_browse");ImGui::EndDisabled();
    ImGui::TextDisabled("Names: recording, frame and ROI. Full details are saved in JSON.");
    if (!state.export_samples_ready && !state.export_message.empty())
      ImGui::TextDisabled("%s",state.export_message.c_str());
    if (!state.export_error.empty()) ImGui::TextWrapped("Export failed: %s",state.export_error.c_str());
    ImGui::TextWrapped("Exported samples are unlabeled. Add object boxes or point labels in your annotation tool.");
    ImGui::EndChild();
  }
  ImGui::Spacing();
  if (running) {
    ImGui::TextWrapped("%s",state.export_destination.u8string().c_str());
    const auto completed=state.export_progress->completed.load();
    ImGui::ProgressBar(static_cast<float>(completed)/std::max<std::size_t>(1,state.export_total),{-1,0});
    ImGui::Text("%zu / %zu frames  |  %s points  |  %.1f s",completed,state.export_total,
      CountText(state.export_progress->points.load()).c_str(),glfwGetTime()-state.export_started_at);
    ImGui::BeginDisabled(state.export_progress->cancel.load());
    if (ImGui::Button("Cancel export")) state.export_progress->cancel.store(true);
    TraceUi("export_cancel");ImGui::EndDisabled();ImGui::SameLine();
  } else {
    ImGui::BeginDisabled(picking || regions==0 || state.loading_bag_source.has_value() || state.roi_gesture.active);
    if (lidar_viewer::ActionButton("##StartExport",lidar_viewer::UiIcon::Export,"Export dataset",{160*s,32*s},s)) StartRoiExport(state);
    TraceUi("export_start");ImGui::EndDisabled();ImGui::SameLine();
  }
  if (ImGui::Button(running ? "Hide" : "Close",{90*s,32*s})) ImGui::CloseCurrentPopup();
  TraceUi("export_close");
  ImGui::EndPopup();
}

void BuildRoiEditor(ViewerState & state)
{
  if (ImGui::IsMouseClicked(ImGuiMouseButton_Left) || ImGui::IsKeyPressed(ImGuiKey_Tab)) state.roi_numeric_edit=false;
  const float s=state.ui_layout.scale;
  using lidar_viewer::IconButton;using lidar_viewer::UiIcon;
  ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing,{8*s,8*s});
  ImGui::PushStyleVar(ImGuiStyleVar_FramePadding,{8*s,5*s});
  const float width=ImGui::GetContentRegionAvail().x;
  ImGui::BeginDisabled(state.roi_gesture.active);
  for (const auto purpose:{ViewerState::RoiPurpose::Display,ViewerState::RoiPurpose::Ground}) {
    const bool display=purpose==ViewerState::RoiPurpose::Display,active=purpose==state.roi_purpose;
    if (!display) ImGui::SameLine();
    if (active) ImGui::PushStyleColor(ImGuiCol_Button,ui::SelectionColor());
    if (ImGui::Button(display ? "Display ROI" : "Ground exclusion",{(width-8*s)*.5f,32*s}) && !active) {
      state.roi_purpose=purpose;state.roi_tool=ViewerState::RoiTool::Navigate;
      state.roi_numeric_edit=false;state.roi_reveal_selection=true;state.roi_details_requested=false;
      RebuildRoiGeometry(state);
    }
    TraceUi(display ? "roi_purpose_display" : "roi_purpose_ground");
    if (active) ImGui::PopStyleColor();
  }
  ImGui::EndDisabled();
  const bool display=state.roi_purpose==ViewerState::RoiPurpose::Display;
  ImGui::PushID(display ? "DisplayRegions" : "GroundRegions");
  const auto before=EditedRoi(state);
  enum class RegionAction {None,Details,Rename,ToggleDisplayMode,Duplicate,Delete};
  RegionAction action=RegionAction::None;std::size_t action_index=0;
  const bool pending=!lidar_viewer::SameRoiExclusions(state.roi,state.applied_exclusions);
  SectionTitle(display ? "Point visibility" : "Ignore areas for ground");
  if (display) {
    ImGui::Checkbox("Filter points",&state.display_roi.enabled);TraceUi("display_roi_enabled");
    Tip("Show the points inside enabled display regions, or the full cloud when none are set to show. "
      "Hide regions remove their points from the view. Right-click a region to change its mode.");
  }
  ImGui::BeginDisabled(state.roi_gesture.active || EditedRoi(state).boxes.size()>=lidar_viewer::kMaxRoiBoxes);
  if (ImGui::Button("+ Add region",{display ? width : width-86*s,32*s})) SelectRoiTool(state,ViewerState::RoiTool::Draw);
  TraceUi("roi_add");Tip(display ? "Draw a box around points you want to show. Right-click the region to hide its points instead." :
    "Draw a box around points that should skip ground detection, then Apply. Points remain visible.");
  ImGui::EndDisabled();
  if (display) {
    ImGui::TextDisabled("%s / %s points shown",CountText(state.DisplayedFrame().points.size()).c_str(),CountText(state.ProcessedFrame().points.size()).c_str());
  } else {
    ImGui::SameLine();ImGui::BeginDisabled(!pending || state.roi_gesture.active || state.applying_exclusions);
    ImGui::PushStyleColor(ImGuiCol_Button,ui::SelectionColor());
    if (ImGui::Button("Apply",{78*s,32*s})) state.apply_exclusions_requested=true;
    TraceUi("roi_apply");ImGui::PopStyleColor();ImGui::EndDisabled();
    if (state.applying_exclusions) ImGui::TextColored(ui::InfoColor(),"Applying regions...");
    else if (pending) ImGui::TextColored(ui::WarningColor(),"Changes ready to apply");
    else ImGui::TextDisabled("%s points skip ground detection",CountText(state.exclusion_removed_count).c_str());
  }
  ImGui::Spacing();ImGui::AlignTextToFramePadding();ImGui::Text("Regions (%zu)",EditedRoi(state).boxes.size());
  const float rows=static_cast<float>(std::clamp<std::size_t>(EditedRoi(state).boxes.size(),3,8));
  const float preferred_height=rows*38*s+12*s;
  const float list_height=std::min(preferred_height,std::clamp(ImGui::GetContentRegionAvail().y-(display ? 140 : 100)*s,110*s,285*s));
  if (std::abs(list_height-state.roi_list_height)>1) {state.roi_reveal_selection=true;state.roi_list_height=list_height;}
  if (ImGui::BeginListBox("##RoiList",{-1,list_height})) {
    ImGui::PushStyleVar(ImGuiStyleVar_SelectableTextAlign,{0,.5f});
    ImGui::PushStyleColor(ImGuiCol_Header,ui::SelectionColor());
    for (std::size_t i=0;i<EditedRoi(state).boxes.size();++i) {
      ImGui::PushID(static_cast<int>(i));auto & box=EditedRoi(state).boxes[i];
      ImGui::BeginDisabled(state.roi_gesture.active);
      const bool hides_points=display && box.mode==lidar_viewer::RoiBoxMode::Exclude;
      std::string label=hides_points ? "    [Hide] " : "    ";
      label+=box.name.empty() ? "Unnamed region" : box.name;
      label+="###Region";
      if (ImGui::Selectable(label.c_str(),i==SelectedRoi(state),0,{ImGui::GetContentRegionAvail().x-38*s,30*s})) {
        SelectedRoi(state)=i;state.roi_numeric_edit=false;SelectRoiTool(state,ViewerState::RoiTool::Move);
      }
      const auto dot=ImGui::GetItemRectMin();const auto & tint=lidar_viewer::RoiBoxColor(box);
      ImGui::GetWindowDrawList()->AddCircleFilled({dot.x+8*s,dot.y+15*s},4*s,
        ImGui::ColorConvertFloat4ToU32({tint.r,tint.g,tint.b,box.enabled ? 1.f : .4f}));
      TraceUi(("roi_row_"+std::to_string(i)).c_str());
      if(i==SelectedRoi(state)) TraceUi("roi_selected_row");
      if (ImGui::IsItemHovered() && ImGui::IsMouseDoubleClicked(ImGuiMouseButton_Left)) FocusSelectedRoi(state);
      if (i==SelectedRoi(state) && state.roi_reveal_selection) ImGui::SetScrollHereY(.5f);
      if(ImGui::IsItemClicked(ImGuiMouseButton_Right)) {SelectedRoi(state)=i;state.roi_numeric_edit=false;}
      if(ImGui::BeginPopupContextItem("Region actions")) {
        const auto choose=[&](const char * label,RegionAction next,const char * trace,const char * shortcut=nullptr,bool enabled=true) {
          if(ImGui::MenuItem(label,shortcut,false,enabled)) {action=next;action_index=i;}
          TraceUi(trace);
        };
        choose("Details...",RegionAction::Details,"roi_details");
        choose("Rename...",RegionAction::Rename,("roi_rename_"+std::to_string(i)).c_str());
        if (display) choose(hides_points ? "Show points inside" : "Hide points inside",
          RegionAction::ToggleDisplayMode,hides_points ? "roi_show_inside" : "roi_hide_inside");
        choose("Duplicate",RegionAction::Duplicate,"roi_duplicate","Ctrl+D",EditedRoi(state).boxes.size()<lidar_viewer::kMaxRoiBoxes);
        ImGui::Separator();
        choose("Delete",RegionAction::Delete,"roi_delete","Del");
        ImGui::EndPopup();
      }
      ImGui::SameLine();
      const std::string toggle_tip=std::string(box.enabled ? "Disable " : "Enable ")+
        (display ? "display region: " : "ground exclusion: ")+box.name+
        ". Right-click the name for region actions.";
      const bool inactive=!box.enabled;
      if (inactive) ImGui::PushStyleColor(ImGuiCol_Text,ImGui::GetStyleColorVec4(ImGuiCol_TextDisabled));
      if (IconButton("##Enabled",UiIcon::Power,toggle_tip.c_str(),s,box.enabled)) box.enabled=!box.enabled;
      TraceUi(("roi_enabled_"+std::to_string(i)).c_str());
      if (inactive) ImGui::PopStyleColor();
      ImGui::EndDisabled();ImGui::PopID();
    }
    ImGui::PopStyleColor();ImGui::PopStyleVar();
    state.roi_reveal_selection=false;ImGui::EndListBox();TraceUi("roi_list");
  }
  if (EditedRoi(state).boxes.empty()) ImGui::TextWrapped("Add a region, then drag a rectangle in the 2D view.");
  else ImGui::TextDisabled("Right-click a region for actions.");
  // Apply menu actions after iterating: deletion/duplication invalidate box
  // references, and must always target the row that opened the menu.
  if(action!=RegionAction::None && action_index<EditedRoi(state).boxes.size()) {
    SelectedRoi(state)=action_index;state.roi_numeric_edit=false;
    if(action==RegionAction::Details) state.roi_details_requested=true;
    else if(action==RegionAction::Rename) state.roi_rename_requested=true;
    else if(action==RegionAction::ToggleDisplayMode) {
      auto & mode=EditedRoi(state).boxes[action_index].mode;
      mode=mode==lidar_viewer::RoiBoxMode::Include ? lidar_viewer::RoiBoxMode::Exclude : lidar_viewer::RoiBoxMode::Include;
    }
    else if(action==RegionAction::Duplicate) DuplicateSelectedRoi(state);
    else if(action==RegionAction::Delete) DeleteSelectedRoi(state);
  }
  const auto size_modal=[&](float desired) {
    const auto screen=ImGui::GetIO().DisplaySize;const float w=std::min(desired*s,screen.x-32*s);
    // Fill-width fields cannot determine an auto-sized window's width: that
    // feedback loop made the dialog shrink a few pixels on every frame.
    ImGui::SetNextWindowSizeConstraints({w,0},{w,screen.y-32*s});
    ImGui::SetNextWindowSize({w,0},ImGuiCond_Always);
    ImGui::SetNextWindowPos({screen.x*.5f,screen.y*.5f},ImGuiCond_Appearing,{.5f,.5f});
  };
  if (state.roi_rename_requested && !EditedRoi(state).boxes.empty()) {
    state.roi_rename_name.fill(0);
    const auto & name=EditedRoi(state).boxes[SelectedRoi(state)].name;
    std::copy_n(name.begin(),std::min(name.size(),state.roi_rename_name.size()-1),state.roi_rename_name.begin());
    ImGui::OpenPopup("Rename region");state.roi_rename_requested=false;
  }
  size_modal(340);
  if (ImGui::BeginPopupModal("Rename region",nullptr,ImGuiWindowFlags_AlwaysAutoResize|ImGuiWindowFlags_NoSavedSettings)) {
    ImGui::TextUnformatted("Region name");ImGui::SetNextItemWidth(-1);
    if(ImGui::IsWindowAppearing()) ImGui::SetKeyboardFocusHere();
    const bool entered=ImGui::InputText("##Rename",state.roi_rename_name.data(),state.roi_rename_name.size(),
      ImGuiInputTextFlags_EnterReturnsTrue|ImGuiInputTextFlags_AutoSelectAll);
    TraceUi("roi_rename_name");
    const bool blank=std::string(state.roi_rename_name.data()).find_first_not_of(" \t")==std::string::npos;
    ImGui::BeginDisabled(blank);
    const bool save=ImGui::Button("Save",{140*s,0});TraceUi("roi_rename_save");ImGui::EndDisabled();
    if((entered || save) && !blank && !EditedRoi(state).boxes.empty()) {
      auto box=EditedRoi(state).boxes[SelectedRoi(state)];box.name=state.roi_rename_name.data();
      try {
        lidar_viewer::ValidateRoiBox(box);EditedRoi(state).boxes[SelectedRoi(state)]=std::move(box);
        state.roi_reveal_selection=true;state.ui_error.clear();ImGui::CloseCurrentPopup();
      } catch(const std::exception & error) {state.ui_error=error.what();}
    }
    ImGui::SameLine();
    if(ImGui::Button("Cancel",{140*s,0}) || ImGui::IsKeyPressed(ImGuiKey_Escape)) ImGui::CloseCurrentPopup();
    TraceUi("roi_rename_cancel");ImGui::EndPopup();
  }
  if (state.roi_details_requested && !EditedRoi(state).boxes.empty()) {ImGui::OpenPopup("Region details");state.roi_details_requested=false;}
  size_modal(440);
  if (ImGui::BeginPopupModal("Region details",nullptr,ImGuiWindowFlags_AlwaysAutoResize|ImGuiWindowFlags_NoSavedSettings)) {
    if (EditedRoi(state).boxes.empty()) ImGui::CloseCurrentPopup();
    else {
      auto box=EditedRoi(state).boxes[SelectedRoi(state)];bool edited=false;
      std::array<char,128> name{};std::copy(box.name.begin(),box.name.end(),name.begin());
      ImGui::TextUnformatted("Name");ImGui::SetNextItemWidth(-1);
      if (ImGui::InputText("##RoiName",name.data(),name.size())) {box.name=name.data();edited=true;}
      TraceUi("roi_name");
      ImGui::TextUnformatted("Color");
      for(std::size_t i=0;i<lidar_viewer::kRoiColors.size();++i) {
        if(i) ImGui::SameLine();
        ImGui::PushID(static_cast<int>(i));const auto & color=lidar_viewer::kRoiColors[i];
        if(ImGui::ColorButton("##RoiColor",{color.r,color.g,color.b,1},ImGuiColorEditFlags_NoTooltip|ImGuiColorEditFlags_NoDragDrop,{30*s,30*s})) {
          box.color_index=static_cast<int>(i);edited=true;
        }
        TraceUi(("roi_color_"+std::to_string(i)).c_str());
        if(static_cast<int>(i)==lidar_viewer::RoiColorIndex(box)) {
          const auto a=ImGui::GetItemRectMin(),b=ImGui::GetItemRectMax();
          ImGui::GetWindowDrawList()->AddRect({a.x-2*s,a.y-2*s},{b.x+2*s,b.y+2*s},ImGui::GetColorU32(ImGuiCol_CheckMark),4*s,0,2*s);
        }
        Tip(color.name);ImGui::PopID();
      }
      float center[]{box.center.x,box.center.y,box.center.z},size[]{box.size.x,box.size.y,box.size.z};
      ImGui::TextUnformatted("Position X / Y / Z (sensor, m)");ImGui::SetNextItemWidth(-1);
      edited|=ImGui::InputFloat3("##RoiCenter",center,"%.3f");TraceUi("roi_center");
      ImGui::TextUnformatted("Size X / Y / Z (m)");ImGui::SetNextItemWidth(-1);
      edited|=ImGui::InputFloat3("##RoiSize",size,"%.3f");TraceUi("roi_size");
      ImGui::TextUnformatted("Rotation (degrees)");ImGui::SetNextItemWidth(-1);
      edited|=ImGui::InputFloat("##RoiYaw",&box.yaw_deg,0,0,"%.2f");TraceUi("roi_yaw");
      box.center={center[0],center[1],center[2]};box.size={size[0],size[1],size[2]};
      if (edited) {
        try {lidar_viewer::ValidateRoiBox(box);box.yaw_deg=std::remainder(box.yaw_deg,360.f);EditedRoi(state).boxes[SelectedRoi(state)]=box;state.ui_error.clear();}
        catch (const std::exception & error) {state.ui_error=error.what();}
      }
      {
        auto box=EditedRoi(state).boxes[SelectedRoi(state)];
        ImGui::TextDisabled("Height range (sensor Z, m)");
        float bottom=box.center.z-box.size.z*.5f,top=box.center.z+box.size.z*.5f;bool changed=false;
        const float input_x=ImGui::GetCursorPosX()+68*s;
        ImGui::AlignTextToFramePadding();ImGui::TextUnformatted("Bottom");ImGui::SameLine(input_x);
        ImGui::SetNextItemWidth(-1);
        changed|=ImGui::InputFloat("##RoiBottom",&bottom,.05f,.25f,"%.2f");
        TraceUi("roi_bottom");
        ImGui::AlignTextToFramePadding();ImGui::TextUnformatted("Top");ImGui::SameLine(input_x);
        ImGui::SetNextItemWidth(-1);
        changed|=ImGui::InputFloat("##RoiTop",&top,.05f,.25f,"%.2f");
        TraceUi("roi_top");
        if (changed) {
          if (std::isfinite(bottom) && std::isfinite(top) && top-bottom>=.05f-1e-6f) {
            box.center.z=(bottom+top)*.5f;box.size.z=top-bottom;
            try {lidar_viewer::ValidateRoiBox(box);EditedRoi(state).boxes[SelectedRoi(state)]=box;state.ui_error.clear();}
            catch (const std::exception & error) {state.ui_error=error.what();}
          } else state.ui_error="Top must be at least 0.05 m above Bottom";
        }
      }
      ImGui::Checkbox("Show enabled region outlines",&EditedRoi(state).show_boxes);TraceUi("roi_outlines");
      if (ImGui::CollapsingHeader("Coordinates for export")) {
        if (ImGui::Button("Copy 8 corners")) {
          std::ostringstream out;out<<std::setprecision(std::numeric_limits<float>::max_digits10);
          for (const auto & point:lidar_viewer::RoiCorners(EditedRoi(state).boxes[SelectedRoi(state)])) out<<point.x<<", "<<point.y<<", "<<point.z<<'\n';
          ImGui::SetClipboardText(out.str().c_str());
        }
      }
      if (ImGui::Button("Done",{-1,0})) {state.roi_reveal_selection=true;ImGui::CloseCurrentPopup();}
      TraceUi("roi_done");
    }
    ImGui::EndPopup();
  }
  if (!lidar_viewer::SameRoi(before,EditedRoi(state))) {
    if (!state.roi_numeric_edit) EditedRoiHistory(state).Record(before);
    state.roi_numeric_edit=ImGui::IsAnyItemActive();
    if(!lidar_viewer::SameRoiGeometry(before,EditedRoi(state))) {MarkRoiPending(state);RebuildRoiGeometry(state);}
  }
  if (!ImGui::IsAnyItemActive()) state.roi_numeric_edit=false;
  if (display) {
    ImGui::Spacing();
    const bool can_export=(state.live_mode ? state.live_has_frame : !state.frames.empty()) &&
      std::any_of(state.display_roi.boxes.begin(),state.display_roi.boxes.end(),[](const auto & b){return b.enabled;});
    ImGui::BeginDisabled(!can_export || state.roi_gesture.active);
    if (lidar_viewer::ActionButton("##ExportRoi",UiIcon::Export,
        state.export_future.valid() ? "Export progress..." : "Export points...",{-1,32*s},s)) state.open_roi_export=true;
    TraceUi("roi_export");ImGui::EndDisabled();
    ImGui::TextDisabled("Export folder");ImGui::SetNextItemWidth(ImGui::GetContentRegionAvail().x-38*s);
    const bool path_enter=ImGui::InputTextWithHint("##QuickExportFolder","Folder path",state.export_directory.data(),state.export_directory.size(),ImGuiInputTextFlags_EnterReturnsTrue);
    const bool path_done=ImGui::IsItemDeactivatedAfterEdit();TraceUi("quick_export_folder");
    if(path_enter || path_done) try {SaveExportFolder(state);}catch(const std::exception & error) {state.export_error=error.what();}
    ImGui::SameLine();ImGui::BeginDisabled(state.export_picker.Active());
    if(IconButton("##QuickExportBrowse",UiIcon::Folder,"Choose export folder",s)) {
      try {auto path=ExpandFolderPath(state.export_directory.data());if(!fs::is_directory(path)) path=lidar_viewer::UserHome();state.export_picker.OpenDirectory(path);}
      catch(const std::exception & error) {state.export_error=error.what();}
    }
    TraceUi("quick_export_browse");ImGui::EndDisabled();ImGui::TextDisabled("Ctrl+E: export current frame");
    BuildReviewExportAction(state,false);
    if(!state.export_error.empty()) ImGui::TextWrapped("%s",state.export_error.c_str());
  }
  ImGui::PopID();
  ImGui::PopStyleVar(2);
}

void BuildAppSettings(ViewerState & studio, float s)
{
  if (!studio.open_app_settings) return;
  ImGui::SetNextWindowPos({ImGui::GetIO().DisplaySize.x-16*s,70*s},ImGuiCond_Always,{1,0});
  ImGui::SetNextWindowSize({350*s,0});
  ImGui::Begin("Application settings",&studio.open_app_settings,
    ImGuiWindowFlags_NoMove|ImGuiWindowFlags_NoCollapse|ImGuiWindowFlags_NoSavedSettings|ImGuiWindowFlags_AlwaysAutoResize);
  ImGui::TextDisabled("Shared by every recording");ImGui::Spacing();
  ImGui::TextUnformatted("Appearance");ImGui::SetNextItemWidth(-1);
  int theme=ui::IsLight() ? 1 : 0;
  if(ImGui::Combo("##AppTheme",&theme,"Dark\0Light\0")) {
    ui::ApplicationTheme()=theme==1 ? ui::Theme::Light : ui::Theme::Dark;
    RebuildClusterBoxes(studio);
    if(studio.point_review) RebuildClusterBoxes(*studio.point_review);
    studio.app_settings_dirty=true;
  }
  TraceUi("app_theme");
  TraceUi(ui::IsLight() ? "theme_light" : "theme_dark");
  Tip("Change the interface and point-cloud background. Saved automatically for every workspace.");
  ImGui::Spacing();
  ImGui::TextUnformatted("Interface scale");ImGui::SetNextItemWidth(-1);
  if (ImGui::SliderFloat("##AppUiScale",&studio.ui_scale,.75f,1.5f,"%.2fx",ImGuiSliderFlags_AlwaysClamp)) studio.app_settings_dirty=true;
  TraceUi("app_ui_scale");
  const bool editing=ImGui::IsItemActive();
  if (ImGui::Button("Reset to 100%")) {studio.ui_scale=1;studio.app_settings_dirty=true;}
  ImGui::Spacing();ImGui::TextUnformatted("Inspector width");ImGui::SetNextItemWidth(-1);
  if (ImGui::SliderFloat("##InspectorWidth",&studio.inspector_width,280,520,"%.0f px",ImGuiSliderFlags_AlwaysClamp)) studio.app_settings_dirty=true;
  TraceUi("app_inspector_width");
  const bool width_editing=ImGui::IsItemActive();
  Tip("You can also drag the divider beside the inspector. Double-click it to restore the default width.");
  if (ImGui::Button("Reset panel width")) {studio.inspector_width=320;studio.app_settings_dirty=true;}
  if (studio.app_settings_dirty && !editing && !width_editing && !studio.inspector_resizing) SaveAppSettings(studio);
  if (!studio.app_settings_error.empty()) ImGui::TextWrapped("Could not save settings: %s",studio.app_settings_error.c_str());
  ImGui::End();
}

fs::path CurrentDatasetRoot(const ViewerState & state)
{
  if(state.frames.empty() || !state.frames.front().dataset_sample) return {};
  if(!state.dataset_opened_root.empty()) return state.dataset_opened_root;
  if(state.current_bag_source && *state.current_bag_source<state.bag_sources.size()) {
    const auto path=state.bag_sources[*state.current_bag_source].path;return fs::is_directory(path) ? path : path.parent_path();
  }
  return state.frames.front().dataset_sample->root;
}

ImVec4 DatasetLabelColor(int id)
{
  if(id<=0) return ImGui::GetStyleColorVec4(ImGuiCol_TextDisabled);
  return ui::LabelColors()[static_cast<std::size_t>((id-1)%8)];
}

void BuildDatasetReviewDialog(ViewerState & state)
{
  if(state.open_dataset_review) {ImGui::OpenPopup("Open point clouds");state.open_dataset_review=false;state.close_dataset_review=false;}
  const float s=state.ui_layout.scale,w=std::min(680*s,ImGui::GetIO().DisplaySize.x-32*s);
  ImGui::SetNextWindowSizeConstraints({w,0},{w,ImGui::GetIO().DisplaySize.y-32*s});
  if(!ImGui::BeginPopupModal("Open point clouds",nullptr,ImGuiWindowFlags_AlwaysAutoResize|ImGuiWindowFlags_NoSavedSettings)) return;
  if(state.close_dataset_review) {ImGui::CloseCurrentPopup();state.close_dataset_review=false;ImGui::EndPopup();return;}
  ImGui::TextWrapped("Enter a file or folder path. Browse folder samples with Previous / Next or Left / Right.");
  ImGui::TextDisabled("NPY / PCD / XYZI BIN | point labels and 3D boxes | read-only");
  ImGui::TextWrapped("Native datasets: SemanticKITTI sequences, KITTI Object training folders, nuScenes samples/LIDAR_TOP (XYZI + ring). Open the extracted folder directly.");
  ImGui::TextLinkOpenURL("SemanticKITTI data","https://www.semantic-kitti.org/dataset.html");ImGui::SameLine();
  ImGui::TextLinkOpenURL("KITTI Object data","https://www.cvlibs.net/datasets/kitti/eval_object.php?obj_benchmark=3d");ImGui::SameLine();
  ImGui::TextLinkOpenURL("nuScenes data","https://www.nuscenes.org/nuscenes");
  ImGui::BeginDisabled(state.dataset_picker.Active());
  ImGui::SetNextItemWidth(-100*s);
  if(ImGui::IsWindowAppearing()) ImGui::SetKeyboardFocusHere();
  const bool enter=ImGui::InputTextWithHint("##ReviewPath","File or folder path",state.dataset_review_path.data(),state.dataset_review_path.size(),ImGuiInputTextFlags_EnterReturnsTrue);
  TraceUi("dataset_review_path");ImGui::SameLine();
  if(ImGui::Button("Browse...",{92*s,0})) ImGui::OpenPopup("Choose point input");
  TraceUi("dataset_review_browse");
  if(ImGui::BeginPopup("Choose point input")) {
    const auto choose=[&](bool folder) {
      try {auto path=ExpandFolderPath(state.dataset_review_path.data());if(fs::is_regular_file(path)) path=path.parent_path();
        if(!fs::is_directory(path)) path=lidar_viewer::UserHome();
        if(folder) state.dataset_picker.OpenDirectory(path);else state.dataset_picker.OpenFile(path);
      } catch(const std::exception & error) {state.ui_error=error.what();}
    };
    if(ImGui::MenuItem("Choose folder...")) choose(true);
    TraceUi("dataset_browse_folder");
    if(ImGui::MenuItem("Choose file...")) choose(false);
    TraceUi("dataset_browse_file");
    ImGui::EndPopup();
  }
  if(ImGui::Button("Open",{140*s,0}) || enter) {
    try {const auto path=ExpandFolderPath(state.dataset_review_path.data());if(!fs::is_directory(path) && !fs::is_regular_file(path)) throw std::runtime_error("Enter an existing point cloud file or folder");
      OpenInputPath(state,path);ImGui::CloseCurrentPopup();}
    catch(const std::exception & error) {state.ui_error=error.what();}
  }
  TraceUi("dataset_review_open");ImGui::SameLine();
  if(ImGui::Button("Cancel",{100*s,0}) || ImGui::IsKeyPressed(ImGuiKey_Escape)) ImGui::CloseCurrentPopup();
  ImGui::EndDisabled();if(!state.ui_error.empty()) ImGui::TextWrapped("%s",state.ui_error.c_str());ImGui::EndPopup();
}

void UpdateDatasetEdits(ViewerState & state)
{
  if(state.dataset_edit_future.valid()) {
    if(state.dataset_edit_future.wait_for(std::chrono::seconds(0))!=std::future_status::ready) return;
    try {
      auto result=state.dataset_edit_future.get();
      const auto shown=state.current_index<state.frames.size() ? state.frames[state.current_index].path : fs::path{};
      std::size_t next=0;bool reload=true;
      if(result.undo) {
        next=std::min(result.index,state.frames.size());state.frames.insert(state.frames.begin()+static_cast<std::ptrdiff_t>(next),result.frame);
        state.dataset_undo.pop_back();SetTransientStatus(state,"Sample restored");
      } else {
        const auto item=std::find_if(state.frames.begin(),state.frames.end(),[&](const auto & f) {return f.path==result.frame.path;});
        if(item!=state.frames.end()) state.frames.erase(item);
        state.dataset_undo.push_back(std::move(result));if(state.dataset_undo.size()>32) state.dataset_undo.pop_front();
        next=state.frames.empty() ? 0 : std::min(state.dataset_undo.back().index,state.frames.size()-1);
        if(shown!=state.dataset_undo.back().frame.path) {
          const auto current=std::find_if(state.frames.begin(),state.frames.end(),[&](const auto & f) {return f.path==shown;});
          if(current!=state.frames.end()) {next=static_cast<std::size_t>(current-state.frames.begin());reload=false;}
        }
        SetTransientStatus(state,"Sample deleted - Ctrl+Z to restore");
      }
      state.current_index=next;state.dataset_list_index.reset();state.last_frame_advance_time=glfwGetTime();
      state.frame_cache.clear();state.frame_cache_order.clear();BuildFileGroups(state);
      state.fit_view_requested=false;state.dataset_fit_pending=false;
      if(state.frames.empty()) {
        state.base_frame={};state.processed_frame={};state.display_frame={};state.frame_dirty=true;state.is_playing=false;
      } else if(reload) TryLoadFrame(state,next);
      else {UpdateCurrentFileGroup(state);QueueNextFramePrefetch(state);}
      state.ui_error.clear();
    } catch(const std::exception & error) {state.ui_error=std::string("Sample edit failed: ")+error.what();}
  }
  if(state.loading_bag_source || GeometryPending(state) || state.requested_frame) return;
  if(!state.dataset_delete_requested && !state.dataset_restore_requested) return;
  try {
    ViewerState::DatasetEdit edit;
    if(state.dataset_restore_requested) {
      state.dataset_restore_requested=false;if(state.dataset_undo.empty()) return;
      edit=state.dataset_undo.back();edit.undo=true;
    } else {
      const auto path=*state.dataset_delete_requested;state.dataset_delete_requested.reset();
      const auto item=std::find_if(state.frames.begin(),state.frames.end(),[&](const auto & f) {return f.path==path;});
      if(item==state.frames.end() || !item->dataset_sample) return;
      edit.frame=*item;edit.index=static_cast<std::size_t>(item-state.frames.begin());
    }
    CancelGeometry(state);
    if(!state.frame_reader) state.frame_reader=std::make_unique<lidar_viewer::BackgroundWorker>();
    state.frame_reader->CancelPending();state.prefetch_future={};state.prefetched_index.reset();
    state.dataset_edit_future=state.frame_reader->Submit([edit=std::move(edit)]() mutable {
      if(edit.undo) lidar_viewer::RestoreDatasetSample(edit.trash);else edit.trash=lidar_viewer::TrashDatasetSample(edit.frame);
      return edit;
    });
  } catch(const std::exception & error) {state.ui_error=std::string("Sample edit failed: ")+error.what();}
}

void BuildDatasetPanel(ViewerState & state)
{
  const float s=state.ui_layout.scale;
  const auto root=CurrentDatasetRoot(state);
  SectionTitle("Samples");
  if(!state.dataset_review_path[0]) {const auto path=root.u8string();if(path.size()<state.dataset_review_path.size()) std::copy(path.begin(),path.end(),state.dataset_review_path.begin());}
  ImGui::SetNextItemWidth(-1);
  if(ImGui::InputText("##DatasetPath",state.dataset_review_path.data(),state.dataset_review_path.size(),ImGuiInputTextFlags_EnterReturnsTrue)) {
    try {OpenInputPath(state,ExpandFolderPath(state.dataset_review_path.data()));}catch(const std::exception & error) {state.ui_error=error.what();}
  }
  TraceUi("dataset_folder_path");Tip(state.dataset_review_path.data());
  const bool editing=state.dataset_edit_future.valid();
  const bool can_delete=!state.frames.empty() && !state.loading_bag_source && !state.requested_frame && !GeometryPending(state);
  ImGui::BeginDisabled(editing || state.loading_bag_source.has_value());
  const float gap=ImGui::GetStyle().ItemSpacing.x,side=32*s;
  const bool have_undo=!state.dataset_undo.empty();
  const float nav=(ImGui::GetContentRegionAvail().x-side*(have_undo ? 2 : 1)-gap*(have_undo ? 3 : 2))*.5f;
  ImGui::BeginDisabled(state.frames.empty() || state.current_index==0);
  if(ImGui::Button("Previous",{nav,0})) TryLoadFrame(state,state.current_index-1);
  TraceUi("dataset_previous");ImGui::EndDisabled();ImGui::SameLine();
  ImGui::BeginDisabled(state.current_index+1>=state.frames.size());
  if(ImGui::Button("Next",{nav,0})) TryLoadFrame(state,state.current_index+1);
  TraceUi("dataset_next");ImGui::EndDisabled();ImGui::SameLine();
  ImGui::BeginDisabled(!can_delete);
  if(lidar_viewer::IconButton("##DeleteSample",lidar_viewer::UiIcon::Trash,"Delete this sample and its labels  [Delete]",s))
    state.dataset_delete_requested=state.frames[state.current_index].path;
  TraceUi("dataset_delete");ImGui::EndDisabled();
  if(have_undo) {ImGui::SameLine();
    if(lidar_viewer::IconButton("##RestoreSample",lidar_viewer::UiIcon::Undo,"Restore the last deleted sample  [Ctrl+Z]",s)) state.dataset_restore_requested=true;
    TraceUi("dataset_undo");
  }
  ImGui::EndDisabled();
  ImGui::TextDisabled("%zu samples",state.frames.size());TraceUi(("dataset_count_"+std::to_string(state.frames.size())).c_str());
  if(can_delete && !editing) TraceUi("dataset_ready");
  ImGui::SameLine();
  if(ImGui::SmallButton("Fit [F]")) state.fit_view_requested=true;
  TraceUi("dataset_fit");Tip("Fit this sample. Browsing preserves the camera and zoom.");
  const auto selected=state.current_index;
  const auto labels=state.base_frame.annotations;
  const bool has_point_labels=labels && labels->HasAssignedPointLabels();
  const auto sample=selected<state.frames.size() ? state.frames[selected].dataset_sample : nullptr;
  const auto label_rows=has_point_labels ? std::min<std::size_t>(4,labels->label_counts.size())+1 : 1;
  const float summary_rows=3.f+static_cast<float>(label_rows)+(labels && labels->box_annotations ? 1.f : 0.f)+
    (sample && (!sample->category.empty() || !sample->class_hints.empty()) ? 1.f : 0.f)+(labels && !labels->error.empty() ? 1.f : 0.f);
  const float list_height=std::max(140*s,ImGui::GetContentRegionAvail().y-summary_rows*ImGui::GetTextLineHeightWithSpacing()-24*s);
  ImGui::BeginDisabled(editing);
  if(ImGui::BeginListBox("##DatasetSamples",{-1,list_height})) {
    ImGuiListClipper clip;clip.Begin(static_cast<int>(state.frames.size()));clip.IncludeItemByIndex(static_cast<int>(selected));
    while(clip.Step()) for(int i=clip.DisplayStart;i<clip.DisplayEnd;++i) {
      const auto & frame=state.frames[static_cast<std::size_t>(i)];ImGui::PushID(i);
      if(ImGui::Selectable(frame.label.c_str(),static_cast<std::size_t>(i)==selected)) TryLoadFrame(state,static_cast<std::size_t>(i));
      Tip(frame.path.u8string().c_str());
      if(ImGui::BeginPopupContextItem("Sample actions")) {
        if(ImGui::MenuItem("Delete sample",nullptr,false,!editing && can_delete)) state.dataset_delete_requested=frame.path;
        TraceUi("dataset_delete_row");ImGui::EndPopup();
      }
      if(static_cast<std::size_t>(i)==selected && state.dataset_list_index!=selected) ImGui::SetScrollHereY(.5f);
      TraceUi(("dataset_sample_"+std::to_string(i)).c_str());ImGui::PopID();
    }
    ImGui::EndListBox();state.dataset_list_index=selected;
  }
  TraceUi("dataset_list");ImGui::EndDisabled();
  if(editing) ImGui::TextDisabled("Updating dataset...");
  if(!sample) return;
  if(sample->format!=lidar_viewer::DatasetSample::Format::Generic) ImGui::TextDisabled("%s",sample->source.c_str());
  ImGui::Text("Sample %zu / %zu  |  %zu points",selected+1,state.frames.size(),state.base_frame.points.size());
  TraceUi(("dataset_current_"+std::to_string(selected)).c_str());
  if(sample->source_frame) ImGui::TextDisabled("Frame %zu  |  %s coordinates",sample->source_frame,sample->coordinate_space.c_str());
  else ImGui::TextDisabled("%s coordinates",sample->coordinate_space.c_str());
  if(!sample->category.empty()) {ImGui::Text("Class hint: %s",sample->category.c_str());Tip("Class hint only; it does not assign labels to points.");}
  else if(!sample->class_hints.empty()) {
    std::string names;for(const auto & name:sample->class_hints) {if(!names.empty()) names+=", ";names+=name;}
    ImGui::Text("Class hints: %s",names.c_str());Tip(names.c_str());
  }
  if(labels && !labels->error.empty()) {
    ImGui::TextColored(ui::ErrorColor(),"Could not read labels");
    Tip(labels->error.c_str());
    return;
  }
  if(!has_point_labels) {
    ImGui::TextDisabled(labels && labels->box_annotations ? "No point labels" : "Unlabeled sample");
    TraceUi("dataset_no_point_labels");
  }
  else {
    ImGui::Checkbox("Label colors",&state.dataset_show_labels);TraceUi("dataset_label_colors");
    Tip(("Point labels: "+labels->source).c_str());
    if(labels->draft) {ImGui::SameLine();ImGui::TextColored(ui::WarningColor(),"Draft");Tip("Unverified labels; review before training.");}
    const auto row=[&](const std::pair<int,std::size_t> & entry) {
      std::string name=entry.first<0 ? "Unlabeled" : "Class "+std::to_string(entry.first);
      for(const auto & item:labels->class_names) if(item.first==entry.first) name=item.second;
      ImGui::TextColored(DatasetLabelColor(entry.first),"%d  %s  (%zu)",entry.first,name.c_str(),entry.second);
    };
    for(std::size_t i=0;i<std::min<std::size_t>(4,labels->label_counts.size());++i) row(labels->label_counts[i]);
    if(labels->label_counts.size()>4) {
      if(ImGui::SmallButton("All labels...")) ImGui::OpenPopup("Label IDs");
      if(ImGui::BeginPopup("Label IDs")) {for(const auto & entry:labels->label_counts) row(entry);ImGui::EndPopup();}
    }
  }
  if(labels && labels->box_annotations) {
    if(!labels->boxes.empty()) {
      const auto title=std::to_string(labels->boxes.size())+" annotated 3D boxes";
      ImGui::Checkbox((title+"###DatasetBoxes").c_str(),&state.dataset_show_boxes);
    } else ImGui::TextDisabled("Box annotations: 0 objects");
  }
}

void BuildExampleDetails(ViewerState & state, float scale)
{
  if (!state.example_info_kind) return;
  const auto & entry=lidar_viewer::DrivingExample(*state.example_info_kind);
  const auto & info=lidar_viewer::ExampleRecordingDetails(entry.kind);
  const auto screen=ImGui::GetIO().DisplaySize;
  const float width=std::min(440.f*scale,screen.x-32.f*scale);
  ImGui::SetNextWindowSizeConstraints({width,0},{width,screen.y-32.f*scale});
  ImGui::SetNextWindowSize({width,0},ImGuiCond_Always);
  ImGui::SetNextWindowPos({screen.x*.5f,screen.y*.5f},ImGuiCond_Appearing,{.5f,.5f});
  if (!ImGui::BeginPopupModal("Recording details",nullptr,
      ImGuiWindowFlags_AlwaysAutoResize | ImGuiWindowFlags_NoSavedSettings)) return;

  ImGui::TextWrapped("%s",entry.scene);
  TraceUi((std::string(entry.ui_id)+"_details").c_str());
  ImGui::TextDisabled("%s",entry.dataset);
  if (info.description && *info.description) {
    ImGui::Spacing();
    ImGui::TextWrapped("%s",info.description);
  }
  ImGui::Spacing();
  ImGui::Separator();
  ImGui::Spacing();
  if (ImGui::BeginTable("##RecordingFields",2)) {
    ImGui::TableSetupColumn("Field",ImGuiTableColumnFlags_WidthFixed,100.f*scale);
    ImGui::TableSetupColumn("Value",ImGuiTableColumnFlags_WidthStretch);
    const auto field=[](const char * label,const char * value) {
      if (!value || !*value) return;
      ImGui::TableNextRow();
      ImGui::TableSetColumnIndex(0);
      ImGui::TextDisabled("%s",label);
      ImGui::TableSetColumnIndex(1);
      ImGui::TextWrapped("%s",value);
    };
    field("Location",info.location && *info.location ? info.location : "Not specified");
    field("Sensor",entry.sensor);
    if (entry.channels) field("Channels",std::to_string(entry.channels).c_str());
    field("Field of view",entry.coverage);
    if (entry.frame_rate>0) {
      char rate[32];
      std::snprintf(rate,sizeof(rate),"%.3g Hz",entry.frame_rate);
      field("Playback rate",rate);
    }
    field("Included data",info.included_data);
    if(info.imu==lidar_viewer::ExampleImuAvailability::Playback)
      field("IMU",entry.preparation==lidar_viewer::ExamplePreparation::GrandTour ?
        "ADIS16475-2 · synchronized replay" : "MID-360 built-in IMU · synchronized replay");
    else field("IMU",info.imu==lidar_viewer::ExampleImuAvailability::RawPcapOnly ?
      "In raw PCAP (unavailable during replay)" : "Not included");
    field("Publisher",entry.source);
    field("License",entry.license);
    ImGui::EndTable();
  }
  ImGui::Spacing();
  if (info.source_url && *info.source_url) {
    ImGui::AlignTextToFramePadding();
    ImGui::TextLinkOpenURL("Dataset source",info.source_url);
    ImGui::SameLine();
  }
  constexpr auto close_label="Close";
  const float close_width=std::max(72.f*scale,ImGui::CalcTextSize(close_label).x+2*ImGui::GetStyle().FramePadding.x);
  ImGui::SetCursorPosX(ImGui::GetCursorPosX()+std::max(0.f,ImGui::GetContentRegionAvail().x-close_width));
  if (ImGui::IsWindowAppearing()) ImGui::SetKeyboardFocusHere();
  if (ImGui::Button(close_label,{close_width,0}) || ImGui::IsKeyPressed(ImGuiKey_Escape)) {
    ImGui::CloseCurrentPopup();
    state.example_info_kind.reset();
  }
  TraceUi("example_details_close");
  ImGui::EndPopup();
}

void BuildExampleChooser(ViewerState & state, float scale, bool input_busy,
  const lidar_viewer::ExampleDefinition & example, const lidar_viewer::ExampleProgress & progress)
{
  using lidar_viewer::UiIcon;
  const auto action_width=[scale](const char * label) {return ImGui::CalcTextSize(label).x+40.f*scale;};
  ImGui::TextDisabled("No login needed");
  ImGui::Spacing();
  const auto choose=[&](lidar_viewer::ExampleKind kind) {
    if(state.example_kind!=kind) {state.example_kind=kind;state.example_dataset.reset();state.example_pending=false;state.example_cache_kind.reset();state.example_cache_info={};}
  };
  const auto label_for=[](const lidar_viewer::ExampleDefinition & entry) {
    if(entry.kind==lidar_viewer::ExampleKind::Quick) return std::string(entry.scene);
    return std::string(entry.scene)+"  |  "+entry.sensor;
  };
  const auto size_for=[](std::uint64_t bytes) {
    char label[32];
    if(bytes>=1000000000) std::snprintf(label,sizeof(label),"%.2f GB",bytes/1000000000.);
    else std::snprintf(label,sizeof(label),"%.0f MB",bytes/1000000.);
    return std::string(label);
  };
  const auto clip_for=[](const lidar_viewer::ExampleDefinition & entry) {
    const auto frames=entry.archive ? entry.scan_count : entry.count;
    if(!frames) return std::string{};
    if(entry.kind==lidar_viewer::ExampleKind::Quick || entry.frame_rate<=0) return CountText(frames)+" frames";
    const auto seconds=static_cast<unsigned>(std::lround(frames/entry.frame_rate));
    const auto duration=seconds<60 ? std::to_string(seconds)+" s" :
      std::to_string(seconds/60)+":"+(seconds%60<10 ? "0" : "")+std::to_string(seconds%60);
    return duration+"  |  "+CountText(frames)+" frames";
  };
  const auto & catalog=lidar_viewer::DrivingExamples();
  const float info_width=ImGui::GetFrameHeight();
  const float gap=ImGui::GetStyle().ItemSpacing.x;
  const lidar_viewer::ExampleDefinition * details=nullptr;
  const auto info_button=[&](const char * trace) {
    const bool clicked=lidar_viewer::ActionButton("##RecordingInfo",UiIcon::Info,nullptr,{info_width,0},scale);
    TraceUi(trace);
    Tip("Recording details");
    return clicked;
  };
  ImGui::SetNextItemWidth(std::max(1.f,ImGui::GetContentRegionAvail().x-info_width-gap));
  if(ImGui::BeginCombo("##ExampleSensor",label_for(example).c_str(),ImGuiComboFlags_HeightLargest)) {
    ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing,{gap,3.f*scale});
    ImGui::PushStyleVar(ImGuiStyleVar_SelectableTextAlign,{0.f,.5f});
    bool elevator_section=false;
    for(auto option=catalog.begin();option!=catalog.end();++option) {
      const auto same_recording=[&](const auto & candidate) {return option->IsExampleVariant(candidate);};
      if(std::any_of(catalog.begin(),option,same_recording)) continue;
      const bool elevator=option->preparation==lidar_viewer::ExamplePreparation::LivoxBag;
      if(elevator!=elevator_section) {
        ImGui::SeparatorText(elevator ? "Elevator-LIO" : "Other recordings");
        elevator_section=elevator;
      }
      const bool current=same_recording(example);
      ImGui::PushID(option->id);
      const float row_width=std::max(1.f,ImGui::GetContentRegionAvail().x-info_width-gap);
      const bool clicked=ImGui::Selectable(label_for(*option).c_str(),current,0,{row_width,info_width});
      if (clicked && !current) {
        const auto matching_length=std::find_if(option,catalog.end(),[&](const auto & candidate) {
          return same_recording(candidate) && candidate.count==example.count;
        });
        choose(matching_length==catalog.end() ? option->kind : matching_length->kind);
      }
      TraceUi(option->ui_id);
      if(current) ImGui::SetItemDefaultFocus();
      ImGui::SameLine();
      if (info_button((std::string(option->ui_id)+"_info").c_str())) {
        details=&*option;
        ImGui::CloseCurrentPopup();
      }
      ImGui::PopID();
    }
    ImGui::PopStyleVar(2);
    ImGui::EndCombo();
  }
  TraceUi("example_sensor");
  const auto & selected=lidar_viewer::DrivingExample(state.example_kind);
  ImGui::SameLine();
  if (info_button("example_selected_info")) details=&selected;
  if (details) {
    state.example_info_kind=details->kind;
    ImGui::OpenPopup("Recording details");
  }
  const auto same_recording=[&](const auto & candidate) {return selected.IsExampleVariant(candidate);};
  if(std::count_if(catalog.begin(),catalog.end(),same_recording)>1) {
    ImGui::Spacing();
    for(const auto & variant:catalog) {
      if(!same_recording(variant)) continue;
      const auto clip=clip_for(variant);
      const auto size=size_for(variant.TotalBytes());
      const auto label=(clip.empty() ? size : clip+"  ("+size+")")+"###"+variant.id;
      if(ImGui::RadioButton(label.c_str(),state.example_kind==variant.kind)) choose(variant.kind);
      if(variant.frame_rate>0) {
        const auto seconds=std::lround((variant.archive ? variant.scan_count : variant.count)/variant.frame_rate);
        TraceUi(("example_"+std::to_string(seconds)+"s").c_str());
      }
    }
  } else {
    const auto clip=clip_for(selected);
    const auto size=size_for(selected.TotalBytes());
    ImGui::TextDisabled("%s",clip.empty() ? size.c_str() : (clip+"  |  "+size).c_str());
  }
  ImGui::Spacing();
  const bool failed=state.example_kind==example.kind && progress.stage==lidar_viewer::ExampleStage::Failed;
  if(failed) {
    ImGui::TextColored(ui::ErrorColor(),"Download could not finish");ImGui::TextWrapped("%s",progress.error.c_str());
  } else if(state.example_kind==example.kind && progress.stage==lidar_viewer::ExampleStage::Canceled) ImGui::TextDisabled("Download canceled. Completed files are kept.");
  const auto & info=state.example_cache_info;
  const auto & current=lidar_viewer::DrivingExample(state.example_kind);
  const bool saved=info.files==current.count;
  if(state.example_cache_future.valid()) ImGui::TextDisabled("Checking saved files...");
  else if(info.scans_ready && current.preparation==lidar_viewer::ExamplePreparation::GrandTour && !saved)
    ImGui::TextDisabled("Saved LiDAR  |  IMU required");
  else if(saved && current.archive) ImGui::TextDisabled("Saved  |  %zu frames  |  %.1f MB",
    current.IsPreparedRecording() ? info.prepared_scan_count : current.scan_count,info.bytes/1000000.);
  else if(info.files) ImGui::TextDisabled("Saved  |  %zu / %zu frames  |  %.1f MB",info.files,current.count,info.bytes/1000000.);
  else ImGui::TextDisabled("%s",current.IsPreparedRecording() ? "LiDAR + IMU  |  Not downloaded" : "Not downloaded");
  ImGui::Spacing();
  ImGui::BeginDisabled(input_busy);
  ImGui::PushStyleColor(ImGuiCol_Button,ui::SelectionColor());
  if(ImGui::Button(failed ? "Retry" : saved ? "Open saved recording" : "Download and open",{200*scale,0})) StartDrivingExample(state);
  TraceUi("example_start");
  ImGui::PopStyleColor();
  ImGui::EndDisabled();
  if(info.present) {
    ImGui::SameLine();ImGui::BeginDisabled(state.export_future.valid() || state.loading_bag_source.has_value());
    if(lidar_viewer::ActionButton("##DeleteExample",UiIcon::Trash,"Delete download",{action_width("Delete download"),0},scale))
      DeleteDrivingExample(state);
    TraceUi("example_delete");ImGui::EndDisabled();
    Tip("Delete this cached recording. If it is open, playback closes first. Other lengths, sensors, exports and original recordings are kept. Shared frames remain on disk while another cached length uses them.");
  }
  if(saved && current.HasLivoxMotion() && !info.point_timing_ready) {
    ImGui::BeginDisabled(input_busy || state.example_cache_future.valid());
    if(ImGui::Button("Prepare LIO input")) StartDrivingExample(state,true);
    Tip("Download the original bag again to add per-point timestamps to the saved recording.");
    ImGui::EndDisabled();
  }
  BuildExampleDetails(state,scale);
}

void BuildOpenData(ViewerState & state,float scale)
{
  if(!state.open_data_panel) return;
  if (state.open_data_examples) InspectDrivingExample(state);
  const auto progress=state.example_dataset ? state.example_dataset->Progress() : lidar_viewer::ExampleProgress{};
  const auto & example=lidar_viewer::DrivingExample(state.example_kind);
  const auto display = ImGui::GetIO().DisplaySize;
  const float width = std::min(680.f * scale, display.x - 24.f * scale);
  const float left = std::clamp(state.open_data_anchor_x, 12.f * scale, display.x - width - 12.f * scale);
  const float bottom = state.ui_layout.transport.y - 6.f * scale;
  const float height = std::max(1.f, bottom - state.ui_layout.header.h - 6.f * scale);
  ImGui::SetNextWindowPos({left, bottom}, ImGuiCond_Always, {0.f, 1.f});
  ImGui::SetNextWindowSize({width, 0}, ImGuiCond_Always);
  ImGui::SetNextWindowSizeConstraints({width, 0}, {width, height});
  ImGui::Begin("Open data", nullptr, ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoMove |
    ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_AlwaysAutoResize);
  const bool opening = progress.stage == lidar_viewer::ExampleStage::Ready && state.example_pending;
  const bool example_busy = state.example_removing || progress.Active() || opening;
  using lidar_viewer::UiIcon;
  const bool input_busy=state.live.Active() || state.loading_bag_source || state.folder_scan_future.valid() ||
    state.dataset_edit_future.valid() || state.bag_picker.Active() || state.dataset_picker.Active();
  const auto action_width=[scale](const char * label) {return ImGui::CalcTextSize(label).x+40.f*scale;};
  ImGui::BeginDisabled(input_busy || example_busy);
  if(lidar_viewer::ActionButton("##OpenLocalFile",UiIcon::File,"Open file",{action_width("Open file"),0},scale))
    StartBagPicker(state);
  TraceUi("open_input_file");
  Tip("Open a file now. For a ROS 2 bag folder, select metadata.yaml. Ctrl+O.");
  ImGui::SameLine();
  constexpr auto add_folder = "Add folder to library";
  if(lidar_viewer::ActionButton("##AddLocalFolder",UiIcon::Folder,add_folder,{action_width(add_folder),0},scale)) {
    state.open_folder_picker=true;
    state.open_data_panel=false;
  }
  TraceUi("open_input_folder");
  Tip("Scan the folder and its subfolders, then choose a recording from Recordings.");
  ImGui::EndDisabled();

  ImGui::SameLine();
  const float close_width = ImGui::CalcTextSize("Close").x + 2.f * ImGui::GetStyle().FramePadding.x;
  ImGui::SetCursorPosX(ImGui::GetCursorPosX() + ImGui::GetContentRegionAvail().x - close_width);
  ImGui::BeginDisabled(example_busy);
  if (ImGui::Button("Close")) state.open_data_panel = false;
  TraceUi("example_close");
  ImGui::EndDisabled();
  if (!state.frames.empty() && state.frames.front().format==InputFormat::Ros2Bag && state.current_bag_source) {
    ImGui::BeginDisabled(input_busy || example_busy);
    if (ImGui::TextLink("LiDAR topics")) {
      OpenBagSource(state,*state.current_bag_source,true,{},true);
      state.open_data_panel = false;
    }
    ImGui::EndDisabled();
  }
  ImGui::Separator();
  if(state.example_removing) ImGui::TextUnformatted("Deleting downloaded files...");
  else if(progress.Active() || opening) {
    ImGui::TextUnformatted(example.title);ImGui::Spacing();
    if(opening) ImGui::TextUnformatted("Opening example...");
    else {
      if(progress.stage==lidar_viewer::ExampleStage::Preparing) {
        ImGui::TextUnformatted("Preparing recording...");
        ImGui::ProgressBar(-static_cast<float>(ImGui::GetTime()*.6),{-1,0},"");
      } else {
        ImGui::TextUnformatted(progress.stage==lidar_viewer::ExampleStage::Checking ? "Checking saved files..." : "Downloading example...");
        ImGui::ProgressBar(progress.total_bytes ? static_cast<float>(progress.bytes)/progress.total_bytes : 0,{-1,0});
        ImGui::TextDisabled("%.1f / %.1f MB  |  %zu / %zu %s",progress.bytes/1000000.,progress.total_bytes/1000000.,
          progress.files,progress.total_files,example.archive ? "files" : "frames");
        if(progress.eta_seconds>=0) {
          const auto seconds=static_cast<unsigned>(std::ceil(progress.eta_seconds));
          ImGui::TextDisabled("ETA ~%u:%02u",seconds/60,seconds%60);
        } else ImGui::TextDisabled("ETA calculating...");
      }
      if(ImGui::Button("Cancel")) {state.example_dataset->Cancel();state.example_pending=false;}
      TraceUi("example_cancel");ImGui::SameLine();ImGui::TextDisabled("Esc");
    }
  } else {
    const auto tab = [&](const char * label, const char * trace, bool examples) {
      const bool selected = state.open_data_examples == examples;
      ImGui::PushStyleColor(ImGuiCol_Button, selected ? ui::SelectionColor() : ImVec4{0,0,0,0});
      if (ImGui::Button(label)) state.open_data_examples = examples;
      TraceUi(trace);
      ImGui::PopStyleColor();
    };
    tab("Recordings", "open_recordings", false);
    ImGui::SameLine();
    tab("Examples", "open_examples", true);
    ImGui::Spacing();
    if (state.open_data_examples) BuildExampleChooser(state, scale, input_busy, example, progress);
    else {
      ImGui::BeginDisabled(input_busy);
      BuildRecordingLibrary(state);
      ImGui::EndDisabled();
    }
  }
  ImGui::End();
}

void BeginChromeStrip(const char * name, const lidar_viewer::UiRect & rect, bool rule_above = false)
{
  ImGui::PushStyleVar(ImGuiStyleVar_WindowBorderSize, 0.f);
  ImGui::PushStyleVar(ImGuiStyleVar_WindowRounding, 0.f);
  BeginPanel(name, rect, false);
  ImGui::PopStyleVar(2);
  const float y = rule_above ? rect.y : rect.y + rect.h - 1.f;
  ImGui::GetWindowDrawList()->AddLine({rect.x, y}, {rect.x + rect.w, y}, ImGui::GetColorU32(ImGuiCol_Border));
}

void BuildViewerHeader(ViewerState & state, ViewerState & studio, bool dataset_input)
{
  using lidar_viewer::UiIcon;
  const auto & header = state.ui_layout.header;
  const float scale = state.ui_layout.scale;
  const float gap = 8.f * scale;
  const auto action_width = [scale](const char * label) {return ImGui::CalcTextSize(label).x + 40.f * scale;};
  const auto action = [&](const char * id, UiIcon icon, const char * label, bool selected = false, bool quiet = false) {
    if (selected || quiet) ImGui::PushStyleColor(ImGuiCol_Button, selected ? ui::SelectionColor() : ImVec4{0,0,0,0});
    const bool clicked = lidar_viewer::ActionButton(id, icon, label, {action_width(label), 0}, scale);
    if (selected || quiet) ImGui::PopStyleColor();
    return clicked;
  };
  BeginChromeStrip("Header", header);
  ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing, {gap, gap});
  ImGui::SetCursorPosY((header.h - ImGui::GetFrameHeight()) * .5f);
  ImGui::AlignTextToFramePadding();
  ImGui::TextUnformatted("LiDAR Studio");
  ImGui::SameLine(0,14*scale);
  const auto divider = ImGui::GetCursorScreenPos();
  const float button_height = ImGui::GetFrameHeight();
  ImGui::Dummy({1,button_height});
  ImGui::GetWindowDrawList()->AddLine({divider.x,divider.y+4*scale},
    {divider.x,divider.y+button_height-4*scale},ImGui::GetColorU32(ImGuiCol_Border));
  ImGui::SameLine(0,12*scale);

  const bool dataset = studio.page == StudioPage::Samples || studio.page == StudioPage::Training;
  if (!studio.review_window) {
    if (action("##ViewerWorkspace",UiIcon::Cloud,"Scan Viewer",studio.page == StudioPage::Scans,true))
      SelectStudioPage(state,StudioPage::Scans);
    TraceUi("review_back");Tip("Open recordings, connect a sensor, and inspect point clouds.");
    ImGui::SameLine();
    if (action("##Mapping",UiIcon::Box,"Mapping",studio.page == StudioPage::Mapping,true))
      SelectStudioPage(state,StudioPage::Mapping);
    TraceUi("open_mapping");Tip("Register scans, build a map, and check a route.");
    ImGui::SameLine();
  }
  if (action("##DatasetWorkspace",UiIcon::Folder,"Dataset",dataset,true) && !dataset)
    SelectStudioPage(state,StudioPage::Samples);
  TraceUi("open_dataset");Tip("Review samples and labels, or train models.");

  const float help_width = ImGui::CalcTextSize("Help").x + 2.f * ImGui::GetStyle().FramePadding.x;
  ImGui::SameLine(header.w - ImGui::GetStyle().WindowPadding.x - action_width("Settings") - help_width - gap);
  ImGui::PushStyleColor(ImGuiCol_Button, {0,0,0,0});
  if (ImGui::Button("Help", {help_width, 0})) ImGui::OpenPopup("Help menu");
  TraceUi("open_help");
  ImGui::PopStyleColor();
  if (ImGui::BeginPopup("Help menu")) {
    if (ImGui::BeginMenu("Keyboard & mouse")) {
      if (ImGui::BeginTable("##Shortcuts", 2, ImGuiTableFlags_SizingFixedFit)) {
        const auto shortcut = [](const char * key, const char * description) {
          ImGui::TableNextRow();
          ImGui::TableSetColumnIndex(0);
          ImGui::TextDisabled("%s", key);
          ImGui::TableSetColumnIndex(1);
          ImGui::TextUnformatted(description);
        };
        if (studio.page == StudioPage::Mapping) {
          shortcut("Escape", "Return to Scan Viewer");
          shortcut("Left drag", "Orbit in 3D, pan in 2D");
          shortcut("Right drag", "Pan map");
          shortcut("Wheel", "Zoom map");
        } else if (studio.page == StudioPage::Training) {
          shortcut("Escape", "Return to Samples");
        } else {
          shortcut("Ctrl+O", dataset_input ? "Open point file or folder" : "Open file");
          shortcut("Space", state.live_mode ? "Freeze or resume" : "Play or pause");
          if (!state.live_mode) shortcut("Left / Right", dataset_input ? "Previous / next sample" : "Previous / next frame");
          if (dataset_input) {
            shortcut("Delete", "Delete sample");
            shortcut("Ctrl+Z", "Restore sample");
            if (state.studio_parent) shortcut("Escape", "Return to Scan Viewer");
          } else {
            shortcut("Ctrl+S", "Save profile");
            shortcut("Ctrl+E", "Export ROI points");
            shortcut("R", "Draw ROI in 2D");
            shortcut("Ctrl+Z / Y", "Undo / redo ROI");
            shortcut("Ctrl+D", "Duplicate selected ROI");
            shortcut("Delete", "Delete selected ROI");
            shortcut("Escape", "Cancel tool or close viewer");
            shortcut("C", "Cycle point colors");
            shortcut("[ / ]", "Change point size");
          }
          shortcut("F", "Fit current points");
          shortcut("Q / E", "Rotate 2D view");
          shortcut("Left drag", "Orbit in 3D, pan in 2D");
          shortcut("Right drag", "Pan in 3D, rotate in 2D");
          shortcut("Wheel", "Zoom");
        }
        ImGui::EndTable();
      }
      ImGui::EndMenu();
    }
    if (ImGui::MenuItem("About LiDAR Studio")) state.open_about = true;
    TraceUi("open_about");
    ImGui::EndPopup();
  }
  ImGui::SameLine();
  if (action("##ApplicationSettings", UiIcon::Settings, "Settings", studio.open_app_settings, true))
    studio.open_app_settings = !studio.open_app_settings;
  TraceUi("app_settings");
  ImGui::PopStyleVar();
  ImGui::End();
}

void BuildDatasetBar(ViewerState & state, ViewerState & studio)
{
  const auto & bar = state.ui_layout.workspace_bar;
  const float scale = state.ui_layout.scale;
  if (bar.h < ImGui::GetFrameHeight()) return;
  BeginChromeStrip("Dataset tools",bar);
  ImGui::SetCursorPosY((bar.h-ImGui::GetFrameHeight())*.5f);
  const auto item = [&](const char * label, bool selected) {
    ImGui::PushStyleColor(ImGuiCol_Button,selected ? ui::SelectionColor() : ImVec4{0,0,0,0});
    const bool clicked = ImGui::Button(label);
    ImGui::PopStyleColor();
    return clicked;
  };
  const bool training = studio.page == StudioPage::Training;
  if (item("Samples",!training)) SelectStudioPage(state,StudioPage::Samples);
  TraceUi("dataset_samples");
  ImGui::SameLine();
  if (item("Training",training)) SelectStudioPage(state,StudioPage::Training);
  TraceUi("open_training");
  if (studio.training_workspace && studio.training_workspace->Running()) {
    ImGui::SameLine();
    ImGui::AlignTextToFramePadding();
    ImGui::TextColored(ui::InfoColor(),"Training in progress");
  }
  if (!training && state.review_window) {
    constexpr auto label = "Open samples";
    constexpr auto use_label = "Use for training";
    const float width = ImGui::CalcTextSize(label).x+40*scale;
    const float use_width = ImGui::CalcTextSize(use_label).x+40*scale;
    const bool has_dataset = !CurrentDatasetRoot(state).empty();
    const float actions_width = width + (has_dataset ? use_width+ImGui::GetStyle().ItemSpacing.x : 0.f);
    ImGui::SameLine(bar.w - ImGui::GetStyle().WindowPadding.x - actions_width);
    const bool input_busy = DatasetInputBusy(state);
    ImGui::BeginDisabled(input_busy);
    if (lidar_viewer::ActionButton("##OpenSamples",lidar_viewer::UiIcon::Folder,label,{width,0},scale))
      state.open_dataset_review = true;
    TraceUi("open_input");
    ImGui::EndDisabled();
    Tip("Open a point cloud file or folder. Ctrl+O.");
    if (has_dataset) {
      ImGui::SameLine();
      const bool locked = studio.training_workspace && studio.training_workspace->DatasetLocked();
      ImGui::BeginDisabled(input_busy || locked);
      if (lidar_viewer::ActionButton("##UseForTraining",lidar_viewer::UiIcon::Next,use_label,{use_width,0},scale)) {
        studio.use_reviewed_dataset = true;
        SelectStudioPage(state,StudioPage::Training);
      }
      TraceUi("dataset_use_for_training");
      ImGui::EndDisabled();
      ImGui::SetItemTooltip("%s",locked ? "Wait for the training job or file chooser to finish." :
        "Use this folder in Training. Check setup to validate its annotations.");
    }
  }
  ImGui::End();
}

void BuildScansOpenButton(ViewerState & state, bool input_busy)
{
  const float scale = state.ui_layout.scale;
  const float width = ImGui::CalcTextSize("Open").x + 40.f * scale;
  ImGui::BeginDisabled(input_busy || state.live.Active() || state.dataset_picker.Active());
  if (state.open_data_panel) ImGui::PushStyleColor(ImGuiCol_Button, ui::SelectionColor());
  const bool clicked = lidar_viewer::ActionButton("##OpenInput", lidar_viewer::UiIcon::Folder, "Open", {width, 0}, scale);
  if (state.open_data_panel) ImGui::PopStyleColor();
  if (clicked) {
    state.open_data_panel = !state.open_data_panel;
    if (state.open_data_panel) {
      state.open_data_examples = false;
      state.check_source_availability = true;
    }
  }
  state.open_data_anchor_x = ImGui::GetItemRectMin().x;
  TraceUi("open_input");
  ImGui::EndDisabled();
  if (!state.open_data_panel) Tip("Open a file, switch recordings or choose an example. Ctrl+O opens the file picker.");
}

void BuildLiveSensorButton(ViewerState & state, bool input_busy)
{
  const float scale = state.ui_layout.scale;
  constexpr auto label = "Live sensor";
  const float width = ImGui::CalcTextSize(label).x+40*scale;
  ImGui::BeginDisabled(input_busy);
  if (state.live.Active()) ImGui::PushStyleColor(ImGuiCol_Button,ui::SelectionColor());
  if (lidar_viewer::ActionButton("##LiveSensor",lidar_viewer::UiIcon::Live,label,{width,0},scale)) {
    state.open_data_panel = false;
    state.open_live_dialog = true;
  }
  if (state.live.Active()) ImGui::PopStyleColor();
  TraceUi("open_live");
  ImGui::EndDisabled();
  Tip("Configure or connect a sensor.");
}

std::string RecordingTitle(const ViewerState & state, const ViewerState::FileGroup & group)
{
  if (state.current_bag_source && state.file_groups.size() == 1) {
    const auto & source = state.bag_sources[*state.current_bag_source];
    const auto directory = source.path.filename();
    for (const auto & example : lidar_viewer::DrivingExamples()) {
      if (directory == example.id) return example.title;
    }
    return source.display_name;
  }
  return group.display_name;
}

void BuildMapRecordingButton(ViewerState & state, const ViewerState::FileGroup & group, bool input_busy)
{
  constexpr auto label = "Map recording";
  const float scale = state.ui_layout.scale;
  const bool ready = group.first_index < group.last_index;
  ImGui::BeginDisabled(input_busy || !ready);
  if (lidar_viewer::ActionButton("##MapRecording",lidar_viewer::UiIcon::Box,label,
      {ImGui::CalcTextSize(label).x + 40.f*scale,0},scale)) {
    state.open_data_panel = false;
    SelectStudioPage(state,StudioPage::Mapping);
  }
  TraceUi("map_recording");
  ImGui::EndDisabled();
  Tip(ready ? "Open this recording in Mapping and choose the scan range." : "Mapping needs at least two scans.");
}

void BuildPlaybackTransport(ViewerState & state, const ViewerState::FileGroup * group)
{
  const float scale = state.ui_layout.scale;
  if (!group) return;

  const auto first_index = group->first_index;
  const auto frame_count = group->last_index - first_index + 1;
  const bool seek_pending = state.manual_frame_target &&
    *state.manual_frame_target >= first_index && *state.manual_frame_target <= group->last_index;
  if (!state.timeline_dragging)
    state.seek_draft = static_cast<int>((seek_pending ? *state.manual_frame_target : state.current_index) - first_index);
  const auto playhead_index = first_index + std::min(static_cast<std::size_t>(state.seek_draft), frame_count - 1);
  const auto & first = state.frames[first_index];
  const bool recorded = first.scan_timestamp_ns || first.format == InputFormat::Ros2Bag ||
    first.format == InputFormat::LidarPcap;
  const auto seconds = [&](std::size_t index) {
    if (first.scan_timestamp_ns && state.frames[index].scan_timestamp_ns)
      return (*state.frames[index].scan_timestamp_ns-*first.scan_timestamp_ns)*1e-9;
    return recorded ? static_cast<double>((static_cast<long double>(state.frames[index].bag_timestamp_ns) -
        first.bag_timestamp_ns) * 1e-9L) :
      static_cast<double>(index - first_index) / state.input_fps_estimate.value_or(10.);
  };
  const auto format_time = [](double value) {
    value = std::max(0., value);
    char label[48];
    std::snprintf(label, sizeof(label), "%02lld:%04.1f", static_cast<long long>(value / 60), std::fmod(value, 60.));
    return std::string(label);
  };
  const std::string duration = format_time(seconds(group->last_index));
  const std::string time = format_time(seconds(playhead_index)) + " / " + duration;
  const float time_width = ImGui::CalcTextSize(duration.c_str()).x * 2 + ImGui::CalcTextSize(" / ").x;
  const float time_x = ImGui::GetCursorPosX() + ImGui::GetContentRegionAvail().x - time_width;
  const float source_width = std::max(1.f, ImGui::GetContentRegionAvail().x - time_width - 12.f * scale);
  const auto title = state.review_window ? state.frames[state.current_index].label : RecordingTitle(state,*group);
  const auto & source_path = !state.review_window && state.current_bag_source && state.file_groups.size() == 1 ?
    state.bag_sources[*state.current_bag_source].path : group->path;
  const auto cursor = ImGui::GetCursorScreenPos();
  ImGui::Dummy({source_width, ImGui::GetFrameHeight()});
  TraceUi("current_source_title");
  auto * draw = ImGui::GetWindowDrawList();
  draw->PushClipRect(cursor, {cursor.x + source_width, cursor.y + ImGui::GetFrameHeight()}, true);
  draw->AddText({cursor.x, cursor.y + ImGui::GetStyle().FramePadding.y}, ImGui::GetColorU32(ImGuiCol_Text), title.c_str());
  draw->PopClipRect();
  Tip(source_path.empty() ? title.c_str() : source_path.u8string().c_str());
  ImGui::SameLine(time_x);
  ImGui::AlignTextToFramePadding();
  ImGui::TextDisabled("%s", time.c_str());
  Tip(recorded ? "Position in recorded time" : "Estimated time at the input scan rate");

  const bool multiple = frame_count > 1;
  ImGui::BeginDisabled(state.dataset_edit_future.valid() || state.loading_bag_source.has_value());
  ImGui::BeginDisabled(!multiple);
  ImGui::SetNextItemWidth(-1);
  double seek_position = state.seek_draft;
  const double beginning = 0., end = static_cast<double>(frame_count - 1);
  if (ImGui::SliderScalar("##Timeline", ImGuiDataType_Double, &seek_position, &beginning, &end,
      "", ImGuiSliderFlags_AlwaysClamp | ImGuiSliderFlags_NoInput)) {
    state.seek_draft = static_cast<int>(std::lround(seek_position));
  }
  TraceUi("timeline");
  Tip("Drag to seek. Left / Right step a frame.");
  if (ImGui::IsItemActivated()) state.timeline_dragging = true;
  if (ImGui::IsItemDeactivated()) {
    if (ImGui::IsItemDeactivatedAfterEdit())
      TryLoadFrame(state, first_index + std::min(static_cast<std::size_t>(state.seek_draft), frame_count - 1));
    state.timeline_dragging = false;
    state.last_frame_advance_time = glfwGetTime();
  }
  ImGui::EndDisabled();

  using lidar_viewer::UiIcon;
  const bool playing = state.is_playing;
  ImGui::BeginDisabled(!multiple);
  ImGui::PushStyleColor(ImGuiCol_Button, ui::SelectionColor());
  if (lidar_viewer::ActionButton("##PlayPause", playing ? UiIcon::Pause : UiIcon::Play,
      playing ? "Pause" : "Play", {88.f * scale, 0}, scale)) TogglePlayback(state);
  ImGui::PopStyleColor();
  TraceUi("playback_toggle");
  TraceUi(playing ? "playback_playing" : "playback_paused");
  Tip("Play or pause [Space]");

  ImGui::SameLine();
  if (lidar_viewer::ActionButton("##Previous", UiIcon::Previous, nullptr, {30.f * scale, 0}, scale))
    AdvanceFrame(state, -1);
  TraceUi("playback_previous");
  Tip("Previous frame [Left]");
  ImGui::SameLine();
  if (lidar_viewer::ActionButton("##Next", UiIcon::Next, nullptr, {30.f * scale, 0}, scale))
    AdvanceFrame(state, 1);
  TraceUi("playback_next");
  Tip("Next frame [Right]");
  ImGui::EndDisabled();

  ImGui::SameLine();
  ImGui::Checkbox("Loop", &state.loop_playback);
  TraceUi("playback_loop");
  TraceUi(state.loop_playback ? "playback_loop_on" : "playback_loop_off");
  ImGui::SameLine();
  ImGui::SetNextItemWidth(76.f * scale);
  ImGui::DragScalar("##Speed", ImGuiDataType_Double, &state.playback_fps, .1f, nullptr, nullptr, "%.1f fps");
  TraceUi("playback_speed");
  Tip("Playback speed. Ctrl+click to type a value.");
  state.playback_fps = std::isfinite(state.playback_fps) ? std::clamp(state.playback_fps, .1, 120.) : 10.;
  ImGui::EndDisabled();

  const bool seeking = seek_pending && !state.timeline_dragging;
  const std::string frame = (seeking ? "Seeking " : "Frame ") +
    CountText(static_cast<std::size_t>(state.seek_draft) + 1) + " / " + CountText(frame_count);
  const float frame_x = ImGui::GetCursorPosX() + ImGui::GetContentRegionAvail().x - ImGui::CalcTextSize(frame.c_str()).x;
  const float controls_right = ImGui::GetItemRectMax().x - ImGui::GetWindowPos().x;
  if (frame_x > controls_right + 8.f * scale) {
    ImGui::SameLine(frame_x);
    ImGui::AlignTextToFramePadding();
    if (seeking) ImGui::TextColored(ui::InfoColor(), "%s", frame.c_str());
    else ImGui::TextDisabled("%s", frame.c_str());
    if (seeking) TraceUi("timeline_seeking");
  } else {
    Tip(frame.c_str());
  }
}

float PanoramaGridStep(float degrees_per_tick)
{
  for (const float step : {.5f, 1.f, 2.f, 5.f, 10.f, 15.f, 30.f, 45.f, 90.f}) {
    if (step >= degrees_per_tick) return step;
  }
  return 90.f;
}

void DrawPanoramaDetections(ImDrawList & draw, const ViewerState & state);

float PanoramaYaw(const ViewerState & state)
{
  if (state.review_window || state.dataset_profile == "dataset" || state.DisplayedFrame().annotations) return 0;
  return state.calibration.yaw_deg;
}

lidar_viewer::UiRect PanoramaPaneRect(lidar_viewer::UiRect canvas, const lidar_viewer::PanoramaSector & sector)
{
  canvas.w *= .5f;
  canvas.h *= .5f;
  if (sector.right) canvas.x += canvas.w;
  if (sector.lower) canvas.y += canvas.h;
  return canvas;
}

void DrawPanoramaSectors(ImDrawList & draw, const ViewerState & state)
{
  const auto & canvas = state.ui_layout.viewport;
  const float scale = state.ui_layout.scale;
  const auto & panorama = state.camera.panorama;
  const ImU32 grid = ImGui::ColorConvertFloat4ToU32(ui::GridColor());
  const ImU32 border = ImGui::GetColorU32(ImGuiCol_Border);
  const ImU32 text = ImGui::GetColorU32(ImGuiCol_Text);
  const ImU32 background = ImGui::ColorConvertFloat4ToU32(ui::OverlayBackground());
  draw.AddLine({canvas.x+canvas.w*.5f,canvas.y}, {canvas.x+canvas.w*.5f,canvas.y+canvas.h}, border);
  draw.AddLine({canvas.x,canvas.y+canvas.h*.5f}, {canvas.x+canvas.w,canvas.y+canvas.h*.5f}, border);
  for (const auto & sector : lidar_viewer::kPanoramaSectors) {
    const auto pane = PanoramaPaneRect(canvas,sector);
    const float right = pane.x+pane.w, bottom = pane.y+pane.h;
    const float title_y = pane.y+(!sector.lower && canvas.w>300*scale ? 55.f : 8.f)*scale;
    const auto size = ImGui::CalcTextSize(sector.name);
    draw.PushClipRect({pane.x,pane.y}, {right,bottom}, true);
    if (state.grid_settings.enabled && title_y + size.y + 8*scale < bottom) {
      const float center = pane.x+pane.w*.5f;
      draw.AddLine({center,title_y+size.y+8*scale}, {center,bottom}, grid);
      const float y = pane.y+pane.h*(.5f+panorama.elevation_deg/panorama.vertical_fov);
      if (y > title_y+size.y+8*scale && y < bottom-8*scale)
        draw.AddLine({pane.x,y}, {right,y}, grid);
    }
    draw.AddRectFilled({pane.x+7*scale,title_y}, {pane.x+size.x+19*scale,title_y+size.y+6*scale},
      background, 4*scale);
    draw.AddText({pane.x+13*scale,title_y+3*scale}, text, sector.name);
    draw.PopClipRect();
  }
}

void DrawPanoramaOverlay(ImDrawList & draw, const ViewerState & state)
{
  const auto & view = state.ui_layout.viewport;
  const float scale = state.ui_layout.scale;
  const auto & panorama = state.camera.panorama;
  if (panorama.four_views) DrawPanoramaSectors(draw,state);
  if (view.w <= 300 * scale || view.h <= 150 * scale) {
    DrawPanoramaDetections(draw,state);
    return;
  }
  const float right = view.x + view.w;
  const float bottom = view.y + view.h;
  const ImU32 text_color = ImGui::GetColorU32(ImGuiCol_Text);
  const ImU32 background = ImGui::ColorConvertFloat4ToU32(ui::OverlayBackground());
  draw.PushClipRect({view.x, view.y}, {right, bottom}, true);

  if (state.grid_settings.enabled && !panorama.four_views) {
    const ImU32 grid = ImGui::ColorConvertFloat4ToU32(ui::GridColor());
    const float axis_y = bottom - 25 * scale;
    draw.AddRectFilled({view.x, axis_y}, {right, bottom}, background);
    const float half_width = panorama.horizontal_fov * .5f;
    const float hstep = PanoramaGridStep(panorama.horizontal_fov * 86 * scale / view.w);
    float last_label_end = view.x;
    for (float angle = std::ceil((panorama.center_deg - half_width) / hstep) * hstep;
         angle < panorama.center_deg + half_width; angle += hstep) {
      const float x = view.x + view.w * (.5f + (angle - panorama.center_deg) / panorama.horizontal_fov);
      draw.AddLine({x, view.y + 54 * scale}, {x, axis_y + 3 * scale}, grid);
      const float azimuth = -lidar_viewer::WrapDegrees(angle);
      char label[32];
      if (azimuth == 0) std::snprintf(label, sizeof(label), "Front");
      else if (azimuth == 90) std::snprintf(label, sizeof(label), "Left");
      else if (azimuth == -90) std::snprintf(label, sizeof(label), "Right");
      else if (std::abs(azimuth) == 180) std::snprintf(label, sizeof(label), "Rear");
      else std::snprintf(label, sizeof(label), "%+.3g°", azimuth);
      const float width = ImGui::CalcTextSize(label).x;
      const float label_x = std::clamp(x - width * .5f, view.x + 6 * scale, right - width - 6 * scale);
      if (label_x < last_label_end) continue;
      draw.AddText({label_x, axis_y + 5 * scale}, text_color, label);
      last_label_end = label_x + width + 8 * scale;
    }
    const float half_height = panorama.vertical_fov * .5f;
    const float vstep = PanoramaGridStep(panorama.vertical_fov * 52 * scale / view.h);
    for (float angle = std::ceil((panorama.elevation_deg - half_height) / vstep) * vstep;
         angle < panorama.elevation_deg + half_height; angle += vstep) {
      const float y = view.y + view.h * (.5f - (angle - panorama.elevation_deg) / panorama.vertical_fov);
      if (y < view.y + 64 * scale || y > axis_y - 18 * scale) continue;
      char label[32];
      std::snprintf(label, sizeof(label), "%+.3g°", angle == 0 ? 0.f : angle);
      const auto size = ImGui::CalcTextSize(label);
      const float label_right = view.x + size.x + 12 * scale;
      draw.AddLine({label_right, y}, {right, y}, grid);
      draw.AddRectFilled({view.x + 2 * scale, y - size.y * .5f - 2 * scale},
        {label_right, y + size.y * .5f + 2 * scale}, background, 3 * scale);
      draw.AddText({view.x + 6 * scale, y - size.y * .5f}, text_color, label);
    }
  }

  DrawPanoramaDetections(draw,state);

  if (panorama.color_mode == 0) {
    const float x = right - 198 * scale;
    const float y = view.w >= 475 * scale ? view.y + 12 * scale : bottom - 77 * scale;
    const float width = 180 * scale;
    draw.AddRectFilled({x - 7 * scale, y - 4 * scale}, {x + width + 7 * scale, y + 45 * scale},
      background, 4 * scale);
    draw.AddText({x, y}, text_color, "Distance (m)");
    const float step = width / (IM_ARRAYSIZE(kPanoramaRangeColors) - 1);
    for (int i = 0; i < IM_ARRAYSIZE(kPanoramaRangeColors) - 1; ++i) {
      const auto low = kPanoramaRangeColors[i], high = kPanoramaRangeColors[i + 1];
      draw.AddRectFilledMultiColor({x + i * step, y + 16 * scale}, {x + (i + 1) * step, y + 22 * scale},
        low, high, high, low);
    }
    for (const float fraction : {0.f, .25f, .5f, .75f, 1.f}) {
      // Distance uses a square-root scale in the point shader.
      char label[16];
      std::snprintf(label,sizeof(label),"%.3g",panorama.range_max*fraction*fraction);
      const float at = x + fraction*width;
      const float text_width = ImGui::CalcTextSize(label).x;
      draw.AddLine({at,y+22*scale},{at,y+26*scale},text_color);
      draw.AddText({std::clamp(at-text_width*.5f,x,x+width-text_width),y+27*scale},text_color,label);
    }
  }
  draw.PopClipRect();
}

bool BuildObjectMethodPicker(ViewerState & state, float scale)
{
  using lidar_viewer::DetectorModelInstallation;
  const bool installing=state.detector_setup_progress.Active();
  bool changed=false, confirm_remove=false;
  const char * install_model=nullptr;
  ImGui::TextDisabled("Method");
  ImGui::SetNextItemWidth(-1);
  if (ImGui::BeginCombo("##ObjectMethod",kObjectMethodLabels[state.object_method],ImGuiComboFlags_HeightLargest)) {
    if (ImGui::IsWindowAppearing() || state.detector_model_installations.empty() ||
        state.detector_installations_stage!=state.detector_setup_progress.stage) {
      state.detector_model_installations=lidar_viewer::LearnedDetector::ModelInstallations(lidar_viewer::ProjectResourcePath("python"));
      state.detector_installations_stage=state.detector_setup_progress.stage;
    }
    ImGui::PushStyleVar(ImGuiStyleVar_SelectableTextAlign,{0,.5f});
    const float height=ImGui::GetFrameHeight();
    const float actions=ImGui::CalcTextSize("Installing...").x+2*ImGui::GetStyle().FramePadding.x;
    const float gap=ImGui::GetStyle().ItemSpacing.x;
    for (std::size_t i=0;i<kObjectModels.size();++i) {
      const auto * model=kObjectModels[i];
      const bool current=state.object_method==static_cast<int>(i);
      const auto installation=model ? state.detector_model_installations.at(model) : DetectorModelInstallation::Bundled;
      const bool missing=installation==DetectorModelInstallation::Missing;
      ImGui::PushID(static_cast<int>(i));
      if (missing) ImGui::PushStyleColor(ImGuiCol_Text,ImGui::GetStyleColorVec4(ImGuiCol_TextDisabled));
      const float width=model ? std::max(1.f,ImGui::GetContentRegionAvail().x-actions-gap) : 0;
      if (ImGui::Selectable(kObjectMethodLabels[i],current,0,{width,height}) && !current) {
        state.object_method=static_cast<int>(i);
        changed=true;
      }
      if (missing) ImGui::PopStyleColor();
      TraceUi(("object_method_"+std::to_string(i)).c_str());
      if (current) ImGui::SetItemDefaultFocus();
      if (model) {
        ImGui::SameLine();
        if (installing && state.detector_setup_model==model) {
          ImGui::AlignTextToFramePadding();
          ImGui::TextDisabled("Installing...");
        } else if (missing || installation==DetectorModelInstallation::Downloaded) {
          ImGui::BeginDisabled(installing);
          if (missing) {
            if (ImGui::Button("Install",{actions,0})) {
              install_model=model;
              ImGui::CloseCurrentPopup();
            }
            TraceUi(("object_install_"+std::string(model)).c_str());
          } else {
            ImGui::SetCursorPosX(ImGui::GetCursorPosX()+std::max(0.f,actions-height));
            if (lidar_viewer::ActionButton("##RemoveModel",lidar_viewer::UiIcon::Trash,nullptr,{height,0},scale)) {
              state.detector_remove_method=static_cast<int>(i);
              confirm_remove=true;
              ImGui::CloseCurrentPopup();
            }
            TraceUi(("object_remove_"+std::string(model)).c_str());
            Tip("Installed. Remove this model download.");
          }
          ImGui::EndDisabled();
        } else {
          ImGui::AlignTextToFramePadding();
          const bool bundled=installation==DetectorModelInstallation::Bundled;
          ImGui::TextDisabled("%s",bundled ? "Bundled" : "External");
          Tip(bundled ? "Installed with LiDAR Studio." : "Installed in a user-configured folder.");
        }
      }
      ImGui::PopID();
    }
    ImGui::PopStyleVar();
    ImGui::EndCombo();
  }
  TraceUi("object_method");
  if (install_model) {
    if (!state.detector_setup) state.detector_setup=std::make_unique<lidar_viewer::DetectorSetup>();
    if (state.detector_setup->Start(lidar_viewer::ProjectResourcePath("python"),
        lidar_viewer::ProjectResourcePath("tools/setup_detector.py"),install_model)) {
      state.detector_setup_model=install_model;
      UpdateDetectorSetup(state);
    }
  }
  if (confirm_remove) ImGui::OpenPopup("Remove detection model?");
  if (ImGui::BeginPopupModal("Remove detection model?",nullptr,
      ImGuiWindowFlags_AlwaysAutoResize|ImGuiWindowFlags_NoSavedSettings)) {
    const auto method=state.detector_remove_method;
    const std::string model=kObjectModels[method];
    ImGui::Text("Remove %s from this computer?",kObjectMethodLabels[method]);
    ImGui::TextDisabled("You can install it again from the Method list.");
    ImGui::Spacing();
    if (ImGui::IsWindowAppearing()) ImGui::SetKeyboardFocusHere();
    if (ImGui::Button("Cancel") || ImGui::IsKeyPressed(ImGuiKey_Escape)) ImGui::CloseCurrentPopup();
    TraceUi("object_remove_cancel");
    ImGui::SameLine();
    if (ImGui::Button("Remove model")) {
      // Release ONNX file handles before deleting, including when detection is off.
      if (state.detector_active_model==model) state.detector.reset();
      if (state.algorithm_config.detection.model==model) {
        state.detector_retry=true;
        InvalidateDetectorFrame(state);
        ResetTracking(state);
        FilterDetections(state);
      }
      try {
        lidar_viewer::DetectorSetup::RemoveModel(model);
        state.ui_error.clear();
        SetTransientStatus(state,std::string(kObjectMethodLabels[method])+" download removed");
      } catch (const std::exception & error) {
        state.ui_error=std::string("Could not remove model: ")+error.what();
      }
      ImGui::CloseCurrentPopup();
    }
    TraceUi("object_remove_confirm");
    ImGui::EndPopup();
  }
  return changed;
}

void BuildDetectorSetupProgress(ViewerState & state)
{
  using lidar_viewer::DetectorSetupStage;
  const auto & progress=state.detector_setup_progress;
  if (progress.stage==DetectorSetupStage::Idle || progress.stage==DetectorSetupStage::Ready) return;
  const auto * label=kObjectMethodLabels[ObjectMethodForModel(state.detector_setup_model)];
  ImGui::Spacing();
  if (progress.Active()) {
    ImGui::TextColored(ui::InfoColor(),"Installing %s",label);
    ImGui::TextWrapped("%s",progress.message.c_str());
    const float fraction=progress.total_bytes ?
      std::clamp(static_cast<float>(progress.bytes)/progress.total_bytes,0.f,1.f) : 0.f;
    ImGui::ProgressBar(fraction,{-1,0},progress.total_bytes ? nullptr : "Working...");
    TraceUi("object_setup_progress");
    if (ImGui::Button("Cancel preparation",{-1,0})) state.detector_setup->Cancel();
    TraceUi("object_setup_cancel");
  } else if (progress.stage==DetectorSetupStage::Failed) {
    ImGui::TextColored(ui::ErrorColor(),"Could not install %s",label);
    ImGui::TextWrapped("%s",progress.error.c_str());
  } else {
    ImGui::TextWrapped("Installation canceled. Downloaded files will be reused.");
  }
  if (!progress.log.empty() && ImGui::CollapsingHeader("Installation details"))
    ImGui::TextWrapped("%s",progress.log.c_str());
}

void DrawStudioWorkspaces(ViewerState & state, ViewerState & studio)
{
  const auto & layout = state.ui_layout;
  const bool training = studio.page == StudioPage::Training;
  const bool mapping = studio.page == StudioPage::Mapping;
  if (training && !studio.training_workspace)
    studio.training_workspace = std::make_unique<lidar_viewer::TrainingWorkspace>();
  if (studio.training_workspace) {
    fs::path dataset;
    const lidar_viewer::DatasetAnnotations * sample_annotations = nullptr;
    if (training) {
      dataset = CurrentDatasetRoot(state);
      if (!dataset.empty() && state.review_window && !DatasetInputBusy(state))
        sample_annotations = state.base_frame.annotations.get();
      if (dataset.empty() && state.studio_parent) dataset = CurrentDatasetRoot(studio);
    }
    const bool select_dataset = training && std::exchange(studio.use_reviewed_dataset,false);
    studio.training_workspace->Draw(training,layout,dataset,sample_annotations,select_dataset);
  }
  if (studio.open_benchmark && !studio.benchmark_workspace)
    studio.benchmark_workspace = std::make_unique<lidar_viewer::BenchmarkWorkspace>();
  if (studio.benchmark_workspace) studio.benchmark_workspace->Draw(studio.open_benchmark,layout.scale);
  if (mapping && !studio.mapping_workspace)
    studio.mapping_workspace = std::make_unique<lidar_viewer::MappingWorkspace>();
  if (studio.mapping_workspace) {
    lidar_viewer::MappingInput input;
    if (mapping && !studio.live_mode && !studio.file_groups.empty()) {
      const auto & group = CurrentFileGroup(studio);
      const auto & path = studio.file_groups.size() == 1 && !studio.loaded_source_path.empty() ?
        studio.loaded_source_path : group.path;
      input = {studio.input_revision,group.first_index,group.last_index-group.first_index+1,
        studio.current_index-group.first_index+1,path,RecordingTitle(studio,group)};
    }
    studio.mapping_workspace->Draw(mapping,layout,studio.frames,input,
      studio.live_mode,studio.loading_bag_source.has_value(),
      {studio.calibration,studio.imu_mount,studio.obstacle_height.sensor_mount_m.value_or(InferredMountHeight(studio)),
       studio.obstacle_height.range,studio.imu_level_enabled,studio.obstacle_height.enabled});
  }
}

void BuildViewerInterface(ViewerState & state, GLFWwindow *)
{
  const auto layout = state.ui_layout;
  const float s = layout.scale;
  bool reprocess = false, alignment_changed=false, refresh_objects=false, refresh_detector=false;
  const bool has_input = state.live_mode ? state.live_has_frame : !state.frames.empty();
  const bool example_busy=state.example_removing || (state.example_dataset && state.example_dataset->Progress().Active());
  const bool dataset_input=state.review_window || state.dataset_profile=="dataset" || (!state.live_mode && !state.frames.empty() && state.frames.front().dataset_sample!=nullptr);
  auto & studio = state.studio_parent ? *state.studio_parent : state;
  BuildViewerHeader(state,studio,dataset_input);
  if (studio.page == StudioPage::Samples || studio.page == StudioPage::Training) BuildDatasetBar(state,studio);
  if (studio.page == StudioPage::Mapping || studio.page == StudioPage::Training) {
    DrawStudioWorkspaces(state,studio);
    BuildAppSettings(studio,s);
    lidar_viewer::DrawAboutDialog(state.open_about);
    return;
  }

  ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, {14*s, 10*s});
  BeginPanel("Inspector", layout.sidebar, false);
  ImGui::PopStyleVar();
  const float inspector_footer = state.review_window ? 0.f : ImGui::GetFrameHeight() + 22*s;
  ImGui::BeginChild("InspectorBody", {0, std::max(1.f, ImGui::GetContentRegionAvail().y - inspector_footer)},
    ImGuiChildFlags_None,ImGuiWindowFlags_NoScrollbar|ImGuiWindowFlags_NoScrollWithMouse);
  const float tab_gap = 4*s;
  const float labels_width = dataset_input ? ImGui::CalcTextSize("View").x + ImGui::CalcTextSize("Data").x :
    ImGui::CalcTextSize("View").x + ImGui::CalcTextSize("Align").x + ImGui::CalcTextSize("Ground").x +
      ImGui::CalcTextSize("ROI").x + ImGui::CalcTextSize("Objects").x;
  const int tab_count = dataset_input ? 2 : 5;
  // A tab adds a pixel beyond its label and frame padding. Leave room for
  // that pixel and for rounding at fractional desktop scale factors.
  const float tab_overhead = tab_gap * (tab_count - 1) + 2.f * tab_count;
  const float tab_padding = std::clamp(std::floor((ImGui::GetContentRegionAvail().x - labels_width - tab_overhead) /
    (2.f * tab_count)), .5f*s, 7*s);
  ImGui::PushStyleVar(ImGuiStyleVar_ItemInnerSpacing, {tab_gap, ImGui::GetStyle().ItemInnerSpacing.y});
  ImGui::PushStyleColor(ImGuiCol_Tab, {0,0,0,0});
  ImGui::PushStyleVar(ImGuiStyleVar_FramePadding, {tab_padding, 7*s});
  const bool tabs_open = ImGui::BeginTabBar(state.review_window ? "PointReviewTabs" : "InspectorTabs");
  ImGui::PopStyleVar();
  state.roi_tab_active=false;
  const auto begin_tab = [s,tab_padding,&state](const char * label) {
    ImGui::PushStyleVar(ImGuiStyleVar_FramePadding, {tab_padding, 7*s});
    const bool is_roi=std::strcmp(label, "ROI")==0;
    const bool is_data=std::strcmp(label, "Data")==0;
    const bool open=ImGui::BeginTabItem(label,nullptr,(is_roi && state.roi_tab_requested) || (is_data && state.dataset_tab_requested) ? ImGuiTabItemFlags_SetSelected : 0);
    TraceUi((std::string("tab_")+label).c_str());
    ImGui::PopStyleVar();
    if (open) {
      ImGui::BeginChild(label,{0,std::max(1.f,ImGui::GetContentRegionAvail().y)});
      if (is_roi) {if (state.roi_tab_requested) ImGui::SetScrollY(0);state.roi_tab_requested=false;state.roi_tab_active=true;}
      if(is_data) state.dataset_tab_requested=false;
    }
    return open;
  };
  const auto end_tab=[] {ImGui::EndChild();ImGui::EndTabItem();};
  ImGui::BeginDisabled(state.loading_bag_source.has_value());
  if (tabs_open) {
    if(dataset_input && begin_tab("Data")) {BuildDatasetPanel(state);end_tab();}
    if (begin_tab("View")) {
      const bool panorama=state.camera.projection_mode==CameraState::ProjectionMode::Panorama;
      const auto & annotations = state.DisplayedFrame().annotations;
      const bool labels = state.dataset_show_labels && annotations && !annotations->point_labels.empty();
      SectionTitle("Point appearance");
      ImGui::TextDisabled("Color by");ImGui::SetNextItemWidth(-1);
      if(panorama) {
        auto & camera = state.camera.panorama;
        int color = camera.color_mode == 0 ? 0 : labels ? 1 : state.color_mode + 1;
        if (ImGui::Combo("##PanoramaColor", &color, labels ? "Distance\0Point labels\0" : "Distance\0Intensity\0Height\0Uniform\0")) {
          camera.color_mode = color == 0 ? 0 : 1;
          if (color > 0 && !labels) state.color_mode = color - 1;
        }
        TraceUi("panorama_color");
        if (camera.color_mode == 0) {
          ImGui::TextDisabled("Distance scale (m)");ImGui::SetNextItemWidth(-1);
          float range = camera.range_max;
          if (ImGui::InputFloat("##PanoramaRange", &range, 1, 10, "%.1f") && std::isfinite(range))
            camera.range_max = std::clamp(range, .1f, 1000.f);
          TraceUi("panorama_range");
          Tip("Nearby distances use more of the color scale. Points beyond this limit use the last color.");
        }
      } else {
        ImGui::Combo("##Color", &state.color_mode, "Intensity\0Height\0Uniform\0");
      }
      ImGui::TextDisabled("Point size");ImGui::SetNextItemWidth(-1);
      ImGui::SliderFloat("##PointSize", &state.camera.point_size, 1, 8, "%.1f px", ImGuiSliderFlags_AlwaysClamp);
      TraceUi("view_point_size");
      if (state.color_mode == 1 && (!panorama || (state.camera.panorama.color_mode == 1 && !labels))) {
        ImGui::TextDisabled("Height range (m)");ImGui::SetNextItemWidth(-1);
        ImGui::DragFloatRange2("##HeightRange",&state.height_color_min,&state.height_color_max,.05f,-100,100,"%.2f","%.2f");
        if (!std::isfinite(state.height_color_min)) state.height_color_min=-1;
        if (!std::isfinite(state.height_color_max)) state.height_color_max=4;
        state.height_color_max=std::max(state.height_color_min+.01f,state.height_color_max);
      }
      ImGui::Spacing();ImGui::Spacing();
      if (!panorama) ImGui::Checkbox("Reference grid", &state.grid_settings.enabled);
      if(panorama) {
        SectionTitle("Navigation");
        ImGui::Checkbox("Angle grid", &state.grid_settings.enabled);
        auto & p = state.camera.panorama;
        ImGui::TextDisabled("%.0f° wide  /  %.1f° high",
          p.four_views ? lidar_viewer::kPanoramaSectorFovDeg : p.horizontal_fov, p.vertical_fov);
        ImGui::TextDisabled("%s",p.four_views ? "Drag vertically  |  Scroll to zoom" : "Drag to pan  |  Scroll to zoom");
        if (ImGui::Button("Fit scan [F]", {-1, 0})) ResetCameraToFrame(state);
        TraceUi("panorama_reset");
        if(ImGui::CollapsingHeader("Vertical field of view")) {
          float low=p.elevation_deg-p.vertical_fov*.5f,high=p.elevation_deg+p.vertical_fov*.5f;
          ImGui::TextDisabled("Bottom / top (degrees)");ImGui::SetNextItemWidth(-1);
          if(ImGui::DragFloatRange2("##PanoramaElevation",&low,&high,.1f,-90,90,"%.1f deg","%.1f deg") && std::isfinite(low) && std::isfinite(high)) {
            p.vertical_fov=std::clamp(high-low,2.f,180.f);p.elevation_deg=(high+low)*.5f;lidar_viewer::ClampPanorama(p);
          }
          Tip("Ctrl+click a value to type an exact elevation. Reset fits the current scan once; playback keeps the same view.");
        }
      }
      if (!panorama && ImGui::CollapsingHeader("Grid settings")) {
        bool dirty=false;ImGui::SetNextItemWidth(-1);
        dirty|=ImGui::SliderFloat("##Spacing",&state.grid_settings.spacing,.1f,20,"Spacing: %.1f m",ImGuiSliderFlags_AlwaysClamp);
        ImGui::SetNextItemWidth(-1);dirty|=ImGui::SliderInt("##Extent",&state.grid_settings.count,2,100,"Extent: %d cells",ImGuiSliderFlags_AlwaysClamp);
        ImGui::SetNextItemWidth(-1);dirty|=ImGui::SliderFloat("##GridLines",&state.grid_settings.thickness,1,4,"Line width: %.1f",ImGuiSliderFlags_AlwaysClamp);
        if (dirty) MarkGridDirty(state);
      }
      if (!panorama && ImGui::CollapsingHeader("Camera")) {
        if (state.camera.projection_mode==CameraState::ProjectionMode::View2D) {
          float degrees=state.camera.yaw*180.f/kPi;ImGui::TextDisabled("Top view rotation");ImGui::SetNextItemWidth(-1);
          if (ImGui::DragFloat("##TopRotation",&degrees,.5f,-180,180,"%.1f deg")) state.camera.yaw=std::remainder(degrees,360.f)*kPi/180.f;
          Tip("Right drag or Q/E rotates the view. Ctrl+click for an exact angle.");
        }
        if (ImGui::Button("Sensor origin view",{-1,0})) {
          const bool top=state.camera.projection_mode==CameraState::ProjectionMode::View2D;
          state.camera.target={0,0,0};state.camera.distance=35;
          state.camera.yaw=top ? 0 : -.8f;state.camera.pitch=top ? -1.5707f : .55f;
          StoreCurrentProjectionView(state.camera);
        }
      }
      end_tab();
    }
    if (!dataset_input && begin_tab("Align")) {
      const auto * example=lidar_viewer::FindExampleProfile(state.dataset_profile);
      if(example) {
        SectionTitle("Dataset setup");
        ImGui::TextUnformatted(example->sensor);
        ImGui::TextWrapped("%s",example->alignment_reference ? example->alignment_reference :
          "Sensor axes / mount pose unavailable");
        Tip("The example preset sets orientation. The reference grid and expected ground height can be adjusted per profile.");
      }
      SectionTitle("IMU leveling");
      reprocess|=ImGui::Checkbox("IMU auto level",&state.imu_level_enabled);
      TraceUi("align_auto");
      const auto & applied=state.imu_level_result;
      const auto resolved=lidar_viewer::ResolveDisplayAlignment(state.calibration,state.imu_level_enabled,applied);
      const bool automatic=resolved.imu_active;
      const auto available=automatic ? lidar_viewer::ImuLevelingResult{} :
        lidar_viewer::ComputeImuLeveling(state.base_frame.imu,state.imu_mount);
      const bool applying=state.imu_level_enabled && !automatic && available.applied;
      ImGui::TextColored(automatic ? ui::SuccessColor() :
        (state.imu_level_enabled ? ui::WarningColor() : ui::InfoColor()),"%s",
        automatic ? "AUTO / IMU ACTIVE" : applying ? "APPLYING IMU" :
        state.imu_level_enabled ? "MANUAL FALLBACK" : "MANUAL");
      if (automatic) TraceUi("align_imu_applied");
      ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing,{8*s,5*s});
      ImGui::BeginChild("AlignmentStatus",{0,80*s},ImGuiChildFlags_None,
        ImGuiWindowFlags_NoScrollbar|ImGuiWindowFlags_NoScrollWithMouse);
      {
        ImGui::TextWrapped("%s",automatic ? applied.status.c_str() : applying ? "Updating the point cloud." :
          available.applied ? "IMU available. Auto level is off." : available.status.c_str());
        if (automatic && std::abs(applied.roll_deg)>90)
          ImGui::TextWrapped("Large roll: verify mount axes.");
        else if (automatic) ImGui::TextWrapped("Up is aligned to +Z.");
        else if (state.imu_level_enabled && !applying) ImGui::TextWrapped("Using editable manual pitch / roll.");
      }
      ImGui::EndChild();ImGui::PopStyleVar();
      SectionTitle("Applied display transform");
      if (ImGui::BeginTable("AlignmentValues",2,ImGuiTableFlags_SizingStretchProp)) {
        ImGui::TableSetupColumn("Axis",ImGuiTableColumnFlags_WidthFixed,92*s);
        ImGui::TableSetupColumn("Value",ImGuiTableColumnFlags_WidthStretch);
        const auto input=[&](const char * label,const char * id,float & value,bool read_only,const char * format,float step,bool height=false) {
          ImGui::TableNextRow();ImGui::TableSetColumnIndex(0);ImGui::AlignTextToFramePadding();ImGui::TextUnformatted(label);
          ImGui::TableSetColumnIndex(1);ImGui::SetNextItemWidth(-1);
          const float previous=value;
          const bool changed=ImGui::InputFloat(id,&value,read_only ? 0 : step,read_only ? 0 : step*10,format,
            read_only ? ImGuiInputTextFlags_ReadOnly : 0);
          TraceUi(id);
          if (read_only) Tip("Controlled by IMU. Turn off auto level to edit the saved manual angle.");
          else Tip(height ? "Moves the scan vertically. Shift Expected ground Z under Ground by the same amount to keep the floor reference aligned." :
            "Type an angle in degrees. Full turns wrap into -180 to 180.");
          if (changed && !read_only) {
            if (!std::isfinite(value)) {value=previous;state.ui_error="Alignment values must be finite.";return false;}
            value=height ? std::clamp(value,-5.f,5.f) : std::remainder(value,360.f);
          }
          return changed && !read_only;
        };
        reprocess|=input("Yaw","##Yaw",state.calibration.yaw_deg,false,"%.2f deg",.1f);
        float pitch=resolved.effective.pitch_deg,roll=resolved.effective.roll_deg;
        if (input(automatic ? "Pitch (IMU)" : "Pitch","##Pitch",pitch,automatic,"%.2f deg",.1f)) {
          state.calibration.pitch_deg=pitch;reprocess=true;
        }
        if (input(automatic ? "Roll (IMU)" : "Roll","##Roll",roll,automatic,"%.2f deg",.1f)) {
          state.calibration.roll_deg=roll;reprocess=true;
        }
        reprocess|=input("Z offset","##Z",state.calibration.z_m,false,"%.3f m",.01f,true);
        ImGui::EndTable();
      }
      const float half=(ImGui::GetContentRegionAvail().x-10*s)*.5f;
      if (ImGui::Button("Reset rotation",{half,0})) {
        lidar_viewer::ResetDisplayRotation(state.calibration,state.imu_level_enabled);reprocess=true;
      }
      TraceUi("align_reset_rotation");Tip("Turn off IMU correction and reset yaw/pitch/roll to zero. Keep Z offset and mount settings.");
      ImGui::SameLine();
      if (ImGui::Button(example ? "Example default" : "Reset all",{half,0})) {
        state.calibration=example ? example->default_alignment : CalibrationSettings{};
        if(example && example->default_ground_z)
          state.algorithm_config.ground_removal.gseg3d_ground_height_m=*example->default_ground_z;
        state.imu_level_enabled=false;reprocess=true;
      }
      TraceUi("align_reset_all");Tip(example ? "Restore this example's alignment and any preset ground reference." :
        "Turn off IMU correction and reset display angles and height. Sensor mounting settings are preserved.");
      if (state.base_frame.imu && !state.base_frame.imu->topic.empty()) {
        const auto & imu=*state.base_frame.imu;
        ImGui::TextDisabled("%s -> %s",imu.imu_frame.c_str(),imu.lidar_frame.c_str());
        Tip(imu.topic.c_str());
        const char * clock = imu.acquisition_clock ? "Sensor timestamps" :
          state.live_mode ? "Live receipt time" : "Bag receipt time";
        if (imu.up) ImGui::TextDisabled("%s | offset %.1f ms",clock,imu.skew_ms);
        else ImGui::TextDisabled("%s | no usable match",clock);
        const bool static_mount=imu.imu_to_lidar.has_value();
        const bool matches=state.imu_mount.confirmed && state.imu_mount.imu_frame==imu.imu_frame &&
          state.imu_mount.lidar_frame==imu.lidar_frame;
        ImGui::TextDisabled("Mount: %s",static_mount ? "recorded static TF" : (matches ? "profile" : "not configured for this frame"));
        const bool mounting_open=ImGui::CollapsingHeader("Sensor mounting (advanced)");TraceUi("align_mounting");
        if (mounting_open) {
          ImGui::TextWrapped("Sensor-axis conversion, not the floor tilt. Display corrections are below.");
          if (static_mount) ImGui::TextWrapped("Static TF is active; profile mounting values are not used.");
          ImGui::BeginDisabled(static_mount);
          if (ImGui::Checkbox("Use profile mount",&state.imu_mount.confirmed)) {
            if (state.imu_mount.confirmed) {
              state.imu_mount.imu_frame=imu.imu_frame;state.imu_mount.lidar_frame=imu.lidar_frame;
            }
            reprocess=true;
          }
          ImGui::TextWrapped("Profile pair: %s -> %s",state.imu_mount.imu_frame.c_str(),state.imu_mount.lidar_frame.c_str());
          if (!matches && state.imu_mount.confirmed && ImGui::Button("Use current frame pair",{-1,0})) {
            state.imu_mount.imu_frame=imu.imu_frame;state.imu_mount.lidar_frame=imu.lidar_frame;reprocess=true;
          }
          float mount[]{state.imu_mount.roll_deg,state.imu_mount.pitch_deg,state.imu_mount.yaw_deg};
          ImGui::TextUnformatted("Mount roll / pitch / yaw (deg)");ImGui::SetNextItemWidth(-1);
          if (ImGui::InputFloat3("##ImuMountRpy",mount,"%.2f")) {
            if (std::all_of(mount,mount+3,[](float v){return std::isfinite(v);})) {
              state.imu_mount.roll_deg=std::remainder(mount[0],360.f);
              state.imu_mount.pitch_deg=std::remainder(mount[1],360.f);
              state.imu_mount.yaw_deg=std::remainder(mount[2],360.f);reprocess=true;
            } else state.ui_error="Mount angles must be finite.";
          }
          reprocess|=ImGui::Checkbox("Automatic sensor axes",&state.imu_mount.auto_axes);
          TraceUi("align_axes");
          Tip("For upright VN100 NED/FRD and XT32 sensors, recognize raw versus prepared axes without duplicating a 180-degree conversion. Static TF takes priority. Disable for an intentionally inverted installation.");
          ImGui::EndDisabled();
        }
      }
      ImGui::TextWrapped("Display coordinates only. Raw input and recorded bags are unchanged.");
      end_tab();
    }
    alignment_changed=reprocess;
    if (!dataset_input && begin_tab("Ground")) {
      auto & ground = state.algorithm_config.ground_removal;
      SectionTitle("Ground segmentation");
      if (ImGui::Checkbox("Classify ground", &state.ground_removal_enabled)) {
        reprocess=true;
        if (!state.ground_removal_enabled) {
          if (!state.obstacle_height.enabled || state.ground_view==ViewerState::GroundView::Ground) {
            state.ground_view=ViewerState::GroundView::All;
          }
          ReleaseTerraSeg(state);
        }
      }
      TraceUi("ground_enabled");
      ImGui::TextDisabled("Show");ImGui::SetNextItemWidth(-1);
      int ground_view=static_cast<int>(state.ground_view);
      if (ImGui::Combo("##GroundView",&ground_view,"All points\0Ground only\0Obstacles only\0")) {
        state.ground_view=static_cast<ViewerState::GroundView>(ground_view);
        if (!state.ground_removal_enabled && (state.ground_view==ViewerState::GroundView::Ground ||
            (state.ground_view==ViewerState::GroundView::Obstacles && !state.obstacle_height.enabled))) {
          state.ground_removal_enabled=true;reprocess=true;
        }
      }
      TraceUi("ground_display");
      Tip("Display classified points only. ROI remains active. Switching views reuses the existing result and keeps playback running.");
      auto & height = state.obstacle_height;
      if (ImGui::Checkbox("Filter obstacle height", &height.enabled)) {
        refresh_objects = true;
        if (height.enabled) state.ground_view=ViewerState::GroundView::Obstacles;
        else if (!state.ground_removal_enabled) state.ground_view=ViewerState::GroundView::All;
      }
      TraceUi("obstacle_height_enabled");
      if (height.enabled) {
        float mount = height.sensor_mount_m.value_or(InferredMountHeight(state));
        ImGui::TextDisabled("Sensor mount height (m)");
        ImGui::SetNextItemWidth(-1);
        if (ImGui::InputFloat("##ObstacleMountHeight", &mount, .05f, .5f, "%.2f") && std::isfinite(mount)) {
          height.sensor_mount_m = std::clamp(mount, 0.f, 20.f);
          refresh_objects = true;
        }
        TraceUi("obstacle_sensor_mount");
        Tip("Height from the LiDAR origin to a level floor. The default follows Align and Expected ground Z.");
        if (height.sensor_mount_m && ImGui::SmallButton("Use expected ground Z")) {
          height.sensor_mount_m.reset();
          refresh_objects = true;
        }
        ImGui::TextDisabled("Height above ground (m)");
        auto range = height.range;
        ImGui::SetNextItemWidth(-1);
        if (ImGui::DragFloatRange2("##ObstacleHeightRange", &range.minimum_m, &range.maximum_m,
            .02f, 0.f, 50.f, "Min %.2f", "Max %.2f", ImGuiSliderFlags_AlwaysClamp) && range.Valid()) {
          height.range = range;
          refresh_objects = true;
        }
        TraceUi("obstacle_height_range");
        Metric("Obstacle candidates", CountText(state.visible_obstacles));
      }
      ImGui::TextDisabled("Method");
      const char * modes[] = {"fast_grid", "gseg3d", "patchworkpp", "fugseg", "grid", "ransac", "patchwork_classic", "terraseg", "linefit"};
      const char * labels[] = {"Fast grid", "GSeg3D", "Patchwork++", "FugSeg", "Grid", "RANSAC", "Patchwork (classic)", "TerraSeg Small", "LineFit"};
      const auto count=static_cast<int>(std::size(modes));
      int mode = 0;
      for (int i = 0; i < count; ++i) if (ground.mode == modes[i]) mode = i;
      ImGui::SetNextItemWidth(-1);
      if (ImGui::Combo("##GroundMethod", &mode, labels, count)) {
        ground.mode = modes[mode];
        if (ground.mode!="terraseg") ReleaseTerraSeg(state);
        state.ground_removal_enabled=true;
        reprocess = true;
      }
      TraceUi("ground_method");
      const bool gseg3d=ground.mode=="gseg3d";
      const bool classic_patchwork=ground.mode=="patchwork_classic";
      const bool terraseg=ground.mode=="terraseg";
      const bool linefit=ground.mode=="linefit";
      ImGui::TextDisabled("%s",gseg3d ? "Connected planes / CPU" :
        terraseg ? "Learned ground segmentation / CUDA" :
        linefit ? "Radial ground lines / CPU" :
        classic_patchwork ? "Local planes with fixed thresholds / CPU" :
        ground.mode=="patchworkpp" ? "Adaptive local planes / CPU" : ground.mode=="fugseg" ? "Uncertainty-aware terrain / CPU" :
        ground.mode=="fast_grid" ? "Local terrain grid" : ground.mode=="ransac" ? "Global plane + local check" : "Connected height cells");
      Tip(ground.mode=="ransac" ? "Fits one dominant plane. Prefer local-plane methods when the terrain changes slope." :
        terraseg ? "Official TerraSeg Small. Use Align to level the scan and set the expected ground height." :
        linefit ? "Fits lines to the lowest returns in radial slices. Set Align and the expected ground height before tuning." :
        classic_patchwork ? "Original Patchwork with fixed elevation and flatness thresholds. Sensor height follows Align and Ground reference." :
        ground.mode=="patchworkpp" ? "Original Patchwork++: adaptive local planes, suitable for slopes and uneven roads. Sensor height follows Align." :
        ground.mode=="fugseg" ? "Original FugSeg: uncertainty-aware polar terrain extraction, including sparse and occluded areas." :
        gseg3d ? "Original GSeg3D: plane geometry and connected 3D cells. Ground reference controls the region-growing seeds." :
        "Ground reference and slope limits guide connected local heights. Compare Ground only and Obstacles only when tuning.");
      ImGui::TextDisabled("Expected ground Z (m)");
      ImGui::SetNextItemWidth(-1);
      float reference = ground.gseg3d_ground_height_m;
      if (ImGui::InputFloat("##GroundReferenceZ", &reference, .05f, .5f, "%.2f") && std::isfinite(reference)) {
        ground.gseg3d_ground_height_m = std::clamp(reference, -5.f, 5.f);
        reprocess = true;
      }
      TraceUi("ground_reference");
      if (gseg3d) TraceUi("gseg3d_reference");
      Tip("Set the floor height in aligned coordinates. Use 0 m when the floor is on the grid.");
      if (terraseg && state.ground_removal_enabled) {
        const auto status=EnsureTerraSeg(state).Status();
        ImGui::TextWrapped("%s",status.message.c_str());
        TraceUi("terraseg_status");
#if defined(__linux__) && defined(__x86_64__)
        if (!status.configured) {
          ImGui::TextWrapped("Weights are for non-commercial use (CC BY-NC-SA 4.0). Run the TerraSeg setup command, then retry.");
          if (ImGui::SmallButton("Copy setup command")) {
            const auto script=lidar_viewer::ProjectResourcePath("tools/setup_terraseg.py").u8string();
            std::string command="python3 '";
            for (const char c : script) {
              if (c=='\'') command+="'\\''";
              else command+=c;
            }
            command+="' --accept-noncommercial";
            ImGui::SetClipboardText(command.c_str());
          }
          ImGui::SameLine();
        }
        if ((!status.configured || status.failed) && ImGui::SmallButton("Retry TerraSeg")) {
          ReleaseTerraSeg(state);reprocess=true;
        }
#endif
      }
      const bool ground_settings=ImGui::CollapsingHeader("Algorithm settings");TraceUi("ground_settings");
      if(ground_settings) {
      if (gseg3d || ground.mode == "fast_grid") {
        float cell = ground.gseg3d_cell_size_x_m;
        ImGui::SetNextItemWidth(-1);
        if (ImGui::SliderFloat("##GsegCells", &cell, .2f, 3.f, "XY cell: %.2f m", ImGuiSliderFlags_AlwaysClamp)) {
          ground.gseg3d_cell_size_x_m = ground.gseg3d_cell_size_y_m = cell;
          reprocess = true;
        }
        if (ground.mode == "fast_grid") {
          ImGui::SetNextItemWidth(-1);
          reprocess |= ImGui::SliderFloat("##SeedCells", &ground.gseg3d_cuda_cell_size_m, .25f, 2.f, "Fine cell: %.2f m", ImGuiSliderFlags_AlwaysClamp);
        }
        ImGui::SetNextItemWidth(-1);
        reprocess |= ImGui::SliderFloat("##Inliers", &ground.gseg3d_ground_inlier_threshold_m, .02f, .6f, "Inlier limit: %.2f m", ImGuiSliderFlags_AlwaysClamp);
      } else if (ground.mode=="fugseg") {
        ImGui::TextWrapped("Uncertainty-aware polar grid / TITS 2026");
        ImGui::SetNextItemWidth(-1);
        reprocess|=ImGui::SliderFloat("##FugInlier",&ground.fugseg_inlier_threshold_m,.02f,.5f,"Ground thickness: %.2f m",ImGuiSliderFlags_AlwaysClamp);
        if (ImGui::CollapsingHeader("FugSeg settings")) {
          ImGui::SetNextItemWidth(-1);
          reprocess|=ImGui::SliderFloat("##FugBin",&ground.fugseg_bin_size_m,.25f,3.f,"Radial bin: %.2f m",ImGuiSliderFlags_AlwaysClamp);
          ImGui::SetNextItemWidth(-1);
          reprocess|=ImGui::SliderInt("##FugSegments",&ground.fugseg_num_segments,30,720,"Angular segments: %d",ImGuiSliderFlags_AlwaysClamp);
          ImGui::SetNextItemWidth(-1);
          reprocess|=ImGui::SliderFloat("##FugSlope",&ground.fugseg_max_slope_change_deg,1,45,"Slope change: %.1f deg",ImGuiSliderFlags_AlwaysClamp);
          ImGui::SetNextItemWidth(-1);
          reprocess|=ImGui::SliderFloat("##FugGap",&ground.fugseg_max_gap_m,1,30,"Max radial gap: %.1f m",ImGuiSliderFlags_AlwaysClamp);
          ImGui::TextDisabled("Angular noise H / V (deg)");ImGui::SetNextItemWidth(-1);
          float noise[]={ground.fugseg_horizontal_noise_deg,ground.fugseg_vertical_noise_deg};
          if (ImGui::InputFloat2("##FugAngleNoise",noise,"%.3f")) {
            if (std::isfinite(noise[0]) && std::isfinite(noise[1])) {
              ground.fugseg_horizontal_noise_deg=std::clamp(noise[0],.001f,1.f);
              ground.fugseg_vertical_noise_deg=std::clamp(noise[1],.001f,1.f);reprocess=true;
            }
          }
          Tip("Measurement standard deviations used by the original uncertainty model. Defaults are from the upstream KITTI configuration; tune them to measured sensor noise.");
          ImGui::SetNextItemWidth(-1);
          reprocess|=ImGui::SliderFloat("##FugRangeNoise",&ground.fugseg_range_noise_m,.001f,.1f,"Range noise: %.3f m",ImGuiSliderFlags_AlwaysClamp);
        }
      } else if (ground.mode=="patchworkpp") {
        ImGui::SetNextItemWidth(-1);
        reprocess|=ImGui::SliderFloat("##PatchDistance",&ground.patchwork_distance_threshold_m,.02f,.5f,"Ground thickness: %.2f m",ImGuiSliderFlags_AlwaysClamp);
        if (ImGui::CollapsingHeader("Patchwork++ settings")) {
          ImGui::SetNextItemWidth(-1);
          reprocess|=ImGui::SliderFloat("##PatchSeeds",&ground.patchwork_seed_threshold_m,.02f,.5f,"Seed height: %.2f m",ImGuiSliderFlags_AlwaysClamp);
          ImGui::SetNextItemWidth(-1);
          reprocess|=ImGui::SliderFloat("##PatchSlope",&ground.max_ground_angle_deg,1,45,"Max slope: %.0f deg",ImGuiSliderFlags_AlwaysClamp);
        }
      } else if (linefit) {
        ImGui::SetNextItemWidth(-1);
        reprocess |= ImGui::SliderFloat("##LineFitDistance", &ground.linefit_distance_threshold_m, .02f, .5f,
          "Ground thickness: %.2f m", ImGuiSliderFlags_AlwaysClamp);
        ImGui::SetNextItemWidth(-1);
        reprocess |= ImGui::SliderFloat("##LineFitRange", &ground.linefit_max_range_m, 10.f, 160.f,
          "Range: %.0f m", ImGuiSliderFlags_AlwaysClamp);
      } else if (!classic_patchwork && !terraseg) {
        ImGui::SetNextItemWidth(-1);
        reprocess |= ImGui::SliderFloat("##GroundCells", &ground.candidate_grid_cell_m, .1f, 3.f, "Cell size: %.2f m", ImGuiSliderFlags_AlwaysClamp);
        ImGui::SetNextItemWidth(-1);
        reprocess|=ImGui::SliderFloat("##PlaneDistance",&ground.final_distance_threshold_m,.02f,.5f,"Ground thickness: %.2f m",ImGuiSliderFlags_AlwaysClamp);
      }
      if (gseg3d) {
        ImGui::SetNextItemWidth(-1);
        reprocess|=ImGui::SliderFloat("##GroundContinuity",&ground.gseg3d_max_ground_height_deviation_m,.05f,.6f,"Height continuity: %.2f m",ImGuiSliderFlags_AlwaysClamp);
        Tip("Maximum centroid height change between connected cells. A limit below slope x cell width breaks ramps.");
      }
#ifdef LIDAR_VIEWER_HAS_CUDA
      if (ground.mode!="gseg3d" && ground.mode!="patchworkpp" && ground.mode!="fugseg" && !classic_patchwork && !terraseg && !linefit) {
        reprocess |= ImGui::Checkbox("Use CUDA", &ground.use_cuda);
        TraceUi("ground_cuda");
      }
#else
      if (ground.mode!="gseg3d" && ground.mode!="patchworkpp" && ground.mode!="fugseg" && !classic_patchwork && !terraseg && !linefit)
        ImGui::TextDisabled("CPU backend");
#endif
      }
      ImGui::Spacing();Metric("Ground points", CountText(state.status_ground));
      const auto total_classified=state.ProcessedFrame().points.size();
      if (gseg3d && state.ground_removal_enabled && state.ground_stage_ms && !reprocess &&
          !GeometryPending(state) && state.processed_obstacles==total_classified &&
          state.exclusion_removed_count<total_classified) {
        ImGui::TextWrapped("No ground classified. Set Expected ground Z to the floor height after Align.");
        TraceUi("gseg3d_no_ground");
      }
      if(state.ground_removal_enabled && state.status_ground_average_ms>=0)
        ImGui::TextDisabled("Average %.3f s",state.status_ground_average_ms*.001);
      else ImGui::TextDisabled(state.ground_removal_enabled ? "Average --" : "Ground detection off");
      Tip("Mean of the last 30 completed ground segmentation jobs. File reading, alignment, ROI and clustering are excluded.");
      end_tab();
    }
    if (!dataset_input && begin_tab("ROI")) {
      BuildRoiEditor(state);
      end_tab();
    }
    if (!dataset_input && begin_tab("Objects")) {
      auto & detection=state.algorithm_config.detection;
      auto & clustering=state.algorithm_config.clustering;
      SectionTitle("Object analysis");
      if (ImGui::Button("Perception benchmark",{-1,0})) studio.open_benchmark = true;
      TraceUi("open_benchmark");
      bool enabled=detection.enabled || clustering.enabled;
      if (enabled) state.object_method=detection.enabled ? ObjectMethodForModel(detection.model) :
        (clustering.mode=="euclidean_3d" ? 1 : 2);
      const bool toggled=ImGui::Checkbox("Enable objects",&enabled);
      bool object_settings_changed=toggled;
      TraceUi("object_enable");
      if (kObjectModels[state.object_method]) {
        ImGui::SameLine(ImGui::GetWindowContentRegionMax().x-65*s);ImGui::BeginDisabled(!enabled);
        if (ImGui::Checkbox("IDs",&state.tracking_params.enabled)) {
          object_settings_changed=true;
          ResetTracking(state);TrackCurrentDetections(state);FilterDetections(state);
        }
        TraceUi("tracking_ids");
        ImGui::EndDisabled();Tip("Keep the same ID across frames using 3D Kalman prediction and global matching.");
      }
      const bool method_changed=BuildObjectMethodPicker(state,s);
      object_settings_changed|=method_changed;
      const char * model=kObjectModels[state.object_method];
      const bool learned=model!=nullptr;
      const bool base_model=learned && std::string_view(model)=="base";
      const bool transfusion=learned && std::string_view(model)=="transfusion";
      const bool sigma=learned && std::string_view(model)=="sigma";
      const bool short_v4=learned && std::string_view(model)=="short_range_v4";
      if (toggled || method_changed) {
        const bool was_detection=detection.enabled;
        const bool was_clustering=clustering.enabled;
        if (method_changed && learned) {
          if (model!=detection.model) {
            detection.model=model;detection.min_confidence=DetectorPresetScore(detection.model);
            InvalidateDetectorFrame(state);state.detector_completed=0;
            ResetTracking(state);
          }
        }
        detection.enabled=enabled && learned;
        clustering.enabled=enabled && !learned;
        if (!learned) clustering.mode=state.object_method==1 ? "euclidean_3d" : "euclidean";
        if (was_detection && !detection.enabled) {state.detector_cli_override=false;ResetTracking(state);}
        if (detection.enabled && !was_detection) {
          refresh_detector=true;
          TrackCurrentDetections(state);
          if (state.detector && (!state.detector->Status().configured || state.detector->Status().failed)) state.detector_retry=true;
        }
        refresh_objects=was_clustering!=clustering.enabled || clustering.enabled;
        if (clustering.enabled && !state.ground_removal_enabled) {state.ground_removal_enabled=true;reprocess=true;}
        FilterDetections(state);
      }
      BuildDetectorSetupProgress(state);
      if (learned) {
        if (enabled && !(state.detector_setup_progress.Active() && state.detector_setup_model==model)) {
          const auto status=state.detector ? state.detector->Status() : lidar_viewer::DetectorStatus{};
          if(!state.detector_input || state.detector_input->empty()) {
            ImGui::TextColored(ui::WarningColor(),"Open a point cloud to start detection");
          } else if(status.failed || !state.detector_error.empty()) {
            ImGui::TextColored(ui::ErrorColor(),"Object detection unavailable");
            const auto & error=state.detector_error.empty() ? status.message : state.detector_error;
            ImGui::TextWrapped("%s",error.c_str());
          } else if(!status.configured && state.detector) {
            ImGui::TextColored(ui::WarningColor(),"Detection model is not installed");
            TraceUi("object_status_missing");
            ImGui::TextWrapped("Use Install beside the model in the Method list.");
          } else if(!status.ready) {
            ImGui::TextColored(ui::InfoColor(),"Loading detection model...");
          } else {
            ImGui::TextColored(ui::SuccessColor(),"Detection ready | %s",status.provider=="CUDAExecutionProvider" ? "CUDA GPU" : "CPU");
            TraceUi("object_status_ready");
          }
          TraceUi("object_status");
        }
        ImGui::TextDisabled("%s",detection.model=="short_range" ? "TIER IV AWML / ConvNeXt 2.0" :
          short_v4 ? "Autoware ShortRange v4.1" :
          base_model ? "Autoware CenterPoint base v4.1" :
          sigma ? "Autoware CenterPoint Sigma v4.1" :
          transfusion ? "Autoware TransFusion v2.1" : "Autoware CenterPoint tiny v4.1");
        if(sigma) ImGui::TextWrapped("Mean boxes from the uncertainty-trained head. Uses XYZ; no reflectivity required.");
        Tip(detection.model=="short_range" || short_v4 ?
          "Original close-range model; XY range +/-51.2 m. Uses the full gravity-aligned scan before ground/ROI filtering. Ground height and IMU alignment must be correct." :
          transfusion ? "Uses the original reflectivity from the full aligned scan. XY range +/-92.16 m." :
          "Original Autoware model; XY range +/-76.8 m. Uses the full gravity-aligned scan before ground/ROI filtering. Ground height and IMU alignment must be correct.");
        const auto model_status=state.detector ? state.detector->Status() : lidar_viewer::DetectorStatus{};
        if (enabled && model_status.failed && ImGui::Button("Retry model",{-1,0})) state.detector_retry=true;
        if(ImGui::TreeNode("Inference performance")) {
          ImGui::SetNextItemWidth(-1);
          ImGui::SliderInt("##DetectorCpuThreads",&detection.cpu_threads,0,
            std::min(64,std::max(1,static_cast<int>(std::thread::hardware_concurrency()))),
            detection.cpu_threads==0 ? "Auto" : "%d CPU threads");
          TraceUi("object_cpu_threads");
          if(ImGui::IsItemDeactivatedAfterEdit()) {state.detector_retry=true;refresh_detector=true;}
          Tip("0 selects an automatic pool. Tune for this computer; more threads may slow playback. Takes effect after release. CUDA inference keeps its own pool.");
          ImGui::TreePop();
        }
        ImGui::Spacing();SectionTitle("Targets");
        const std::array<int,5> classes={3,4,0,2,1};
        bool filter_changed=false;
        if (ImGui::SmallButton("All")) {detection.classes=lidar_viewer::algorithms::DetectionParams::AllClasses;filter_changed=true;}TraceUi("object_targets_all");
        ImGui::SameLine();
        if (ImGui::SmallButton("Clear")) {detection.classes=0;filter_changed=true;}TraceUi("object_targets_clear");
        if (ImGui::BeginTable("##TargetClasses",2,ImGuiTableFlags_SizingStretchSame)) {
          for (const int id:classes) {
            ImGui::TableNextColumn();bool selected=(detection.classes & (1u<<id))!=0;
            if (ImGui::Checkbox(lidar_viewer::algorithms::DetectionClassName(id),&selected)) {
              if (selected) detection.classes|=1u<<id;else detection.classes&=~(1u<<id);
              filter_changed=true;
            }
            TraceUi(("object_target_"+std::to_string(id)).c_str());
          }
          ImGui::EndTable();
        }
        if (!detection.classes) ImGui::TextColored(ui::WarningColor(),"No targets selected");
        ImGui::AlignTextToFramePadding();ImGui::TextUnformatted("Min score");ImGui::SameLine();
        ImGui::SetNextItemWidth(-1);float score=detection.min_confidence;
        if(ImGui::InputFloat("##DetectionScore",&score,.01f,.1f,"%.2f") && std::isfinite(score)) {
          detection.min_confidence=std::round(std::clamp(score,.1f,1.f)*100.f)/100.f;filter_changed=true;
        }
        TraceUi("object_score");
        Tip("Type a score from 0.10 to 1.00, or use -/+ for 0.01 steps (Ctrl: 0.10). Filters cached results without rerunning inference. Scores are not calibrated probabilities.");
        if (filter_changed) {object_settings_changed=true;FilterDetections(state);}
        if (detection.min_confidence<DetectorPresetScore(detection.model)) {
          ImGui::TextColored(ui::WarningColor(),"Low-confidence candidates visible");
          Tip("Lower scores increase false positives. The starting score depends on the selected model.");
        }
        if (enabled) {
          ImGui::Spacing();SectionTitle("Runtime");
          const auto status=state.detector ? state.detector->Status() : lidar_viewer::DetectorStatus{};
          if (status.ready) {
            if (state.runtime_session!=state.tracking_session) {
              state.runtime_session=state.tracking_session;state.runtime_sample_valid=false;
            }
            if (state.detector_completed==state.detector_revision &&
                (!state.runtime_sample_valid || filter_changed || ImGui::GetTime()-state.runtime_sample_time>=1.)) {
              state.runtime_sample_valid=true;state.runtime_sample_time=ImGui::GetTime();
              state.runtime_shown=state.detections.size();state.runtime_candidates=state.full_detections.size();
              state.runtime_latency_ms=state.detector_latency_ms;state.runtime_detail=state.detector_detail;
            }
            Metric("Backend",status.provider=="CUDAExecutionProvider" ? "CUDA GPU" : "CPU");
            Metric("Last shown / found",state.runtime_sample_valid ?
              std::to_string(state.runtime_shown)+" / "+std::to_string(state.runtime_candidates) : "-- / --");
            if(state.status_object_average_ms>=0) ImGui::TextDisabled("Average %.3f s",state.status_object_average_ms*.001);
            else ImGui::TextDisabled("Average --");
            Tip("Mean of the last 30 completed detections, including packing, IPC and model processing. Model loading and queue wait are excluded.");
          }
        }
        const bool tracking_options=ImGui::CollapsingHeader("Tracking options");TraceUi("tracking_options");
        if (tracking_options) {
          ImGui::TextDisabled("Sensor-relative position and speed");
          Tip("Motion is relative to the leveled LiDAR. Sensor movement affects the speed and trail. Tracking uses acquisition times when available.");
          bool reset=false;
          ImGui::SetNextItemWidth(-1);
          object_settings_changed|=ImGui::SliderFloat("##TrackHold",&state.tracking_params.max_missed_s,.1f,2.f,"Keep ID for: %.1f s");
          TraceUi("tracking_hold");
          Tip("Retain the ID when detections disappear. Newly confirmed IDs show shorter predictions. The est. label marks a predicted position.");
          ImGui::SetNextItemWidth(-1);
          object_settings_changed|=ImGui::SliderInt("##TrackConfirm",&state.tracking_params.confirmation_hits,1,10,"Confirm after: %d hits");
          TraceUi("tracking_confirm");
          object_settings_changed|=ImGui::Checkbox("Motion trails",&state.tracking_params.show_trails);
          ImGui::SameLine();object_settings_changed|=ImGui::Checkbox("Speed",&state.tracking_params.show_speed);
          if (ImGui::Button("Reset tracks")) reset=true;
          TraceUi("tracking_reset");
          if (reset) {ResetTracking(state);TrackCurrentDetections(state);FilterDetections(state);}
          if (state.tracker && state.tracking_params.enabled) {
            const auto & stats=state.tracker->Stats();
            ImGui::TextDisabled("%zu confirmed  |  %zu new  |  %zu predicted",stats.confirmed,stats.tentative,stats.coasting);
            ImGui::TextDisabled("Tracking: %.2f ms",stats.processing_ms);
            if (!state.base_frame.timestamp_ns) ImGui::TextDisabled("Scan rate: %.1f Hz (assumed)",state.input_fps_estimate.value_or(10.));
            if (stats.capacity_dropped) ImGui::TextWrapped("Tracking capacity reached: %zu candidates without IDs",stats.capacity_dropped);
          }
          if (!state.tracking_error.empty()) ImGui::TextWrapped("Tracking: %s",state.tracking_error.c_str());
        }
        if (ImGui::CollapsingHeader("Cluster overlay")) {
          if (ImGui::Checkbox("Show obstacle clusters",&clustering.enabled)) {
            refresh_objects=true;
            if (clustering.enabled && !state.ground_removal_enabled) {state.ground_removal_enabled=true;reprocess=true;}
          }
          Tip("Geometric groups have no semantic class. This optional overlay is independent of CenterPoint.");
        }
      } else {
        ImGui::TextWrapped("Groups nearby obstacle points. No person or vehicle classification.");
        Metric("Clusters",std::to_string(state.clusters.size()));
        if(state.status_object_average_ms>=0) ImGui::TextDisabled("Average %.3f s",state.status_object_average_ms*.001);
      }
      if (!learned || clustering.enabled) {
        ImGui::Spacing();SectionTitle("Clustering");
        ImGui::BeginDisabled(!enabled);
        ImGui::SetNextItemWidth(-1);
        refresh_objects|=ImGui::SliderFloat("##ClusterDistance",&clustering.tolerance_m,.1f,1.5f,"Distance: %.2f m",ImGuiSliderFlags_AlwaysClamp);
        ImGui::SetNextItemWidth(-1);
        refresh_objects|=ImGui::SliderFloat("##ClusterVerticalGap",&clustering.max_vertical_gap_m,.1f,2.5f,"Vertical gap: %.2f m",ImGuiSliderFlags_AlwaysClamp);
        ImGui::EndDisabled();
      }
      if (object_settings_changed || refresh_objects) RememberObjectSettings(state);
      end_tab();
    }
    ImGui::EndTabBar();
  }
  ImGui::EndDisabled();
  ImGui::PopStyleColor();
  ImGui::PopStyleVar();
  if (!state.roi_tab_active && !state.roi_tab_requested && !state.roi_gesture.active) state.roi_tool=ViewerState::RoiTool::Navigate;
  ImGui::EndChild();
  if (!state.review_window) {
    ImGui::Separator();
    const bool pending_exclusions = state.applying_exclusions ||
      !lidar_viewer::SameRoiExclusions(state.roi, state.applied_exclusions);
    if (state.save_requested && pending_exclusions) {
      state.save_requested = false;
      SetTransientStatus(state, "Apply the edited ROI before saving");
    }
    ImGui::BeginDisabled(pending_exclusions);
    const bool save = ImGui::Button("Save profile");
    TraceUi("save_profile");
    ImGui::EndDisabled();
    Tip(pending_exclusions ? "Apply the edited ROI before saving this profile." : "Save the current settings for the next session. Ctrl+S.");
    if ((save || state.save_requested) && !state.roi_gesture.active) {
      state.save_requested = false;
      try {
        SaveSettings(state);
        SetTransientStatus(state, "Profile saved");
        state.ui_error.clear();
      } catch (const std::exception & error) {
        state.ui_error = std::string("Profile was not saved: ") + error.what();
      }
    }
    const bool unsaved = !lidar_viewer::SameRoi(state.roi, state.saved_roi) ||
      !lidar_viewer::SameRoi(state.display_roi, state.saved_display_roi);
    if (pending_exclusions || unsaved) {
      ImGui::SameLine();
      ImGui::AlignTextToFramePadding();
      ImGui::TextColored(ui::WarningColor(), "%s", pending_exclusions ? "Apply ROI first" : "Unsaved ROI");
    }
  }
  ImGui::End();

  // An unobtrusive divider belongs to application layout, not a data profile.
  const auto & side=layout.sidebar;
  ImGui::SetNextWindowPos({side.x+side.w+2*s,side.y});ImGui::SetNextWindowSize({12*s,side.h});
  ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding,{0,0});
  ImGui::Begin("##InspectorDivider",nullptr,ImGuiWindowFlags_NoDecoration|ImGuiWindowFlags_NoBackground|
    ImGuiWindowFlags_NoSavedSettings|ImGuiWindowFlags_NoMove|ImGuiWindowFlags_NoNav|ImGuiWindowFlags_NoBringToFrontOnFocus);
  ImGui::InvisibleButton("##Resize",{12*s,std::max(1.f,side.h)});TraceUi("inspector_resize");
  const bool resizing=ImGui::IsItemActive();
  if (ImGui::IsItemHovered() || resizing) {
    ImGui::SetMouseCursor(ImGuiMouseCursor_ResizeEW);
    const auto a=ImGui::GetItemRectMin(),b=ImGui::GetItemRectMax();
    ImGui::GetWindowDrawList()->AddLine({(a.x+b.x)*.5f,a.y+12*s},{(a.x+b.x)*.5f,b.y-12*s},ImGui::GetColorU32(ImGuiCol_SliderGrab),2*s);
    Tip("Drag to resize the inspector. Double-click to reset.");
  }
  if (resizing && ImGui::GetIO().MouseDelta.x!=0) {
    studio.inspector_width=std::clamp(studio.inspector_width+ImGui::GetIO().MouseDelta.x/s,280.f,520.f);studio.app_settings_dirty=true;
  }
  if (ImGui::IsItemHovered() && ImGui::IsMouseDoubleClicked(ImGuiMouseButton_Left)) {studio.inspector_width=320;studio.app_settings_dirty=true;}
  if (!resizing && studio.inspector_resizing && studio.app_settings_dirty) SaveAppSettings(studio);
  studio.inspector_resizing=resizing;ImGui::End();ImGui::PopStyleVar();

  const auto * group = !state.live_mode && has_input ? &state.file_groups[state.current_file_group] : nullptr;
  const bool hide_transport = layout.transport.h == 0;
  auto transport = layout.transport;
  transport.h = std::max(1.f, transport.h);
  ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, {12*s, 8*s});
  ImGui::PushStyleVar(ImGuiStyleVar_WindowBorderSize, hide_transport ? 0.f : 1.f);
  BeginPanel("Transport", transport, false, hide_transport ? ImGuiWindowFlags_NoBackground | ImGuiWindowFlags_NoInputs : 0);
  ImGui::PopStyleVar(2);
  ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing, {8*s, 5*s});
  ImGui::PushStyleVar(ImGuiStyleVar_FramePadding, {8*s, 4*s});
  if (!hide_transport) {
    const bool input_busy = example_busy || state.loading_bag_source || state.folder_scan_future.valid() ||
      state.bag_picker.Active() || state.dataset_edit_future.valid();
    const bool show_details = layout.transport_content == lidar_viewer::TransportContent::Full;
    if (!state.review_window) {
      BuildScansOpenButton(state, input_busy);
      ImGui::SameLine();
      BuildLiveSensorButton(state,input_busy);
      if (group) {
        ImGui::SameLine();
        const bool changing_sequence = state.manual_frame_target &&
          (*state.manual_frame_target < group->first_index || *state.manual_frame_target > group->last_index);
        BuildMapRecordingButton(state,*group,input_busy || changing_sequence);
      }
      if (show_details) ImGui::SameLine();
    }
    if (show_details) {
      if (state.live_mode) BuildLiveTransport(state, input_busy);
      else BuildPlaybackTransport(state, group);
    }
  }
  ImGui::PopStyleVar(2);
  BuildFolderPicker(state);
  if (state.open_live_dialog) {ImGui::OpenPopup("Live sensors");state.open_live_dialog=false;}
  BuildLiveDialog(state);
  BuildRoiExportDialog(state);
  ImGui::End();

  ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, {16.f * s, 4.f * s});
  const double status_now=ImGui::GetTime();
  if (status_now-state.status_sample_time>=1. || state.status_sample_time==0) {
    state.status_sample_time=status_now;state.status_processing_ms=state.processing_ms;
    state.status_roi_ms=state.roi_ms;state.status_fps=state.current_view_fps;
    state.status_points=VisiblePoints(state).count;state.status_live_display=state.live_display_sequence;
    state.status_ground=state.ground_removed_count;
    state.status_ground_average_ms=state.ground_average.Count() ? state.ground_average.MeanMs() : -1.;
    const auto & objects=state.algorithm_config.detection.enabled ? state.object_average : state.clustering_average;
    state.status_object_average_ms=objects.Count() ? objects.MeanMs() : -1.;
    state.status_live_received=state.live_stats.clouds;
    if (std::getenv("LIDAR_VIEWER_UI_TRACE")) {
      std::cout<<"Status sample "<<state.status_sample_time<<std::endl;
      std::cout<<"Stage averages: ground "<<state.ground_average.Count()<<' '<<state.status_ground_average_ms
        <<" object "<<objects.Count()<<' '<<state.status_object_average_ms<<std::endl;
    }
  }
  const bool status_busy=state.requested_frame.has_value() || GeometryPending(state);
  if (status_busy && !state.pending_read_started) state.pending_read_started=status_now;
  if (!status_busy) state.pending_read_started.reset();
  const bool long_wait=state.pending_read_started && status_now-*state.pending_read_started>.75;
  BeginChromeStrip("Status", layout.status, true);
  const bool stage_metrics=!dataset_input && layout.status.w>850.f*s;
  const float ground_metric_width = ImGui::CalcTextSize("Ground avg 00.000 s").x + 12*s;
  const float object_metric_width = ImGui::CalcTextSize("Clusters avg 00.000 s").x + 12*s;
  const float fps_metric_width = ImGui::CalcTextSize("UI 000 fps").x + 12*s;
  const float metrics_width = fps_metric_width + 8*s + (stage_metrics ? ground_metric_width + object_metric_width : 0.f);
  ImGui::PushClipRect(
    {layout.status.x, layout.status.y},
    {layout.status.w - metrics_width - 12*s, layout.status.y + layout.status.h}, true);
  auto & status_error = state.ui_error.empty() ? state.frame_load_error : state.ui_error;
  if (!status_error.empty()) {
    ImGui::PushStyleVar(ImGuiStyleVar_FramePadding, {4*s, 0});
    const bool dismiss = ImGui::SmallButton("x##Dismiss error");
    ImGui::PopStyleVar();
    TraceUi("dismiss_error");
    Tip("Dismiss error");
    ImGui::SameLine();
    ImGui::TextColored(ui::ErrorColor(), "%s", status_error.c_str());
    Tip(status_error.c_str());
    if (dismiss) status_error.clear();
  }
  else if (state.loading_bag_source && state.input_load) {
    const auto progress=state.input_load->Snapshot();
    ImGui::TextColored(ui::InfoColor(),"%s | %s frames | %s",
      state.input_load->Cancelled() ? "Canceling..." : lidar_viewer::InputLoadStageName(progress.stage),
      CountText(progress.frames).c_str(),LoadEta(progress,state.input_load->Cancelled()).c_str());
  }
  else if (state.opening_input_folder) ImGui::TextColored(ui::InfoColor(), "Searching for recordings...");
  else if (!state.transient_status.empty()) ImGui::TextColored(ui::SuccessColor(), "%s", state.transient_status.c_str());
  else if (long_wait) ImGui::TextDisabled("%s",state.requested_frame ? "Reading selected frame..." :
    state.pending_detection_frame ? "Detecting objects in next scan..." : "Processing selected frame...");
  else if (state.live_mode) {
    if (state.live_has_frame) ImGui::TextDisabled("%zu points | Displayed %llu / received %llu", state.status_points,
      static_cast<unsigned long long>(state.status_live_display), static_cast<unsigned long long>(state.status_live_received));
    else ImGui::Dummy({0, ImGui::GetTextLineHeight()});
  }
  else if (has_input) {
    ImGui::TextDisabled("%s points", CountText(state.status_points).c_str());
    if (!state.live_mode && state.current_index < state.frames.size()) {
      const auto & handle = state.frames[state.current_index];
      if (handle.format == InputFormat::Ros2Bag) {
        ImGui::SameLine();
        if (const auto & fusion = handle.bag_fusion) {
          const auto & read_issues = state.base_frame.bag_read_issues;
          const bool complete = fusion->unavailable.empty() && read_issues.empty();
          const auto visible_topics = 1+fusion->aligned.size()-std::min(fusion->aligned.size(),read_issues.size());
          ImGui::TextColored(complete ? ui::SuccessColor() : ui::WarningColor(),
            "%zu/%zu topics | %s",visible_topics,fusion->topics->size(),handle.bag_topic.c_str());
          TraceUi(complete ? "bag_lidars_aligned" : "bag_lidars_partial");
          if (ImGui::BeginItemTooltip()) {
            ImGui::Text("Reference  %s",handle.bag_topic.c_str());
            if (!state.base_frame.frame_id.empty()) ImGui::Text("Target frame  %s",state.base_frame.frame_id.c_str());
            for (const auto & part : fusion->aligned) {
              const auto failure = std::find_if(read_issues.begin(),read_issues.end(),[&](const auto & issue) {
                return issue.topic==part.handle.bag_topic;
              });
              if (failure == read_issues.end()) ImGui::Text("Aligned  %s",part.handle.bag_topic.c_str());
              else ImGui::TextWrapped("%s  %s",failure->topic.c_str(),failure->message.c_str());
            }
            for (const auto & part : fusion->unavailable) {
              ImGui::Text("%s  %s",(*fusion->topics)[part.topic_index].c_str(),
                part.reason == lidar_viewer::BagScanFusion::Reason::MissingTf ? "missing TF" : "no scan within 50 ms");
            }
            ImGui::EndTooltip();
          }
        } else {
          ImGui::TextDisabled("%s",handle.bag_topic.c_str());
        }
      }
    }
  }
  else ImGui::Dummy({0, ImGui::GetTextLineHeight()});
  ImGui::PopClipRect();
  ImGui::SameLine(layout.status.w-metrics_width);
  ImGui::PushStyleVar(ImGuiStyleVar_CellPadding,{0,0});
  if (ImGui::BeginTable("##StatusMetrics",stage_metrics ? 3 : 1,ImGuiTableFlags_SizingFixedFit)) {
    if(stage_metrics) {
      ImGui::TableSetupColumn("Ground",ImGuiTableColumnFlags_WidthFixed,ground_metric_width);
      ImGui::TableSetupColumn("Objects",ImGuiTableColumnFlags_WidthFixed,object_metric_width);
    }
    ImGui::TableSetupColumn("FPS",ImGuiTableColumnFlags_WidthFixed,fps_metric_width);
    ImGui::TableNextRow();
    if(stage_metrics) {
      ImGui::TableSetColumnIndex(0);
      if(!state.ground_removal_enabled) ImGui::TextDisabled("Ground off");
      else if(state.status_ground_average_ms<0) ImGui::TextDisabled("Ground avg --");
      else ImGui::TextDisabled("Ground avg %.3f s",state.status_ground_average_ms*.001);
      TraceUi("ground_average");
      if(ImGui::IsItemHovered()) {
        ImGui::BeginTooltip();ImGui::TextUnformatted("Ground segmentation only | last 30 completed jobs");
        ImGui::Text("Last %.2f ms | %zu samples",state.ground_average.LastMs(),state.ground_average.Count());
        ImGui::Text("Full processing %.2f ms | ROI %.2f ms",state.status_processing_ms,state.status_roi_ms);ImGui::EndTooltip();
      }
      ImGui::TableSetColumnIndex(1);
      const char * label=state.algorithm_config.detection.enabled ? "Objects" : "Clusters";
      const bool active=state.algorithm_config.detection.enabled ||
        ((state.ground_removal_enabled || state.obstacle_height.enabled) && state.algorithm_config.clustering.enabled);
      if(!active) ImGui::TextDisabled("Objects off");
      else if(state.status_object_average_ms<0) ImGui::TextDisabled("%s avg --",label);
      else ImGui::TextDisabled("%s avg %.3f s",label,state.status_object_average_ms*.001);
      TraceUi("object_average");
      Tip(state.algorithm_config.detection.enabled ?
        "Last 30 completed detections: packing, IPC and model processing. Model loading and queue wait excluded. Refreshed once a second." :
        "Last 30 completed geometric clustering jobs. These groups have no semantic class. Refreshed once a second.");
    }
    ImGui::TableSetColumnIndex(stage_metrics ? 2 : 0);ImGui::TextDisabled("UI %.0f fps",state.status_fps);ImGui::EndTable();
  }
  ImGui::PopStyleVar();
  ImGui::End();
  ImGui::PopStyleVar();

  const auto & view=layout.viewport;
  if (view.w>300*s && view.h>100*s) {
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding,{6*s,6*s});
    ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing,{5*s,0});
    ImGui::PushStyleVar(ImGuiStyleVar_FramePadding,{6*s,5*s});
    const bool top=state.camera.projection_mode==CameraState::ProjectionMode::View2D;
    const bool panorama=state.camera.projection_mode==CameraState::ProjectionMode::Panorama;
    BeginPanel("Canvas tools",{view.x+12*s,view.y+10*s,std::min(view.w-24*s,(panorama ? 251 : 179)*s),42*s},false);
    const auto mode_button=[&](const char * label,bool selected,float width,const char * trace) {
      ImGui::PushStyleColor(ImGuiCol_Button,selected ? ui::SelectionColor() : ImVec4{0,0,0,0});
      const bool clicked=ImGui::Button(label,{width*s,30*s});
      TraceUi(trace);
      ImGui::PopStyleColor();
      return clicked;
    };
    if (mode_button("3D",!top && !panorama,32,"camera_3D")) {SelectRoiTool(state,ViewerState::RoiTool::Navigate);SetProjectionMode(state,CameraState::ProjectionMode::View3D);}
    ImGui::SameLine();
    if (mode_button("2D",top,32,"camera_2D")) SetProjectionMode(state,CameraState::ProjectionMode::View2D);
    ImGui::SameLine();
    if (mode_button("Panorama",panorama,86,"camera_Panorama")) {SelectRoiTool(state,ViewerState::RoiTool::Navigate);SetProjectionMode(state,CameraState::ProjectionMode::Panorama);}
    if (panorama) {
      ImGui::SameLine(0,12*s);
      auto & four_views=state.camera.panorama.four_views;
      if (mode_button("4 views",four_views,67,"panorama_four_views")) four_views=!four_views;
      Tip("Split the panorama into Front, Rear, Left and Right. Click again for one view.");
    }
    ImGui::End();ImGui::PopStyleVar(3);
  }
  auto * draw=ImGui::GetBackgroundDrawList();
  const ImU32 muted = ImGui::GetColorU32(ImGuiCol_TextDisabled);
  if (!has_input && !state.live_mode && !state.loading_bag_source && !state.open_dataset_review &&
      !state.open_data_panel && !ImGui::IsPopupOpen(nullptr, ImGuiPopupFlags_AnyPopup) && view.w > 330*s && view.h > 140*s) {
    const char * hint = state.review_window ? "Open or drop point cloud files" : "Open or drop a point cloud or recording";
    const auto size = ImGui::CalcTextSize(hint);
    const float center = view.x + view.w * .5f;
    const float y = view.y + view.h * .5f;
    draw->AddRectFilled({center - size.x*.5f - 18*s, y - 38*s}, {center + size.x*.5f + 18*s, y + size.y + 12*s},
      ImGui::ColorConvertFloat4ToU32(ui::OverlayBackground()), 8*s);
    lidar_viewer::DrawUiIcon(draw, lidar_viewer::UiIcon::Cloud, {center - 12*s, y - 28*s}, 24*s,
      ImGui::ColorConvertFloat4ToU32(ui::InfoColor()));
    draw->AddText({center - size.x*.5f, y}, muted, hint);
  }
  const bool panorama = state.camera.projection_mode == CameraState::ProjectionMode::Panorama;
  if (panorama && has_input) DrawPanoramaOverlay(*draw, state);
  const auto handles=RoiHandlePoints(state);
  if (!handles.empty() && !state.loading_bag_source) {
    draw->PushClipRect({view.x,view.y},{view.x+view.w,view.y+view.h},true);
    const auto & color=lidar_viewer::RoiBoxColor(EditedRoi(state).boxes[SelectedRoi(state)]);
    const ImU32 accent=ImGui::ColorConvertFloat4ToU32({color.r,color.g,color.b,1});
    for (int i=0;i<4;++i) draw->AddLine(handles[i*2].screen,handles[(i*2+2)%8].screen,accent,1.5f*s);
    draw->AddLine(handles[5].screen,handles.back().screen,accent,1.5f*s);
    for (const auto & h : handles) {
      const auto p=h.screen;
      const bool hover=std::hypot(p.x-state.camera.last_x,p.y-state.camera.last_y)<11*s;
      if (h.rotate) {draw->AddCircleFilled(p,7*s,IM_COL32(20,29,40,255));draw->AddCircle(p,7*s,accent,20,2*s);}
      else {draw->AddRectFilled({p.x-4*s,p.y-4*s},{p.x+4*s,p.y+4*s},hover ? IM_COL32(255,255,255,255) : accent,1*s);}
      if (hover && !ImGui::GetIO().WantCaptureMouse) ImGui::SetMouseCursor(h.rotate ? ImGuiMouseCursor_Hand : ImGuiMouseCursor_ResizeAll);
    }
    draw->PopClipRect();
  }
  if (has_input && VisiblePoints(state).count==0 && !state.base_frame.points.empty() &&
      !state.loading_bag_source && state.roi_tool==ViewerState::RoiTool::Navigate &&
      !ImGui::IsPopupOpen(nullptr,ImGuiPopupFlags_AnyPopup) && view.w>300*s && view.h>180*s) {
    const float width=std::min(440*s,view.w-32*s);
    BeginPanel("Empty region",{view.x+(view.w-width)*.5f,view.y+(view.h-156*s)*.5f,width,156*s},false);
    const bool ground_only=state.ground_view==ViewerState::GroundView::Ground;
    const bool ground_outside_roi=ground_only && state.display_roi.enabled &&
      state.ProcessedFrame().points.size()>state.processed_obstacles;
    const bool cropped=state.display_roi.enabled && (state.DisplayedFrame().points.empty() || ground_outside_roi);
    if (cropped) {
      ImGui::TextUnformatted(ground_outside_roi ? "No ground points in the filtered view" :
        "No points in the filtered view");
      ImGui::TextWrapped("Adjust the display boxes or show the full cloud.");
      if (ImGui::Button("Show full cloud")) {state.display_roi.enabled=false;state.display_roi_pending=true;}
      TraceUi("display_roi_show_full");
    } else {
      const bool all_skipped=state.exclusion_removed_count==state.base_frame.points.size();
      ImGui::TextUnformatted(ground_only ?
        "No ground points to show" : "No obstacle points to show");
      ImGui::TextWrapped("%s",!ground_only && state.obstacle_height.enabled ?
        "Check the sensor mounting height and the obstacle height range in Ground." :
        all_skipped ? "The applied ROI skips all points during ground detection." :
        ground_only && state.algorithm_config.ground_removal.mode=="gseg3d" ?
        "In Ground, set Expected ground Z to the floor height after Align." :
        "Check ground settings or show both classes.");
      if (ImGui::Button("Show all points")) state.ground_view=ViewerState::GroundView::All;
    }
    ImGui::End();
  }
  BuildLiveWaitingPanel(state);
  BuildInputLoading(state);
  BuildBagTopicChoice(state,s);
  if(!state.review_window) BuildOpenData(studio,s);
  BuildAppSettings(studio,s);
  lidar_viewer::DrawAboutDialog(state.open_about);
  BuildDatasetReviewDialog(state);
  DrawStudioWorkspaces(state,studio);
  if (has_input && state.imu_level_enabled && !panorama) {
    const bool applied = state.imu_level_result.applied;
    const bool estimated = state.base_frame.imu &&
      state.base_frame.imu->source == lidar_viewer::ImuGravitySource::AccelGyro;
    draw->AddText({view.x + 14.f * s, view.y + 86.f * s},
      applied ? ImGui::ColorConvertFloat4ToU32(ui::SuccessColor()) : ImGui::ColorConvertFloat4ToU32(ui::WarningColor()),
      applied ? (estimated ? "IMU level: estimated" : "IMU level: active") : "IMU level: unavailable");
  }
  if (has_input && state.ground_removal_enabled && state.ground_removed_count>0 &&
      state.ground_view != ViewerState::GroundView::Obstacles) {
    const float x = view.x + 18 * s;
    const float y = view.y + view.h -
      (panorama && !state.camera.panorama.four_views && state.grid_settings.enabled ? 43 : 18) * s;
    const ImU32 ground_color = panorama ? lidar_viewer::rendering::kPanoramaGroundColor : IM_COL32(255, 75, 65, 255);
    draw->AddCircleFilled({x, y}, 4 * s, ground_color);
    draw->AddText({x + 12 * s, y - 8 * s}, muted, "Ground");
  }
  if (state.roi_tool==ViewerState::RoiTool::Draw) {
    draw->AddText({view.x+14*s,view.y+view.h-28*s},ImGui::ColorConvertFloat4ToU32(ui::InfoColor()),"Drag a new box  |  Esc cancels");
  }
  if (state.roi_gesture.active && !EditedRoi(state).boxes.empty()) {
    const auto & box=EditedRoi(state).boxes[SelectedRoi(state)];
    char label[160];std::snprintf(label,sizeof(label),"%.2f x %.2f x %.2f m  |  %s",box.size.x,box.size.y,box.size.z,
      state.roi_purpose==ViewerState::RoiPurpose::Ground ? "release to finish, then Apply" : "release to apply");
    draw->AddText({view.x+14*s,view.y+view.h-52*s},ImGui::ColorConvertFloat4ToU32(ui::WarningColor()),label);
  }
  {
    auto bounded = [&](float & value, float low, float high, float fallback) {
      if (!std::isfinite(value)) {value = fallback; state.ui_error = "A non-finite value was rejected.";}
      value = std::clamp(value, low, high);
    };
    bounded(state.calibration.yaw_deg, -180, 180, 0);
    bounded(state.calibration.pitch_deg, -180, 180, 0);
    bounded(state.calibration.roll_deg, -180, 180, 0);
    bounded(state.calibration.z_m, -5, 5, 0);
    auto & ground = state.algorithm_config.ground_removal;
    bounded(ground.gseg3d_cell_size_x_m, .1f, 5, 1);
    bounded(ground.gseg3d_cell_size_y_m, .1f, 5, 1);
    bounded(ground.gseg3d_cuda_cell_size_m, .1f, 5, .5f);
    bounded(ground.gseg3d_ground_inlier_threshold_m, .02f, 1, .2f);
    bounded(ground.gseg3d_ground_height_m,-5,5,0);
    bounded(ground.gseg3d_max_ground_height_deviation_m,.01f,1,.3f);
    bounded(ground.patchwork_distance_threshold_m,.02f,.5f,.18f);
    bounded(ground.patchwork_seed_threshold_m,.02f,.5f,.25f);
    bounded(ground.max_ground_angle_deg,1,45,15);
    bounded(ground.final_distance_threshold_m,.02f,.5f,.2f);
    bounded(ground.candidate_grid_cell_m, .1f, 5, .8f);
    bounded(state.camera.point_size, 1, 8, 2);
    bounded(state.grid_settings.spacing, .1f, 50, 2);
    bounded(state.grid_settings.thickness, 1, 6, 1);
    bounded(studio.ui_scale, .75f, 1.5f, 1);
    bounded(state.tracking_params.max_missed_s,.1f,2.f,.8f);
    state.tracking_params.confirmation_hits=std::clamp(state.tracking_params.confirmation_hits,1,10);
  }
  if (state.loading_bag_source) return;
  if (state.roi_pending) {RebuildRoiGeometry(state);state.roi_pending=false;}
  if(refresh_objects) state.clustering_average.Reset();
  refresh_objects|=std::exchange(state.display_roi_pending,false);
  const bool exclusions_changed=std::exchange(state.apply_exclusions_requested,false);
  if (exclusions_changed) {
    state.analysis_roi=state.roi;state.applying_exclusions=true;reprocess=true;
    SetTransientStatus(state,"Applying ground ROI...");
  }
  const bool scan_in_flight = state.geometry_index || state.geometry_live_sequence;
  const bool can_advance = state.is_playing && !state.file_groups.empty() &&
    (state.current_index < CurrentFileGroup(state).last_index || state.loop_playback);
  const bool apply_to_next_frame=(can_advance && CurrentFileGroup(state).first_index != CurrentFileGroup(state).last_index) ||
    (state.live_mode && !state.live_paused && state.live_stats.connected && state.live_stats.cloud_age_ms<200);
  if (reprocess || refresh_objects || refresh_detector) ++state.geometry_config;
  if (reprocess) {++state.geometry_ground_config;state.ground_average.Reset();state.ground_stage_ms.reset();}
  if (alignment_changed) {++state.geometry_input_config;state.object_average.Reset();state.clustering_average.Reset();}
  if (reprocess) ++state.ground_sequence;
  // In-flight scans pick up updated settings through the geometry revisions.
  // Reprocessing the displayed scan here would overwrite the requested scan.
  if (reprocess && !scan_in_flight && (!apply_to_next_frame || exclusions_changed)) {
    try {
      if (state.async_geometry) QueueGeometry(state,state.base_frame,{},{},alignment_changed || refresh_detector);
      else {
        const auto previous_exclusions=state.applied_exclusions;
        state.applied_exclusions=state.analysis_roi;
        try {ApplyCalibration(state,nullptr,std::nullopt,alignment_changed || refresh_detector);}
        catch (...) {state.applied_exclusions=previous_exclusions;throw;}
        if (state.applying_exclusions) {
          state.applying_exclusions=false;SetTransientStatus(state,"ROI applied to ground segmentation");
        }
      }
      state.ui_error.clear();
    }
    catch (const std::exception & error) {
      if (state.applying_exclusions) {
        state.analysis_roi=state.applied_exclusions;state.applying_exclusions=false;
      }
      state.is_playing=false;state.ui_error=error.what();
    }
  } else if (!reprocess && !scan_in_flight && !state.applying_exclusions && refresh_objects && !state.roi_gesture.active) {
    try {
      if (state.async_geometry) QueueGeometry(state,state.base_frame,{},{},false,true);
      else {
        ApplyRoiResult(state);
        std::cout<<"ROI applied: "<<state.roi.boxes.size()<<" boxes | "<<state.DisplayedFrame().points.size()<<" points | "
          <<state.roi_ms<<" ms | ground passes "<<state.ground_passes<<std::endl;
      }
      state.ui_error.clear();
    } catch (const std::exception & error) {state.roi_pending=false;state.ui_error=error.what();}
  }
  if (refresh_detector && !reprocess && !GeometryPending(state)) {
    try {
      if (!state.detector_input && state.async_geometry) QueueGeometry(state,state.base_frame,{},{},true,true);
      else RefreshDetectorInput(state);
    } catch (const std::exception & error) {state.ui_error=error.what();}
  }
}

void RenderRoiBoxes(ViewerState & state, const Mat4 & mvp)
{
  auto & renderer = state.roi_renderer;
  if (!EditedRoi(state).show_boxes || renderer.vertices.empty()) return;
  glUseProgram(state.grid.program);
  glUniformMatrix4fv(state.grid.mvp_loc, 1, GL_FALSE, mvp.m.data());
  glBindVertexArray(renderer.vao);
  if (renderer.dirty) {
    glBindBuffer(GL_ARRAY_BUFFER, renderer.vbo);
    glBufferData(GL_ARRAY_BUFFER, static_cast<GLsizeiptr>(renderer.vertices.size() * sizeof(Vec3)),
      renderer.vertices.data(), GL_DYNAMIC_DRAW);
    renderer.dirty = false;
  }
  glDepthMask(GL_FALSE);
  glEnable(GL_BLEND);
  glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
  glLineWidth(2.f);
  for (std::size_t i = 0; i < std::min(EditedRoi(state).boxes.size(), renderer.vertices.size() / 24); ++i) {
    if(!EditedRoi(state).boxes[i].enabled) continue;
    const auto & color=lidar_viewer::RoiBoxColor(EditedRoi(state).boxes[i]);
    glUniform4f(state.grid.color_loc,color.r,color.g,color.b,i==SelectedRoi(state) ? 1.f : .85f);
    glDrawArrays(GL_LINES, static_cast<GLint>(i * 24), 24);
  }
  glLineWidth(1.f);
  glDepthMask(GL_TRUE);
  glDisable(GL_BLEND);
  glBindVertexArray(0);
}

void RenderGrid(const ViewerState & state, const Mat4 & mvp)
{
  if (!state.grid_settings.enabled || state.grid.vertices.empty()) {
    return;
  }

  glUseProgram(state.grid.program);
  glUniformMatrix4fv(state.grid.mvp_loc, 1, GL_FALSE, mvp.m.data());
  const auto color=ui::GridColor();
  glUniform4fv(state.grid.color_loc,1,&color.x);
  glBindVertexArray(state.grid.vao);
  glEnable(GL_DEPTH_TEST);
  glDepthMask(GL_FALSE);
  glEnable(GL_BLEND);
  glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
  glLineWidth(state.grid_settings.thickness);
  glDrawArrays(GL_LINES, 0, static_cast<GLsizei>(state.grid.vertices.size()));
  glLineWidth(1.0f);
  glDisable(GL_BLEND);
  glDepthMask(GL_TRUE);
}

void UploadClusterBoxes(ViewerState & state)
{
  std::vector<Vec3> fills,lines;
  for (auto & batch:state.cluster_boxes.batches) {
    batch.fill_first=fills.size();batch.line_first=lines.size();
    fills.insert(fills.end(),batch.fill_vertices.begin(),batch.fill_vertices.end());
    lines.insert(lines.end(),batch.line_vertices.begin(),batch.line_vertices.end());
  }
  glBindBuffer(GL_ARRAY_BUFFER,state.cluster_boxes.fill_vbo);
  glBufferData(GL_ARRAY_BUFFER,static_cast<GLsizeiptr>(fills.size()*sizeof(Vec3)),fills.data(),GL_DYNAMIC_DRAW);
  glBindBuffer(GL_ARRAY_BUFFER,state.cluster_boxes.line_vbo);
  glBufferData(GL_ARRAY_BUFFER,static_cast<GLsizeiptr>(lines.size()*sizeof(Vec3)),lines.data(),GL_DYNAMIC_DRAW);
  state.cluster_boxes.dirty=false;
}

void RenderClusterBoxes(ViewerState & state,const Mat4 & mvp)
{
  if (state.ground_view==ViewerState::GroundView::Ground ||
      (!state.algorithm_config.clustering.enabled && !state.algorithm_config.detection.enabled) || state.cluster_boxes.batches.empty()) return;
  if (state.cluster_boxes.dirty) UploadClusterBoxes(state);
  glUseProgram(state.grid.program);glUniformMatrix4fv(state.grid.mvp_loc,1,GL_FALSE,mvp.m.data());
  glBindVertexArray(state.cluster_boxes.vao);glEnable(GL_DEPTH_TEST);glEnable(GL_BLEND);
  glBlendFunc(GL_SRC_ALPHA,GL_ONE_MINUS_SRC_ALPHA);
  for (const auto & batch:state.cluster_boxes.batches) {
    if (!batch.fill_vertices.empty()) {
      glDepthMask(GL_FALSE);glBindBuffer(GL_ARRAY_BUFFER,state.cluster_boxes.fill_vbo);
      glVertexAttribPointer(0,3,GL_FLOAT,GL_FALSE,sizeof(Vec3),reinterpret_cast<void *>(0));
      glUniform4f(state.grid.color_loc,batch.fill_color.r,batch.fill_color.g,batch.fill_color.b,batch.fill_color.a);
      glDrawArrays(GL_TRIANGLES,static_cast<GLint>(batch.fill_first),static_cast<GLsizei>(batch.fill_vertices.size()));
    }
    if (!batch.line_vertices.empty()) {
      glBindBuffer(GL_ARRAY_BUFFER,state.cluster_boxes.line_vbo);
      glVertexAttribPointer(0,3,GL_FLOAT,GL_FALSE,sizeof(Vec3),reinterpret_cast<void *>(0));
      glUniform4f(state.grid.color_loc,batch.line_color.r,batch.line_color.g,batch.line_color.b,batch.line_color.a);
      glLineWidth(2.f);glDrawArrays(GL_LINES,static_cast<GLint>(batch.line_first),static_cast<GLsizei>(batch.line_vertices.size()));
    }
  }
  glDepthMask(GL_TRUE);glLineWidth(1.f);glDisable(GL_BLEND);
}

void RenderDatasetBoxes(const ViewerState & state,const Mat4 & mvp)
{
  const auto labels=state.DisplayedFrame().annotations;if(!labels || !state.dataset_show_boxes) return;
  const auto & v=state.ui_layout.viewport;auto * draw=ImGui::GetBackgroundDrawList();
  draw->PushClipRect({v.x,v.y},{v.x+v.w,v.y+v.h},true);
  for(const auto & annotation:labels->boxes) {
    lidar_viewer::RoiBox box{annotation.class_name,true,annotation.center,annotation.size,annotation.yaw_deg};
    const auto corners=lidar_viewer::RoiCorners(box);std::array<std::optional<ImVec2>,8> screen;
    float top=v.y+v.h,left=v.x+v.w,right=v.x;
    for(std::size_t i=0;i<corners.size();++i) {
      const auto p=corners[i];const auto & m=mvp.m;const float w=m[3]*p.x+m[7]*p.y+m[11]*p.z+m[15];if(w<=0) continue;
      const float z=(m[2]*p.x+m[6]*p.y+m[10]*p.z+m[14])/w;if(z < -1 || z>1) continue;
      screen[i]=ImVec2{v.x+((m[0]*p.x+m[4]*p.y+m[8]*p.z+m[12])/w+1)*v.w*.5f,
        v.y+(1-(m[1]*p.x+m[5]*p.y+m[9]*p.z+m[13])/w)*v.h*.5f};
      top=std::min(top,screen[i]->y);left=std::min(left,screen[i]->x);right=std::max(right,screen[i]->x);
    }
    const ImU32 color=ImGui::ColorConvertFloat4ToU32(ui::InfoColor());
    for(unsigned i=0;i<8;++i) for(unsigned bit:{1u,2u,4u}) if(!(i&bit) && screen[i] && screen[i|bit]) draw->AddLine(*screen[i],*screen[i|bit],color,1.5f);
    if(left<=right) draw->AddText({std::max(v.x+4,(left+right-ImGui::CalcTextSize(box.name.c_str()).x)*.5f),std::max(v.y+4,top-20)},color,box.name.c_str());
  }
  draw->PopClipRect();
}

void DrawDetectionBadge(ImDrawList & draw, const ViewerState & state,
  const lidar_viewer::algorithms::Detection & detection, const lidar_viewer::ObjectTrack * track,
  const lidar_viewer::UiRect & canvas, const ImVec4 & bounds, std::vector<ImVec4> & labels)
{
  char text[160];
  const char * name = lidar_viewer::algorithms::DetectionClassName(detection.class_id);
  if (track) {
    const auto id = static_cast<unsigned long long>(track->id);
    if (track->predicted) std::snprintf(text,sizeof(text),"%s #%llu est.",name,id);
    else std::snprintf(text,sizeof(text),"%s #%llu %.2f%s",name,id,detection.confidence,
      track->low_confidence_update ? " weak" : track->confirmed ? "" : " new");
    if (state.tracking_params.show_speed && track->confirmed) {
      const auto length = std::strlen(text);
      std::snprintf(text+length,sizeof(text)-length," | %.1f m/s",std::hypot(track->velocity.x,track->velocity.y));
    }
  } else std::snprintf(text,sizeof(text),"%s %.2f",name,detection.confidence);
  const auto size = ImGui::CalcTextSize(text);
  const float scale = state.ui_layout.scale, pad_x = 7*scale, pad_y = 4*scale, gap = 6*scale;
  if (size.x+2*pad_x>canvas.w) return;
  const float above = bounds.y-size.y-pad_y-gap;
  const ImVec2 a{std::clamp((bounds.x+bounds.z-size.x)*.5f,canvas.x+pad_x,canvas.x+canvas.w-size.x-pad_x),
    above>=canvas.y+pad_y ? above : bounds.w+pad_y+gap};
  const ImVec4 rectangle{a.x-pad_x,a.y-pad_y,a.x+size.x+pad_x,a.y+size.y+pad_y};
  if (rectangle.x<canvas.x || rectangle.z>canvas.x+canvas.w ||
      rectangle.y<canvas.y || rectangle.w>canvas.y+canvas.h) return;
  if (std::any_of(labels.begin(),labels.end(),[&](const ImVec4 & other) {
      return rectangle.x<other.z+3 && rectangle.z>other.x-3 && rectangle.y<other.w+3 && rectangle.w>other.y-3;
    })) return;
  labels.push_back(rectangle);
  const auto color = DetectionClassColors(detection.class_id).second;
  const ImVec2 badge_min{rectangle.x,rectangle.y}, badge_max{rectangle.z,rectangle.w};
  const auto accent = ImGui::ColorConvertFloat4ToU32({color.r,color.g,color.b,1});
  draw.AddRectFilled(badge_min,badge_max,ImGui::ColorConvertFloat4ToU32(ui::DetectionLabelBackground()),3*scale);
  draw.AddRect(badge_min,badge_max,accent,3*scale,0,scale);
  draw.AddRectFilled({rectangle.x,rectangle.y+3*scale},{rectangle.x+3*scale,rectangle.w-3*scale},accent);
  draw.AddText(a,ImGui::ColorConvertFloat4ToU32(ui::DetectionLabelText()),text);
}

void DrawPanoramaDetections(ImDrawList & draw, const ViewerState & state)
{
  if (state.review_window || state.DisplayedFrame().annotations || state.detections.empty() ||
      !state.algorithm_config.detection.enabled || state.ground_view==ViewerState::GroundView::Ground) return;
  const auto & canvas = state.ui_layout.viewport;
  if (canvas.w<=0 || canvas.h<=0) return;
  const float scale = state.ui_layout.scale;
  const float yaw = PanoramaYaw(state);
  const auto & panorama = state.camera.panorama;
  const auto & sectors = lidar_viewer::kPanoramaSectors;
  const auto pane_count = panorama.four_views ? sectors.size() : 1;
  std::array<lidar_viewer::UiRect, 4> panes;
  std::array<lidar_viewer::PanoramaView, 4> projections;
  std::array<std::vector<ImVec4>, 4> labels;
  for (std::size_t i = 0; i < pane_count; ++i) {
    auto view = panorama;
    panes[i] = canvas;
    if (panorama.four_views) {
      view.center_deg = sectors[i].bearing_deg;
      view.horizontal_fov = lidar_viewer::kPanoramaSectorFovDeg;
      panes[i] = PanoramaPaneRect(canvas,sectors[i]);
    }
    projections[i] = lidar_viewer::PanoramaSensorView(view,yaw);
  }
  for (std::size_t index=0;index<state.detections.size();++index) {
    const auto & detection = state.detections[index];
    const auto * track = index<state.visible_tracks.size() && state.visible_tracks[index].id ?
      &state.visible_tracks[index] : nullptr;
    auto corners = ObjectBoxCorners(detection.bounds,detection.oriented_bounds);
    const auto center = (corners.front()+corners.back())*.5f;
    // Measure in sensor coordinates once and project into the yaw-aligned panes.
    for (auto & corner:corners) corner=state.roi_frame.InverseTransform(corner);
    const auto angles = lidar_viewer::MeasurePanoramaBox(corners,state.roi_frame.InverseTransform(center));
    if (!angles) continue;
    auto color = DetectionClassColors(detection.class_id).second;
    if (track && track->predicted) color.a *= .75f;
    const auto accent = ImGui::ColorConvertFloat4ToU32({color.r,color.g,color.b,color.a});
    for (std::size_t pane_index = 0; pane_index < pane_count; ++pane_index) {
      const auto projection = lidar_viewer::ProjectPanoramaBox(projections[pane_index],*angles);
      if (!projection.count) continue;
      const auto & pane = panes[pane_index];
      const auto screen = [&pane](float x, float y) {
        return ImVec2{pane.x+x*pane.w,pane.y+y*pane.h};
      };
      draw.PushClipRect(screen(0,0),screen(1,1),true);
      float widest = 0;
      ImVec4 label_bounds{};
      for (std::size_t i=0;i<projection.count;++i) {
        const auto & rect = projection.rects[i];
        const auto a = screen(rect.left,rect.top), b = screen(rect.right,rect.bottom);
        draw.AddRect(a,b,IM_COL32(0,0,0,150),0,0,3*scale);
        draw.AddRect(a,b,accent,0,0,1.5f*scale);
        const auto visible_min = screen(std::max(0.f,rect.left),std::max(0.f,rect.top));
        const auto visible_max = screen(std::min(1.f,rect.right),std::min(1.f,rect.bottom));
        if (visible_max.x-visible_min.x>widest) {
          widest = visible_max.x-visible_min.x;
          label_bounds = {visible_min.x,visible_min.y,visible_max.x,visible_max.y};
        }
      }
      if (widest>0) DrawDetectionBadge(draw,state,detection,track,pane,label_bounds,labels[pane_index]);
      draw.PopClipRect();
    }
  }
}

std::optional<ImVec4> VisibleDetectionBounds(const lidar_viewer::algorithms::Detection & detection,
  const Mat4 & mvp, const lidar_viewer::UiRect & canvas)
{
  using ClipPoint = std::array<double,4>;
  constexpr unsigned plane_count=6;
  const auto distance=[](const ClipPoint & point, unsigned plane) {
    return point[3]+(plane%2==0 ? point[plane/2] : -point[plane/2]);
  };
  const auto corners=ObjectBoxCorners(detection.bounds,detection.oriented_bounds);
  std::array<ClipPoint,8> clip;
  std::array<unsigned,8> outside{};
  unsigned outside_every_corner=(1u<<plane_count)-1;
  unsigned outside_any_corner=0;
  for (std::size_t i=0;i<corners.size();++i) {
    const auto & m=mvp.m;
    const double x=corners[i].x,y=corners[i].y,z=corners[i].z;
    for (std::size_t row=0;row<4;++row) {
      clip[i][row]=m[row]*x+m[row+4]*y+m[row+8]*z+m[row+12];
      if (!std::isfinite(clip[i][row])) return std::nullopt;
    }
    for (unsigned plane=0;plane<plane_count;++plane)
      if (distance(clip[i],plane)<0) outside[i]|=1u<<plane;
    outside_every_corner&=outside[i];
    outside_any_corner|=outside[i];
  }
  if (outside_every_corner) return std::nullopt;

  ImVec4 bounds{canvas.x+canvas.w,canvas.y+canvas.h,canvas.x,canvas.y};
  const auto include=[&](const ClipPoint & a, const ClipPoint & b, double t) {
    const double w=a[3]+t*(b[3]-a[3]);
    if (w<=1e-5) return;
    const auto x=static_cast<float>(std::clamp((a[0]+t*(b[0]-a[0]))/w,-1.,1.));
    const auto y=static_cast<float>(std::clamp((a[1]+t*(b[1]-a[1]))/w,-1.,1.));
    const float px=canvas.x+(x+1)*.5f*canvas.w,py=canvas.y+(1-y)*.5f*canvas.h;
    bounds.x=std::min(bounds.x,px);bounds.z=std::max(bounds.z,px);
    bounds.y=std::min(bounds.y,py);bounds.w=std::max(bounds.w,py);
  };
  for (std::size_t i=0;i<clip.size();++i)
    if (!outside[i]) include(clip[i],clip[i],0);

  // Project only the visible part of each box edge. This also finds edges
  // that cross the view when neither endpoint is on-screen.
  if (outside_any_corner) {
    for (unsigned i=0;i<clip.size();++i) for (unsigned axis:{1u,2u,4u}) {
      if (i&axis) continue;
      const unsigned j=i|axis;
      const unsigned planes=outside[i]|outside[j];
      if (!planes || (outside[i]&outside[j])) continue;
      double begin=0,end=1;
      for (unsigned plane=0;plane<plane_count;++plane) {
        const unsigned bit=1u<<plane;
        if (!(planes&bit)) continue;
        const double a=distance(clip[i],plane),b=distance(clip[j],plane);
        const double t=a/(a-b);
        if (outside[i]&bit) begin=std::max(begin,t);
        else end=std::min(end,t);
      }
      if (begin>end) continue;
      if (outside[i]) include(clip[i],clip[j],begin);
      if (outside[j]) include(clip[i],clip[j],end);
    }
  }
  if (bounds.x>=bounds.z || bounds.y>=bounds.w) return std::nullopt;
  return bounds;
}

void RenderDetectionLabels(const ViewerState & state,const Mat4 & mvp)
{
  if (!state.algorithm_config.detection.enabled || state.ground_view==ViewerState::GroundView::Ground) return;
  const auto & canvas=state.ui_layout.viewport;
  if (canvas.w<=0 || canvas.h<=0) return;
  // Scene labels belong below dialogs and panels, even when their 3D anchor
  // projects behind an open About/settings window.
  auto * draw=ImGui::GetBackgroundDrawList();
  draw->PushClipRect({canvas.x,canvas.y},{canvas.x+canvas.w,canvas.y+canvas.h},true);
  std::vector<ImVec4> labels;
  for (std::size_t index=0;index<state.detections.size();++index) {
    const auto & detection=state.detections[index];
    const auto * track=index<state.visible_tracks.size() && state.visible_tracks[index].id ? &state.visible_tracks[index] : nullptr;
    if (track && state.tracking_params.show_trails && track->trail.size()>1) {
      std::optional<ImVec2> previous;
      for (const auto & point:track->trail) {
        const auto & matrix=mvp.m;
        const float w=matrix[3]*point.x+matrix[7]*point.y+matrix[11]*point.z+matrix[15];
        const float depth=(matrix[2]*point.x+matrix[6]*point.y+matrix[10]*point.z+matrix[14])/std::max(w,1e-8f);
        if (w<=1e-5f || depth < -1 || depth>1) {previous.reset();continue;}
        const ImVec2 p{canvas.x+((matrix[0]*point.x+matrix[4]*point.y+matrix[8]*point.z+matrix[12])/w+1)*.5f*canvas.w,
          canvas.y+(1-(matrix[1]*point.x+matrix[5]*point.y+matrix[9]*point.z+matrix[13])/w)*.5f*canvas.h};
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || std::abs(p.x)>1e6f || std::abs(p.y)>1e6f) {previous.reset();continue;}
        if (previous) {const auto color=DetectionClassColors(detection.class_id).second;
          draw->AddLine(*previous,p,ImGui::ColorConvertFloat4ToU32({color.r,color.g,color.b,.65f}),1.5f);}
        previous=p;
      }
    }
    if (const auto bounds=VisibleDetectionBounds(detection,mvp,canvas))
      DrawDetectionBadge(*draw,state,detection,track,canvas,*bounds,labels);
  }
  draw->PopClipRect();
}

void RenderAxes(ViewerState & state, const Mat4 & mvp)
{
  const float length=std::max(8.f,std::min(state.DisplayedFrame().radius*.45f,30.f));
  glUseProgram(state.grid.program);
  glUniformMatrix4fv(state.grid.mvp_loc,1,GL_FALSE,mvp.m.data());
  glBindVertexArray(state.axes_vao);
  if (length!=state.axes_length) {
    const std::array<Vec3,6> vertices{{{0,0,0},{length,0,0},{0,0,0},{0,length,0},{0,0,0},{0,0,length}}};
    glBindBuffer(GL_ARRAY_BUFFER,state.axes_vbo);
    glBufferData(GL_ARRAY_BUFFER,sizeof(vertices),vertices.data(),GL_STATIC_DRAW);
    state.axes_length=length;
  }
  glEnable(GL_DEPTH_TEST);glDepthMask(GL_TRUE);glDisable(GL_BLEND);glLineWidth(3.f);
  const std::array<Color,3> colors{{{.94f,.29f,.26f,1},{.21f,.82f,.46f,1},{.3f,.62f,.98f,1}}};
  for (std::size_t i=0;i<colors.size();++i) {
    const auto c=colors[i];glUniform4f(state.grid.color_loc,c.r,c.g,c.b,c.a);
    glDrawArrays(GL_LINES,static_cast<GLint>(i*2),2);
  }
  glLineWidth(1.f);glBindVertexArray(0);
}

}  // namespace

namespace {
std::unique_ptr<ViewerState> CreatePointReview(ViewerState & studio)
{
  auto review=std::make_unique<ViewerState>();auto & r=*review;
  r.review_window=true;r.studio_parent=&studio;r.dataset_profile="dataset";
  LoadSettings(r);if(!r.camera.has_saved_view) {r.camera.yaw=-.8f;r.camera.pitch=.55f;}
  r.algorithm_config.detection.enabled=false;r.algorithm_config.clustering.enabled=false;
  r.ground_removal_enabled=false;r.imu_level_enabled=false;r.dataset_tab_requested=true;r.async_geometry=true;
  r.font_raster_scale=studio.font_raster_scale;
  r.grid.program=studio.grid.program;r.grid.mvp_loc=studio.grid.mvp_loc;r.grid.color_loc=studio.grid.color_loc;
  glGenVertexArrays(1,&r.vao);glGenBuffers(1,&r.vbo);glGenBuffers(1,&r.label_vbo);
  glBindVertexArray(r.vao);glBindBuffer(GL_ARRAY_BUFFER,r.vbo);
  glEnableVertexAttribArray(0);glVertexAttribPointer(0,3,GL_FLOAT,GL_FALSE,sizeof(KittiPoint),nullptr);
  glEnableVertexAttribArray(1);glVertexAttribPointer(1,1,GL_FLOAT,GL_FALSE,sizeof(KittiPoint),reinterpret_cast<void *>(offsetof(KittiPoint,intensity)));
  glGenVertexArrays(1,&r.grid.vao);glGenBuffers(1,&r.grid.vbo);glBindVertexArray(r.grid.vao);glBindBuffer(GL_ARRAY_BUFFER,r.grid.vbo);
  glEnableVertexAttribArray(0);glVertexAttribPointer(0,3,GL_FLOAT,GL_FALSE,sizeof(Vec3),nullptr);
  glGenVertexArrays(1,&r.axes_vao);glGenBuffers(1,&r.axes_vbo);glBindVertexArray(r.axes_vao);glBindBuffer(GL_ARRAY_BUFFER,r.axes_vbo);
  glEnableVertexAttribArray(0);glVertexAttribPointer(0,3,GL_FLOAT,GL_FALSE,sizeof(Vec3),nullptr);
  RebuildGrid(r);return review;
}
void DestroyPointReview(ViewerState & r)
{
  if(r.input_load) r.input_load->Cancel();
  glDeleteBuffers(1,&r.vbo);glDeleteBuffers(1,&r.label_vbo);glDeleteVertexArrays(1,&r.vao);
  glDeleteBuffers(1,&r.grid.vbo);glDeleteVertexArrays(1,&r.grid.vao);
  glDeleteBuffers(1,&r.axes_vbo);glDeleteVertexArrays(1,&r.axes_vao);
}
void TickBackgroundInput(ViewerState & input,GLFWwindow * window, bool advance_playback)
{
  CompleteBagPicker(input,window);CompleteDatasetPicker(input,window);CompleteInputFolder(input);
  CompleteBagLoad(input);UpdateRoiExport(input);
  if(!input.review_window) UpdateSourceDurations(input);
  const auto before=input.current_index;
  const bool geometry=CompleteGeometry(input);CompleteFrameRequest(input);UpdateDatasetEdits(input);
  if(before!=input.current_index && std::getenv("LIDAR_VIEWER_CAMERA_TRACE"))
    std::cout<<"Background frame "<<input.review_window<<' '<<input.current_index<<std::endl;
  const bool detector=UpdateDetector(input);
  if(!geometry && !detector) UpdateLiveFrame(input);
  if (advance_playback && AdvancePlayback(input, detector)) ++input.playback_measurement_advances;
}
} // namespace

int RunViewer(int argc, char ** argv)
{
  try {
    fs::path input_path = lidar_viewer::ProjectResourcePath(kDefaultInputPath);
    std::string bag_topic;
    std::string imu_topic;
    bool input_selected = false;
    bool inspect = false;
    bool detect_objects = false;
    bool autoplay = false;
    bool imu_level = false;
    bool start_2d = false;
    bool start_panorama=false;
    bool start_live = false;
    bool ros_live = false;
    LidarModel lidar_model = LidarModel::Auto;
    int udp_port = 0, auxiliary_port = 0;
    std::string lidar_ip, multicast_ip, calibration_path;
    bool point_review=false;
    fs::path record_folder = lidar_viewer::ProjectResourcePath("recordings");
#ifdef LIDAR_VIEWER_USER_SETTINGS
    record_folder=lidar_viewer::UserHome()/"Documents/LiDARViewer/recordings";
#endif
    std::optional<float> sensor_height;
    for (int i = 1; i < argc; ++i) {
      const std::string arg = argv[i];
      if(arg=="--version") {
        std::cout<<"LiDAR Studio "<<lidar_viewer::app_info::Version<<" | "<<lidar_viewer::app_info::Revision
          <<" | "<<lidar_viewer::app_info::Platform<<'\n';return 0;
      } else if (arg == "--help" || arg == "-h") {
        std::cout << "Usage: lidar_studio [INPUT | --live | --ros-live] [OPTIONS]\n"
                  << "INPUT: BIN, NPY, PCD, LiDAR PCAP, dataset folder or ROS 2 bag.\n"
                  << "Without INPUT, show an empty viewer. Use Open to select a file or add a recordings folder.\n"
                  << "Ctrl+O opens the file chooser.\n"
                  << "--point-review: open the point cloud and label review workspace.\n"
                  << "--live: connect directly to a LiDAR over Ethernet. Record saves a PCAP.\n"
                  << "--lidar-model: auto, xt32, xt16, xt32m2x, at128, vlp16, puck-hi-res, hdl32e, vlp32c, mid360, ouster-os, rs-m1, rs-m2, rs-m3.\n"
                  << "--udp-port: override the selected model's receive port.\n"
                  << "--aux-udp-port: override the port used to record auxiliary sensor UDP packets.\n"
                  << "--lidar-ip / --multicast-ip: filter the sender or join its IPv4 multicast group.\n"
                  << "--lidar-calibration FILE: supply a manufacturer's calibration file.\n"
                  << "--ros-live: optionally subscribe to ROS 2 LiDAR and IMU topics.\n"
                  << "--topic: select a ROS 2 LiDAR topic. Playback prefers /b2/points, then a sole PointCloud2 or Livox CustomMsg topic.\n"
                  << "         ROS 2 live input defaults to /b2/points.\n"
                  << "--record-folder: parent folder for recordings started explicitly with Record.\n"
                  << "--sensor-height: explicit display Z translation (0..5 m); no automatic bag leveling.\n"
                  << "--imu-level: gravity-align roll/pitch using recorded IMU and a known mount rotation.\n"
                  << "--imu-topic: select an IMU topic; otherwise choose one from recorded topics.\n"
                  << "--2d: open top view; right-drag or Q/E rotates, left-drag pans.\n"
                  << "--panorama: open the LiDAR range view with a 4 views option in the toolbar.\n"
                  << "--detect: enable the detection model selected in the profile.\n"
                  << "--inspect: index and load the first frame without opening a window.\n"
                  << "ROS 2 bag backend: " << (RosbagInputAvailable() ? "enabled" : "not built") << '\n';
        return 0;
      } else if (arg == "--topic" || arg == "--sensor-height" || arg == "--imu-topic" || arg == "--record-folder" ||
                 arg == "--lidar-model" || arg == "--udp-port" || arg == "--aux-udp-port" || arg == "--lidar-ip" ||
                 arg == "--multicast-ip" || arg == "--lidar-calibration") {
        if (++i >= argc) {
          throw std::runtime_error("Missing value for " + arg);
        }
        if (arg == "--record-folder") {
          record_folder=argv[i];
          if (record_folder.empty()) throw std::runtime_error("Recording folder must not be empty");
        } else if (arg == "--imu-topic") {
          ros_live = true;
          imu_topic = argv[i];
          if (imu_topic.empty()) throw std::runtime_error("IMU topic must not be empty");
        } else if (arg == "--topic") {
          ros_live = true;
          bag_topic = argv[i];
          if (bag_topic.empty()) {
            throw std::runtime_error("Bag topic must not be empty");
          }
        } else if (arg == "--lidar-model") {
          const std::string key = argv[i];
          const auto selected = std::find_if(std::begin(kDirectModels),std::end(kDirectModels),
            [&](const auto & preset) {return key == preset.second;});
          if (selected == std::end(kDirectModels)) throw std::runtime_error("Unknown LiDAR model: " + key);
          lidar_model = selected->first;
        } else if (arg == "--udp-port" || arg == "--aux-udp-port") {
          const auto port = lidar_viewer::settings::ParseStrictInt(argv[i]);
          if (port < 1 || port > 65535) throw std::runtime_error("UDP port must be in 1..65535");
          (arg == "--udp-port" ? udp_port : auxiliary_port) = port;
        } else if (arg == "--lidar-ip") {
          lidar_ip = argv[i];
        } else if (arg == "--multicast-ip") {
          multicast_ip = argv[i];
        } else if (arg == "--lidar-calibration") {
          calibration_path = argv[i];
        } else {
          std::size_t consumed = 0;
          const std::string value = argv[i];
          const float height = std::stof(value, &consumed);
          if (consumed != value.size() || !std::isfinite(height) || height < 0 || height > 5) {
            throw std::runtime_error("Sensor height must be a finite value in 0..5 metres");
          }
          sensor_height = height;
        }
      } else if (arg == "--point-review") {
        point_review=true;
      } else if (arg == "--inspect") {
        inspect = true;
      } else if (arg == "--detect") {
        detect_objects=true;
      } else if (arg == "--play") {
        autoplay = true;
      } else if (arg == "--imu-level") {
        imu_level = true;
      } else if (arg == "--2d") {
        start_2d = true;
      } else if(arg=="--panorama") {
        start_panorama=true;
      } else if (arg == "--live") {
        start_live = true;
      } else if (arg == "--ros-live") {
        start_live = ros_live = true;
      } else if (!arg.empty() && arg.front() == '-') {
        throw std::runtime_error("Unknown option: " + arg);
      } else if (input_selected) {
        throw std::runtime_error("Only one input path is supported");
      } else {
        input_path = arg;
        input_selected = true;
      }
    }

    if (start_live && (input_selected || inspect)) throw std::runtime_error("Use --live without INPUT or --inspect");
    if(point_review && start_live) throw std::runtime_error("Point review does not accept live input");
    if (start_live && ros_live && !lidar_viewer::LiveSession::Available())
      throw std::runtime_error("This build has direct Ethernet input. The optional ROS 2 backend is unavailable.");
    ViewerState state;
    state.review_window=point_review;state.open_dataset_review=point_review && !input_selected && !inspect;
    state.dataset_tab_requested=point_review;
    if (point_review) state.page=StudioPage::Samples;
    const auto copy_text = [](const std::string & value, auto & buffer) {
      if (value.size() >= buffer.size()) throw std::runtime_error("Live setting is too long");
      std::copy(value.begin(), value.end(), buffer.begin());
    };
    copy_text(bag_topic.empty() ? "/b2/points" : bag_topic, state.live_points_topic);
    copy_text(imu_topic.empty() ? "/vn100/imu/data_ned" : imu_topic, state.live_imu_topic);
    copy_text(record_folder.u8string(), state.live_record_folder);
    copy_text(lidar_ip, state.live_sensor_ipv4);
    copy_text(multicast_ip, state.live_multicast_ipv4);
    copy_text(calibration_path, state.live_calibration);
    state.live_select_ros = ros_live && lidar_viewer::LiveSession::Available();
    state.live_sensor_model = lidar_model;
    state.live_udp_port = udp_port;
    state.live_auxiliary_port = auxiliary_port;
    state.bag_topic = bag_topic;
    state.bag_imu_topic = imu_topic;
    state.imu_level_cli_override = imu_level;
    state.detector_cli_override=detect_objects;
    state.bag_sensor_height_override = sensor_height;
    try {
      state.data_folders_config = DataFoldersConfigPath();
      state.hidden_sources_config=lidar_viewer::UserConfigurationDirectory()/"hidden_recordings.cfg";
      if(!point_review) {
      state.hidden_sources=LoadHiddenBagSources(state.hidden_sources_config);
      state.data_folders = LoadBagFolders(state.data_folders_config);
      for (const auto & folder : state.data_folders)
        state.bag_sources = FilterBagSources(MergeBagSources(std::move(state.bag_sources), DiscoverBagSources(folder)),state.hidden_sources);
      }
    } catch (const std::exception & error) {
      state.ui_error = std::string("Saved data folders could not be loaded: ") + error.what();
    }
    const bool load_initial_input = input_selected || inspect;
    if (input_selected && !point_review) {
      const auto supplied = DiscoverBagSources(input_path);
      if (!supplied.empty()) {
        input_path = supplied.front().path;
        UnhideBagSource(state,input_path);
        state.bag_sources = MergeBagSources(std::move(state.bag_sources), supplied);
      }
    } else if (inspect && !state.bag_sources.empty()) {
      input_path = state.bag_sources.front().path;
    }
    const bool indexed_capture = load_initial_input && (IsRos2BagInput(input_path) || IsPcapCapture(input_path));
    if (indexed_capture) {
      const auto canonical = fs::canonical(input_path);
      for (std::size_t i = 0; i < state.bag_sources.size(); ++i)
        if (state.bag_sources[i].path == canonical) state.current_bag_source = i;
    }
    state.dataset_profile = point_review ? "dataset" : !state.frames.empty() && state.frames.front().dataset_sample ? "dataset" :
      load_initial_input ? DetectDatasetProfile(input_path) : "rosbag";
    state.algorithm_config = lidar_viewer::LoadPipelineConfig(AlgorithmsConfigPath());
    LoadSettings(state);
    LoadAppSettings(state);
    if (detect_objects) state.algorithm_config.detection.enabled=true;
    if (imu_level) state.imu_level_enabled = true;
    if (start_2d) SetProjectionMode(state, CameraState::ProjectionMode::View2D);
    if(start_panorama) SetProjectionMode(state,CameraState::ProjectionMode::Panorama);
    if (sensor_height) {
      state.calibration.z_m = *sensor_height;
    }
    const bool async_initial_bag=indexed_capture && !point_review && !inspect;
    if (inspect && !input_selected && !state.bag_sources.empty()) {
      // A disconnected or damaged recording must not hide other registered bags.
      for (std::size_t i = 0; i < state.bag_sources.size(); ++i) {
        try {
          auto frames = ResolveViewerInput(state.bag_sources[i].path,bag_topic,imu_topic);
          if (frames.empty()) continue;
          auto first = LoadFrame(frames.front());
          state.frames = std::move(frames);
          StoreFrameInCache(state, 0, std::move(first));
          input_path = state.bag_sources[i].path;
          state.current_bag_source = i;
          break;
        } catch (const std::exception & error) {
          std::cerr << "Skipping unavailable bag " << state.bag_sources[i].path << ": " << error.what() << '\n';
        }
      }
      if (state.frames.empty()) throw std::runtime_error("No registered bag can be opened. Run with a different bag or collection folder.");
    } else if (load_initial_input && !async_initial_bag) {
      state.frames = point_review ? lidar_viewer::ResolveDatasetFrames(input_path,nullptr,true) : ResolveViewerInput(input_path,bag_topic,imu_topic);
      state.dataset_tab_requested=!state.frames.empty() && state.frames.front().dataset_sample!=nullptr;
    }
    state.input_fps_estimate = EstimateInputFps(state);
    SyncPlaybackFpsToInput(state);
    BuildFileGroups(state);
    if (!state.frames.empty()) {
      LoadFrameByIndex(state, 0, !inspect);
      if (state.current_bag_source) state.loaded_source_path = state.bag_sources[*state.current_bag_source].path;
    }
    state.last_frame_advance_time = 0.0;
    state.is_playing = autoplay && !state.frames.empty();
    if (state.frames.empty() && !async_initial_bag) {
      std::cout << "No bag loaded. Use Open to select a recording." << std::endl;
    } else if (!state.frames.empty()) {
      std::cout << "Input: " << input_path << " | " << state.frames.size()
                << " frames | first frame " << state.base_frame.points.size()
                << " points | profile " << state.dataset_profile;
      if (state.input_fps_estimate) {
        std::cout << " | recorded median " << *state.input_fps_estimate << " Hz";
      }
      std::cout << std::endl;
    }
    if (!state.bag_sources.empty()) {
      std::cout << "Bag list: " << state.bag_sources.size() << " recordings" << std::endl;
      for (const auto & source : state.bag_sources) std::cout << "  " << BagLabel(state,source) << '\n';
    }
    if (inspect) {
      std::cout << "ROI: " << (state.roi.enabled ? "on" : "off") << " | " << state.roi.boxes.size()
                << " boxes | retained " << state.DisplayedFrame().points.size() << " / " << state.base_frame.points.size() << " points\n";
      std::cout << "Display ROI: " << (state.display_roi.enabled ? "on" : "off") << " | "
                << state.display_roi.boxes.size() << " boxes | retained " << state.DisplayedFrame().points.size()
                << " / " << state.ProcessedFrame().points.size() << " points\n";
      std::cout << "Display: " << GroundViewKey(state.ground_view) << " | visible " << VisiblePoints(state).count
                << " | ground " << state.ground_removed_count << " | obstacles "
                << state.visible_obstacles
                << " | ground passes " << state.ground_passes << '\n';
      std::cout << "Ground ROI: skipped " << state.exclusion_removed_count << " | input "
                << state.base_frame.points.size()-state.exclusion_removed_count << " | detector input "
                << (state.detector_input ? state.detector_input->size() : 0) << " points\n";
      if (state.terraseg) std::cout<<"TerraSeg: "<<state.terraseg->Status().message<<'\n';
      if (state.imu_level_enabled) {
        std::cout << "IMU leveling: " << state.imu_level_result.status << '\n';
        std::cout << "IMU correction: roll "<<state.imu_level_result.roll_deg<<" pitch "<<state.imu_level_result.pitch_deg
          <<" | automatic axes "<<state.imu_level_result.axes_corrected<<'\n';
        if (state.base_frame.imu && !state.base_frame.imu->topic.empty()) {
          const auto & imu = *state.base_frame.imu;
          std::cout << "IMU match clock: " << (imu.acquisition_clock ? "sensor timestamps" : "receipt time");
          if (imu.up) std::cout << " | nearest sample offset " << imu.skew_ms << " ms";
          else std::cout << " | no usable match";
          std::cout << '\n';
        }
      }
      if (detect_objects && state.detector_input && !state.detector_input->empty()) {
        const double deadline=DetectorClock()+90;
        while (state.detector_completed!=state.detector_revision) {
          UpdateDetector(state);
          const auto status=state.detector ? state.detector->Status() : lidar_viewer::DetectorStatus{};
          if (!status.configured || status.failed) throw std::runtime_error(status.message);
          if (DetectorClock()>deadline) throw std::runtime_error("Detector timed out");
          std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
        if (!state.detector_error.empty()) throw std::runtime_error(state.detector_error);
        std::cout<<"Detector: "<<state.algorithm_config.detection.model<<" | "<<state.detector->Status().provider<<" | "<<state.detector_latency_ms<<" ms | "<<state.detections.size()<<" boxes\n";
        for (const auto & detection:state.detections) {
          const auto & b=detection.oriented_bounds;
          std::cout<<"  "<<lidar_viewer::algorithms::DetectionClassName(detection.class_id)<<" score "<<detection.confidence<<
            " center "<<b.center.x<<' '<<b.center.y<<' '<<b.center.z<<" yaw "<<std::atan2(b.axis_x.y,b.axis_x.x)<<'\n';
        }
      }
      if (detect_objects && (!state.detector_input || state.detector_input->empty())) std::cout<<"Detector: no valid LiDAR returns | 0 boxes\n";
      return 0;
    }

    if (!glfwInit()) {
      throw std::runtime_error("Failed to initialize GLFW");
    }

    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);
    glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
#ifdef __APPLE__
    glfwWindowHint(GLFW_OPENGL_FORWARD_COMPAT, GLFW_TRUE);
#endif

#if defined(GLFW_X11_CLASS_NAME) && !defined(_WIN32) && !defined(__APPLE__)
    glfwWindowHintString(GLFW_X11_CLASS_NAME,"lidar-viewer");
    glfwWindowHintString(GLFW_X11_INSTANCE_NAME,"lidar-viewer");
#endif
#if defined(GLFW_WAYLAND_APP_ID) && !defined(_WIN32) && !defined(__APPLE__)
    glfwWindowHintString(GLFW_WAYLAND_APP_ID,"lidar-viewer");
#endif
    GLFWwindow * window = glfwCreateWindow(kWindowWidth, kWindowHeight, "LiDAR Studio", nullptr, nullptr);
    if (!window) {
      glfwTerminate();
      throw std::runtime_error("Failed to create GLFW window");
    }

#ifndef __APPLE__
    // Native macOS icons come from the application bundle's ICNS resource.
    // GLFW copies these pixels, so local arrays can be released immediately.
    auto icon32=lidar_viewer::app_icon::Decode<32*32>(lidar_viewer::app_icon::rgba32);
    auto icon128=lidar_viewer::app_icon::Decode<128*128>(lidar_viewer::app_icon::rgba128);
    GLFWimage icons[]={{32,32,icon32.data()},{128,128,icon128.data()}};
    glfwSetWindowIcon(window,2,icons);
#endif
    glfwMakeContextCurrent(window);
    glfwSwapInterval(1);
    glfwSetWindowSizeLimits(window, 800, 600, GLFW_DONT_CARE, GLFW_DONT_CARE);

    glewExperimental = GL_TRUE;
    if (glewInit() != GLEW_OK) {
      glfwDestroyWindow(window);
      glfwTerminate();
      throw std::runtime_error("Failed to initialize GLEW");
    }

    glfwSetWindowUserPointer(window, &state);
    glfwSetMouseButtonCallback(window, MouseButtonCallback);
    glfwSetCursorPosCallback(window, CursorCallback);
    glfwSetScrollCallback(window, ScrollCallback);
    glfwSetKeyCallback(window, KeyCallback);
    glfwSetDropCallback(window,DropCallback);
    ConfigureInterface(window, state);
    glfwGetCursorPos(window,&state.camera.last_x,&state.camera.last_y);
    const ImGuiStyle base_ui_style = ImGui::GetStyle();

    glGenVertexArrays(1, &state.vao);
    glGenBuffers(1, &state.vbo);glGenBuffers(1,&state.label_vbo);

    glBindVertexArray(state.vao);
    glBindBuffer(GL_ARRAY_BUFFER, state.vbo);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(KittiPoint), reinterpret_cast<void *>(0));
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(1, 1, GL_FLOAT, GL_FALSE, sizeof(KittiPoint), reinterpret_cast<void *>(offsetof(KittiPoint, intensity)));


    state.grid.program = lidar_viewer::rendering::CreateGridProgram();
    state.grid.mvp_loc = glGetUniformLocation(state.grid.program, "u_mvp");
    state.grid.color_loc = glGetUniformLocation(state.grid.program, "u_color");
    glGenVertexArrays(1, &state.grid.vao);
    glGenBuffers(1, &state.grid.vbo);
    glBindVertexArray(state.grid.vao);
    glBindBuffer(GL_ARRAY_BUFFER, state.grid.vbo);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(Vec3), reinterpret_cast<void *>(0));

    glGenVertexArrays(1, &state.cluster_boxes.vao);
    glGenBuffers(1, &state.cluster_boxes.fill_vbo);
    glGenBuffers(1, &state.cluster_boxes.line_vbo);
    glBindVertexArray(state.cluster_boxes.vao);
    glBindBuffer(GL_ARRAY_BUFFER, state.cluster_boxes.fill_vbo);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(Vec3), reinterpret_cast<void *>(0));

    glGenVertexArrays(1, &state.roi_renderer.vao);
    glGenBuffers(1, &state.roi_renderer.vbo);
    glBindVertexArray(state.roi_renderer.vao);
    glBindBuffer(GL_ARRAY_BUFFER, state.roi_renderer.vbo);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(Vec3), reinterpret_cast<void *>(0));

    glGenVertexArrays(1,&state.axes_vao);glGenBuffers(1,&state.axes_vbo);
    glBindVertexArray(state.axes_vao);glBindBuffer(GL_ARRAY_BUFFER,state.axes_vbo);
    glEnableVertexAttribArray(0);glVertexAttribPointer(0,3,GL_FLOAT,GL_FALSE,sizeof(Vec3),reinterpret_cast<void *>(0));

    UploadFrame(state);
    if (!state.camera.has_saved_view ||
        (state.camera.projection_mode == CameraState::ProjectionMode::Panorama &&
         !state.camera.panorama.initialized)) {
      ResetCameraToFrame(state);
    }
    RebuildGrid(state);

    const GLuint program = lidar_viewer::rendering::CreatePointProgram();
    const GLint mvp_loc = glGetUniformLocation(program, "u_mvp");
    const GLint point_size_loc = glGetUniformLocation(program, "u_point_size");
    const GLint color_mode_loc = glGetUniformLocation(program, "u_color_mode");
    const GLint first_ground_loc = glGetUniformLocation(program, "u_first_ground");
    const GLint min_height_loc = glGetUniformLocation(program, "u_min_height");
    const GLint max_height_loc = glGetUniformLocation(program, "u_max_height");
    const GLint panorama_loc=glGetUniformLocation(program,"u_panorama");
    const GLint panorama_view_loc=glGetUniformLocation(program,"u_panorama_view");
    const GLint panorama_four_views_loc=glGetUniformLocation(program,"u_panorama_four_views");
    const GLint panorama_yaw_loc=glGetUniformLocation(program,"u_panorama_yaw");
    const GLint panorama_split_loc=glGetUniformLocation(program,"u_panorama_split");
    const GLint sensor_rotation_loc=glGetUniformLocation(program,"u_sensor_rotation");
    const GLint sensor_translation_loc=glGetUniformLocation(program,"u_sensor_translation");
    const GLint range_max_loc=glGetUniformLocation(program,"u_range_max");
    const GLint label_colors_loc=glGetUniformLocation(program,"u_label_colors[0]");
    const GLint unlabeled_color_loc=glGetUniformLocation(program,"u_unlabeled_color");
    const GLint background_color_loc=glGetUniformLocation(program,"u_background_color");
    const GLint plain_color_loc=glGetUniformLocation(program,"u_plain_color");

    glEnable(GL_PROGRAM_POINT_SIZE);
    glEnable(GL_DEPTH_TEST);
    lidar_viewer::PanoramaRenderCache panorama_cache;
    const auto initial_background=ui::CanvasBackground();
    glClearColor(initial_background.x,initial_background.y,initial_background.z,initial_background.w);

    state.fps_measurement_started_at = glfwGetTime();
    state.playback_measurement_started_at = state.fps_measurement_started_at;
    state.async_geometry=true;

    if (start_live) ConnectLive(state);
    if (async_initial_bag && state.current_bag_source) {
      const auto selected=*state.current_bag_source;
      state.current_bag_source.reset();
      OpenBagSource(state,selected);
      state.input_load_autoplay=autoplay;
    } else if (!state.frames.empty() && UsesTerraSeg(state)) {
      QueueGeometry(state,state.base_frame,{}, {},false);
    }

    auto & studio=state;
    while (!glfwWindowShouldClose(window)) {
      const bool dataset_page = studio.page == StudioPage::Samples || studio.page == StudioPage::Training;
      const bool use_sample_view = dataset_page && !studio.review_window;
      if (use_sample_view && !studio.point_review) studio.point_review=CreatePointReview(studio);
      auto & state = use_sample_view ? *studio.point_review : studio;
      glfwSetWindowUserPointer(window,&state);
      glfwPollEvents();
      if (use_sample_view) TickBackgroundInput(studio,window,studio.page == StudioPage::Samples);
      else if (studio.point_review) TickBackgroundInput(*studio.point_review,window,studio.page == StudioPage::Scans);
      UpdateDrivingExample(studio);
      CompleteBagPicker(state, window);
      CompleteDatasetPicker(state,window);
      CompleteInputFolder(state);
      UpdateRoiExport(state);
      CompleteBagLoad(state);
      if (state.review_window && studio.page == StudioPage::Samples && !studio.pending_sample_folder.empty() &&
          !DatasetInputBusy(state)) {
        const auto folder = std::exchange(studio.pending_sample_folder,{});
        try {OpenInputPath(state,folder);}
        catch (const std::exception & error) {state.ui_error=std::string("Could not open exported samples: ")+error.what();}
      }
      if(!state.review_window) UpdateSourceDurations(state);
      const bool geometry_ready=CompleteGeometry(state);
      const bool requested_frame_ready=CompleteFrameRequest(state) || geometry_ready;
      UpdateDatasetEdits(state);
      UpdateDetectorSetup(state);
      const bool live_detector_ready=UpdateDetector(state);
      if (!live_detector_ready && !geometry_ready) UpdateLiveFrame(state);
      int fb_width = 0, fb_height = 0, window_width = 0, window_height = 0;
      glfwGetFramebufferSize(window, &fb_width, &fb_height);
      glfwGetWindowSize(window, &window_width, &window_height);
      if (fb_width <= 0 || fb_height <= 0 || window_width <= 0 || window_height <= 0) {
        glfwWaitEventsTimeout(.05);
        continue;
      }
      const auto & live = state.live_stats;
      const bool show_transport_details = state.live_mode ?
        live.connected || live.record_busy || !state.live_saved_pcap.empty() || live.record_dropped ||
        !live.record_error.empty() || (state.live_using_ros && live.recorded_messages) :
        !state.frames.empty();
      using lidar_viewer::TransportContent;
      const auto transport_content = show_transport_details ? TransportContent::Full :
        (state.review_window ? TransportContent::Hidden : TransportContent::OpenOnly);
      state.ui_layout = lidar_viewer::ComputeUiLayout(
        static_cast<float>(window_width), static_cast<float>(window_height),
        studio.ui_scale * state.font_raster_scale / std::max(
          static_cast<float>(fb_width) / window_width, static_cast<float>(fb_height) / window_height),
        studio.inspector_width,transport_content,dataset_page);
      ImGui::GetStyle() = base_ui_style;
      ui::ApplyThemeColors(ImGui::GetStyle());
      ImGui::GetStyle().ScaleAllSizes(state.ui_layout.scale);
      ImGui::GetIO().FontGlobalScale = state.ui_layout.scale / state.font_raster_scale;
      ImGui_ImplOpenGL3_NewFrame();
      ImGui_ImplGlfw_NewFrame();
      ImGui::NewFrame();
      BuildViewerInterface(state, window);
      const bool canvas_visible = studio.page == StudioPage::Scans || studio.page == StudioPage::Samples;
      if (canvas_visible) HandlePlaybackShortcuts(state);
      const bool detector_result_ready=UpdateDetector(state) || live_detector_ready;
      const double frame_begin_time = glfwGetTime();
      bool advanced_frame = requested_frame_ready;

      if (!state.transient_status.empty() && glfwGetTime() >= state.transient_status_until) {
        state.transient_status.clear();
      }

      if (canvas_visible && AdvancePlayback(state, detector_result_ready)) advanced_frame = true;

      const bool uploaded_frame = canvas_visible && state.frame_dirty;
      if (uploaded_frame) {
        UploadFrame(state);
        state.frame_dirty = false;
      }
      const bool panorama=state.camera.projection_mode==CameraState::ProjectionMode::Panorama;
      if(panorama && uploaded_frame && !state.camera.panorama.initialized) ResetCameraToFrame(state);
      const bool dataset_frame=!state.frames.empty() && state.frames.front().dataset_sample;
      if(canvas_visible && (state.fit_view_requested || (dataset_frame && state.dataset_fit_pending))) {
        if(dataset_frame) FitDatasetSample(state);else ResetCameraToFrame(state);
        state.fit_view_requested=false;state.dataset_fit_pending=false;
      }
      TraceReviewCamera(state);

      glViewport(0, 0, fb_width, fb_height);
      glDisable(GL_SCISSOR_TEST);
      const auto app_background=ui::AppBackground();
      glClearColor(app_background.x,app_background.y,app_background.z,app_background.w);
      glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
      if (canvas_visible) {
        const auto & canvas = state.ui_layout.viewport;
        const float sx = static_cast<float>(fb_width) / static_cast<float>(window_width);
        const float sy = static_cast<float>(fb_height) / static_cast<float>(window_height);
        const int canvas_x = static_cast<int>(std::lround(canvas.x * sx));
        const int canvas_y = fb_height - static_cast<int>(std::lround((canvas.y + canvas.h) * sy));
        const int canvas_w = std::max(1, static_cast<int>(std::lround(canvas.w * sx)));
        const int canvas_h = std::max(1, static_cast<int>(std::lround(canvas.h * sy)));
        glViewport(canvas_x, canvas_y, canvas_w, canvas_h);
        glEnable(GL_SCISSOR_TEST);
        glScissor(canvas_x, canvas_y, canvas_w, canvas_h);
        const auto & display = state.DisplayedFrame();
        const auto visible = VisiblePoints(state);
        const auto & p=state.camera.panorama;
        const bool four_views = panorama && p.four_views;
        const float horizontal_fov = four_views ? lidar_viewer::kPanoramaSectorFovDeg : p.horizontal_fov;
        const int color_mode = panorama && p.color_mode==0 ? 4 :
          state.dataset_show_labels && display.annotations && !display.annotations->point_labels.empty()
          ? 3 : state.color_mode;
        const lidar_viewer::PanoramaCanvas bounds{canvas_x, canvas_y, canvas_w, canvas_h};
        const auto & sensor_translation = state.roi_frame.translation;
        const float panorama_yaw = panorama ? PanoramaYaw(state) : 0.f;
        using Paint = lidar_viewer::PanoramaRenderCache::Paint;
        Paint paint = Paint::Draw;
        if (!panorama) {
          panorama_cache.Release();
        } else if (panorama_cache.CanReuse(bounds, fb_width, fb_height, visible.count)) {
          paint = panorama_cache.Prepare({bounds, state.vao, state.point_upload_revision,
            visible.first, visible.count, color_mode, ui::IsLight(), four_views, panorama_yaw,
            {p.center_deg, p.elevation_deg, horizontal_fov, p.vertical_fov},
            {state.camera.point_size, color_mode == 4 ? p.range_max : 0,
             color_mode == 1 ? state.height_color_min : 0, color_mode == 1 ? state.height_color_max : 0},
            state.roi_frame.rotation, {sensor_translation.x, sensor_translation.y, sensor_translation.z}});
        } else {
          panorama_cache.Invalidate();
        }

        if (paint == Paint::Reuse) {
          panorama_cache.Present(bounds);
        } else {
          const auto canvas_background=ui::CanvasBackground();
          glClearColor(canvas_background.x,canvas_background.y,canvas_background.z,canvas_background.w);
          glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
          glUseProgram(program);
          glUniform1f(point_size_loc, state.camera.point_size);
          glUniform1i(panorama_loc,panorama);
          Mat4 mvp;
          if (panorama) {
            glUniform4f(panorama_view_loc,p.center_deg,p.elevation_deg,horizontal_fov,p.vertical_fov);
            glUniform1i(panorama_four_views_loc,four_views);
            glUniform1f(panorama_yaw_loc,panorama_yaw);
            if (four_views) glUniform2f(panorama_split_loc,canvas_x+canvas_w*.5f,canvas_y+canvas_h*.5f);
            glUniformMatrix3fv(sensor_rotation_loc,1,GL_TRUE,state.roi_frame.rotation.data());
            glUniform3f(sensor_translation_loc,sensor_translation.x,sensor_translation.y,sensor_translation.z);
            glUniform1f(range_max_loc,p.range_max);
          } else {
            const float aspect = static_cast<float>(canvas_w) / static_cast<float>(canvas_h);
            const bool top = state.camera.projection_mode == CameraState::ProjectionMode::View2D;
            const Vec3 eye = top
              ? Vec3{state.camera.target.x, state.camera.target.y,
                state.camera.target.z + std::max(state.camera.distance, 10.0f)}
              : CameraPosition(state.camera);
            const float half_height = lidar_viewer::TopViewHalfHeight(state.camera.distance);
            const Mat4 projection = top
              ? Orthographic(-half_height * aspect, half_height * aspect, -half_height, half_height, 0.1f, 10000.0f)
              : Perspective(45.0f * kPi / 180.0f, aspect, 0.1f, 10000.0f);
            const Vec3 up = top ? lidar_viewer::TopViewUp(state.camera.yaw) : Vec3{0.0f, 0.0f, 1.0f};
            mvp = Multiply(projection, LookAt(eye, state.camera.target, up));
            glUniformMatrix4fv(mvp_loc, 1, GL_FALSE, mvp.m.data());
          }
          glUniform4fv(label_colors_loc,8,&ui::LabelColors()[0].x);
          const auto unlabeled_color=ui::UnlabeledPointColor(),background_color=ui::BackgroundPointColor(),plain_color=ui::PlainPointColor();
          glUniform4fv(unlabeled_color_loc,1,&unlabeled_color.x);
          glUniform4fv(background_color_loc,1,&background_color.x);
          glUniform4fv(plain_color_loc,1,&plain_color.x);
          glUniform1i(color_mode_loc,color_mode);
          const auto first_ground=display.points.size()-std::min(display.points.size(),state.ground_removed_count);
          glUniform1i(first_ground_loc,state.ground_removed_count ? static_cast<GLint>(first_ground) : -1);
          glUniform1f(min_height_loc,state.height_color_min);
          glUniform1f(max_height_loc,state.height_color_max);
          glBindVertexArray(state.vao);
          const auto first_point = static_cast<GLint>(visible.first);
          const auto point_count = static_cast<GLsizei>(visible.count);
          if (four_views) glDrawArraysInstanced(GL_POINTS,first_point,point_count,2);
          else glDrawArrays(GL_POINTS,first_point,point_count);
          if (!panorama) {
            if (state.grid.dirty) RebuildGrid(state);
            RenderGrid(state, mvp);
            if(!state.review_window && !display.annotations) RenderClusterBoxes(state, mvp);
            if(!state.review_window && !display.annotations) RenderDetectionLabels(state,mvp);
            if(!state.review_window && !display.annotations) RenderRoiBoxes(state, mvp);
            RenderDatasetBoxes(state,mvp);
            RenderAxes(state, mvp);
          }
        }
        glDisable(GL_SCISSOR_TEST);
        if (paint == Paint::Capture) panorama_cache.Capture(bounds);
      }
      ImGui::Render();
      ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());

      glfwSwapBuffers(window);

      ++state.fps_measurement_frames;
      const double fps_elapsed = frame_begin_time - state.fps_measurement_started_at;
      if (fps_elapsed >= 0.25) {
        state.current_view_fps =
          static_cast<double>(state.fps_measurement_frames) / std::max(fps_elapsed, 1e-6);
        state.fps_measurement_started_at = frame_begin_time;
        state.fps_measurement_frames = 0;
      }

      if (advanced_frame) {
        ++state.playback_measurement_advances;
      }
      const double playback_elapsed = frame_begin_time - state.playback_measurement_started_at;
      if (playback_elapsed >= 0.25) {
        state.current_playback_fps =
          static_cast<double>(state.playback_measurement_advances) / std::max(playback_elapsed, 1e-6);
        state.playback_measurement_started_at = frame_begin_time;
        state.playback_measurement_advances = 0;
      }
      // VSync is not enforced by every driver/headless display. Sleep between
      // frames instead of continuously repainting an unchanged cloud. Input
      // events wake GLFW immediately; ROS reception/recording stays independent.
      const bool background_active=use_sample_view && ((studio.live_mode && !studio.live_paused) ||
        (canvas_visible && studio.is_playing) || studio.loading_bag_source || GeometryPending(studio));
      const bool active=background_active || (state.live_mode && !state.live_paused) || (canvas_visible && state.is_playing) ||
        GeometryPending(state) || state.requested_frame.has_value() || state.loading_bag_source.has_value() || state.dataset_edit_future.valid() ||
        ImGui::IsAnyItemActive();
      const double active_hz=canvas_visible && state.is_playing && !state.live_mode ? std::max(60.,state.playback_fps) : 60.;
      const double remaining=1./(active ? active_hz : 20.)-(glfwGetTime()-frame_begin_time);
      if (remaining>0) glfwWaitEventsTimeout(remaining);
    }

    if(studio.point_review) DestroyPointReview(*studio.point_review);
    if (state.input_load) state.input_load->Cancel();
    ReleaseTerraSeg(state);
    if (state.export_progress) state.export_progress->cancel.store(true);
    state.live.Disconnect();
    panorama_cache.Release();
    glDeleteProgram(program);
    glDeleteProgram(state.grid.program);
    glDeleteBuffers(1, &state.vbo);glDeleteBuffers(1,&state.label_vbo);
    glDeleteBuffers(1, &state.grid.vbo);
    glDeleteBuffers(1, &state.cluster_boxes.fill_vbo);
    glDeleteBuffers(1, &state.cluster_boxes.line_vbo);
    glDeleteBuffers(1, &state.roi_renderer.vbo);
    glDeleteBuffers(1,&state.axes_vbo);glDeleteVertexArrays(1,&state.axes_vao);
    glDeleteVertexArrays(1, &state.vao);
    glDeleteVertexArrays(1, &state.grid.vao);
    glDeleteVertexArrays(1, &state.cluster_boxes.vao);
    glDeleteVertexArrays(1, &state.roi_renderer.vao);
    ImGui_ImplOpenGL3_Shutdown();
    ImGui_ImplGlfw_Shutdown();
    ImGui::DestroyContext();
    glfwDestroyWindow(window);
    glfwTerminate();
    return 0;
  } catch (const std::exception & e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
