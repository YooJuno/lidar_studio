#include "lidar_viewer/data_io.hpp"
#include "lidar_viewer/pcap_io.hpp"
#include "lidar_viewer/bag_io.hpp"
#include "lidar_viewer/dataset.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <limits>
#include <sstream>
#include <stdexcept>

namespace
{
constexpr float kOusterBeamOriginOffsetM = 0.015806f;
constexpr float kOusterEncoderTicksPerRev = 90112.0f;

constexpr std::array<float, kOusterLegacyChannels> kOs1_64AltitudeDeg{{
  16.611f,  16.084f,  15.557f,  15.029f,  14.502f,  13.975f,  13.447f,  12.920f,
  12.393f,  11.865f,  11.338f,  10.811f,  10.283f,  9.756f,   9.229f,   8.701f,
  8.174f,   7.646f,   7.119f,   6.592f,   6.064f,   5.537f,   5.010f,   4.482f,
  3.955f,   3.428f,   2.900f,   2.373f,   1.846f,   1.318f,   0.791f,   0.264f,
  -0.264f,  -0.791f,  -1.318f,  -1.846f,  -2.373f,  -2.900f,  -3.428f,  -3.955f,
  -4.482f,  -5.010f,  -5.537f,  -6.064f,  -6.592f,  -7.119f,  -7.646f,  -8.174f,
  -8.701f,  -9.229f,  -9.756f,  -10.283f, -10.811f, -11.338f, -11.865f, -12.393f,
  -12.920f, -13.447f, -13.975f, -14.502f, -15.029f, -15.557f, -16.084f, -16.611f
}};

constexpr std::array<float, kOusterLegacyChannels> kOs1_64AzimuthOffsetDeg{{
  3.164f, 1.055f, -1.055f, -3.164f, 3.164f, 1.055f, -1.055f, -3.164f,
  3.164f, 1.055f, -1.055f, -3.164f, 3.164f, 1.055f, -1.055f, -3.164f,
  3.164f, 1.055f, -1.055f, -3.164f, 3.164f, 1.055f, -1.055f, -3.164f,
  3.164f, 1.055f, -1.055f, -3.164f, 3.164f, 1.055f, -1.055f, -3.164f,
  3.164f, 1.055f, -1.055f, -3.164f, 3.164f, 1.055f, -1.055f, -3.164f,
  3.164f, 1.055f, -1.055f, -3.164f, 3.164f, 1.055f, -1.055f, -3.164f,
  3.164f, 1.055f, -1.055f, -3.164f, 3.164f, 1.055f, -1.055f, -3.164f,
  3.164f, 1.055f, -1.055f, -3.164f, 3.164f, 1.055f, -1.055f, -3.164f
}};

enum class DisplayIntensityRange {PerFrame, Byte};

void FinalizeFrame(FrameData & frame, FrameIntensity intensity, bool cropped_dataset=false,
  DisplayIntensityRange range=DisplayIntensityRange::PerFrame, bool summarize=true)
{
  const auto & original = frame.source_intensities;
  if (original && original->size() != frame.points.size())
    throw std::runtime_error("Original intensity buffer does not match the source frame");
  if (frame.point_rings.size()!=frame.points.size()) frame.point_rings.clear();
  if (frame.point_times_ns.size()!=frame.points.size()) frame.point_times_ns.clear();
  const auto keep_metadata=[&](std::size_t to,std::size_t from) {
    if (!frame.point_rings.empty()) frame.point_rings[to]=frame.point_rings[from];
    if (!frame.point_times_ns.empty()) frame.point_times_ns[to]=frame.point_times_ns[from];
  };
  const auto resize_metadata=[&](std::size_t kept) {
    if (!frame.point_rings.empty()) frame.point_rings.resize(kept);
    if (!frame.point_times_ns.empty()) frame.point_times_ns.resize(kept);
  };
  if (!summarize) {
    std::size_t kept = 0;
    for (std::size_t i = 0; i < frame.points.size(); ++i) {
      auto & point = frame.points[i];
      if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) continue;
      if (!std::isfinite(point.intensity)) point.intensity = 0.f;
      if (kept!=i) {
        frame.points[kept]=point;
        keep_metadata(kept,i);
      }
      ++kept;
    }
    frame.points.resize(kept);
    resize_metadata(kept);
    frame.source_intensities.reset();
    return;
  }
  const bool preserve_intensity = intensity == FrameIntensity::DisplayNormalized &&
    frame.has_source_intensity && !frame.points.empty();
  std::shared_ptr<std::vector<float>> retained;
  if (preserve_intensity && !original) {
    retained = std::make_shared<std::vector<float>>();
    retained->reserve(frame.points.size());
  }

  Vec3 min_corner{
    std::numeric_limits<float>::max(),
    std::numeric_limits<float>::max(),
    std::numeric_limits<float>::max()
  };
  Vec3 max_corner{
    std::numeric_limits<float>::lowest(),
    std::numeric_limits<float>::lowest(),
    std::numeric_limits<float>::lowest()
  };
  float min_intensity = std::numeric_limits<float>::max();
  float max_intensity = std::numeric_limits<float>::lowest();
  std::vector<float> z_samples;
  z_samples.reserve(frame.points.size());

  // Keep raw intensities aligned with the same stable XYZ compaction as the
  // display points. Existing decoder buffers are shared when no point is removed.
  std::size_t kept = 0;
  for (std::size_t index = 0; index < frame.points.size(); ++index) {
    auto & p = frame.points[index];
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) {
      if (preserve_intensity && original && !retained) {
        retained = std::make_shared<std::vector<float>>();
        retained->reserve(frame.points.size());
        retained->insert(retained->end(), original->begin(), original->begin() + index);
      }
      continue;
    }
    if (retained) retained->push_back(original ? (*original)[index] : p.intensity);
    if (!std::isfinite(p.intensity)) p.intensity = 0.0f;
    min_corner.x = std::min(min_corner.x, p.x);
    min_corner.y = std::min(min_corner.y, p.y);
    min_corner.z = std::min(min_corner.z, p.z);
    max_corner.x = std::max(max_corner.x, p.x);
    max_corner.y = std::max(max_corner.y, p.y);
    max_corner.z = std::max(max_corner.z, p.z);
    min_intensity = std::min(min_intensity, p.intensity);
    max_intensity = std::max(max_intensity, p.intensity);
    z_samples.push_back(p.z);
    if (kept!=index) {
      frame.points[kept]=p;
      keep_metadata(kept,index);
    }
    ++kept;
  }
  frame.points.resize(kept);
  resize_metadata(kept);
  if (retained) frame.source_intensities = std::move(retained);
  else if (!preserve_intensity) frame.source_intensities.reset();

  if (frame.points.empty()) {
    frame.center = {0.0f, 0.0f, 0.0f};
    frame.radius = 10.0f;
    frame.min_z = 0.0f;
    frame.max_z = 0.0f;
    frame.ground_z = 0.0f;
    return;
  }

  frame.center = {
    0.5f * (min_corner.x + max_corner.x),
    0.5f * (min_corner.y + max_corner.y),
    0.5f * (min_corner.z + max_corner.z)
  };
  const Vec3 extent = max_corner - min_corner;
  frame.radius = std::max({extent.x, extent.y, extent.z}) * 0.7f;
  frame.radius = cropped_dataset ? std::max(.001f,std::sqrt(extent.x*extent.x+extent.y*extent.y+extent.z*extent.z)*.5f) : std::max(frame.radius,10.f);
  frame.min_z = min_corner.z;
  frame.max_z = max_corner.z;

  const std::size_t ground_index = std::min(
    z_samples.size() - 1,
    static_cast<std::size_t>(static_cast<double>(z_samples.size() - 1) * 0.12));
  std::nth_element(z_samples.begin(), z_samples.begin() + static_cast<std::ptrdiff_t>(ground_index), z_samples.end());
  frame.ground_z = z_samples[ground_index];

  if (intensity == FrameIntensity::Original) return;
  if (range == DisplayIntensityRange::Byte) {
    for (auto & p : frame.points) p.intensity /= 255.f;
    return;
  }
  const float intensity_range = max_intensity - min_intensity;
  if (intensity_range > 1e-6f) {
    for (auto & p : frame.points) {
      p.intensity = (p.intensity - min_intensity) / intensity_range;
    }
  } else {
    for (auto & p : frame.points) {
      p.intensity = 0.5f;
    }
  }
}

bool LooksLikeKittiXyzi(const fs::path & file_path)
{
  std::error_code ec;
  const auto size = fs::file_size(file_path, ec);
  return !ec && size > 0 && (size % sizeof(KittiPoint) == 0);
}

std::optional<std::vector<FrameHandle>> ScanOusterLegacyFrames(const fs::path & file_path)
{
  std::ifstream stream(file_path, std::ios::binary);
  if (!stream) {
    throw std::runtime_error("Failed to open: " + file_path.string());
  }

  stream.seekg(0, std::ios::end);
  const std::uint64_t file_size = static_cast<std::uint64_t>(stream.tellg());
  stream.seekg(0, std::ios::beg);

  std::vector<FrameHandle> frames;
  std::uint64_t offset = 0;
  std::size_t lidar_index = 0;

  while ((offset + 8ull) <= file_size) {
    std::uint32_t type = 0;
    std::uint32_t size = 0;
    stream.seekg(static_cast<std::streamoff>(offset), std::ios::beg);
    stream.read(reinterpret_cast<char *>(&type), sizeof(type));
    stream.read(reinterpret_cast<char *>(&size), sizeof(size));
    if (!stream) {
      return std::nullopt;
    }

    const std::uint64_t next_offset = offset + 8ull + size;
    if (size == 0 || next_offset > file_size) {
      return std::nullopt;
    }

    if (type == kOusterLegacyRecordTypeLidar) {
      if (size != kOusterLegacyRecordBytes || (size % kOusterLegacyPacketBytes) != 0) {
        return std::nullopt;
      }
      std::ostringstream label;
      label << file_path.filename().string() << " #" << std::setw(4) << std::setfill('0') << lidar_index;
      frames.push_back(FrameHandle{
        file_path,
        InputFormat::OusterLegacyContainer,
        offset + 8ull,
        size,
        label.str()
      });
      ++lidar_index;
    }

    offset = next_offset;
  }

  if (offset != file_size || frames.empty()) {
    return std::nullopt;
  }
  return frames;
}

std::vector<FrameHandle> ResolveFramesFromFile(const fs::path & file_path)
{
  if (const auto ouster_frames = ScanOusterLegacyFrames(file_path)) {
    return *ouster_frames;
  }

  if (LooksLikeKittiXyzi(file_path)) {
    return {FrameHandle{file_path, InputFormat::KittiXyzi, 0, 0, file_path.filename().string()}};
  }

  throw std::runtime_error("Unsupported .bin format: " + file_path.string());
}

FrameData LoadKittiFrame(const fs::path & file_path, FrameIntensity intensity, bool has_source_intensity, bool summarize)
{
  std::ifstream stream(file_path, std::ios::binary);
  if (!stream) {
    throw std::runtime_error("Failed to open: " + file_path.string());
  }

  stream.seekg(0, std::ios::end);
  const std::streamsize size = stream.tellg();
  stream.seekg(0, std::ios::beg);

  if (size <= 0 || size % static_cast<std::streamsize>(sizeof(KittiPoint)) != 0) {
    throw std::runtime_error("Not a KITTI x,y,z,intensity file: " + file_path.string());
  }

  FrameData frame;
  frame.has_source_intensity=has_source_intensity;
  const std::size_t count = static_cast<std::size_t>(size) / sizeof(KittiPoint);
  frame.points.resize(count);

  if (!stream.read(reinterpret_cast<char *>(frame.points.data()), size)) {
    throw std::runtime_error("Failed to read: " + file_path.string());
  }

  FinalizeFrame(frame,intensity,false,DisplayIntensityRange::PerFrame,summarize);
  return frame;
}

FrameData LoadOusterLegacyFrame(const FrameHandle & handle, FrameIntensity intensity, bool summarize)
{
  std::ifstream stream(handle.path, std::ios::binary);
  if (!stream) {
    throw std::runtime_error("Failed to open: " + handle.path.string());
  }

  stream.seekg(static_cast<std::streamoff>(handle.payload_offset), std::ios::beg);
  std::vector<std::uint8_t> payload(handle.payload_size);
  if (!stream.read(reinterpret_cast<char *>(payload.data()), static_cast<std::streamsize>(payload.size()))) {
    throw std::runtime_error("Failed to read Ouster frame: " + handle.path.string());
  }

  FrameData frame;
  frame.points.reserve(static_cast<std::size_t>(kOusterLegacyColumnsPerFrame) * kOusterLegacyChannels);

  for (std::size_t packet_index = 0; packet_index < (payload.size() / kOusterLegacyPacketBytes); ++packet_index) {
    const std::uint8_t * packet = payload.data() + packet_index * kOusterLegacyPacketBytes;
    for (int block = 0; block < kOusterLegacyBlocksPerPacket; ++block) {
      const std::uint8_t * block_ptr = packet + block * kOusterLegacyBlockBytes;

      std::uint32_t encoder_count = 0;
      std::uint32_t status = 0;
      std::memcpy(&encoder_count, block_ptr + 12, sizeof(encoder_count));
      std::memcpy(
        &status,
        block_ptr + 16 + kOusterLegacyChannels * kOusterLegacyChannelBytes,
        sizeof(status));
      if (status != kOusterLegacyValidStatus) {
        continue;
      }

      for (int row = 0; row < kOusterLegacyChannels; ++row) {
        const std::uint8_t * channel_ptr = block_ptr + 16 + row * kOusterLegacyChannelBytes;
        std::uint32_t word1 = 0;
        std::uint32_t word2 = 0;
        std::memcpy(&word1, channel_ptr, sizeof(word1));
        std::memcpy(&word2, channel_ptr + 4, sizeof(word2));

        const std::uint32_t range_mm = word1 & 0x000FFFFFu;
        if (range_mm == 0) {
          continue;
        }

        const float range_m = static_cast<float>(range_mm) * 0.001f;
        const float altitude = kOs1_64AltitudeDeg[static_cast<std::size_t>(row)] * kPi / 180.0f;
        const float azimuth_offset = -kOs1_64AzimuthOffsetDeg[static_cast<std::size_t>(row)] * kPi / 180.0f;
        const float encoder_theta = 2.0f * kPi * (1.0f - static_cast<float>(encoder_count) / kOusterEncoderTicksPerRev);
        const float beam_range = range_m - kOusterBeamOriginOffsetM;
        const float beam_theta = encoder_theta + azimuth_offset;

        frame.points.push_back(KittiPoint{
          beam_range * std::cos(beam_theta) * std::cos(altitude) +
            kOusterBeamOriginOffsetM * std::cos(encoder_theta),
          beam_range * std::sin(beam_theta) * std::cos(altitude) +
            kOusterBeamOriginOffsetM * std::sin(encoder_theta),
          beam_range * std::sin(altitude),
          static_cast<float>(word2 & 0xFFFFu)
        });
      }
    }
  }

  FinalizeFrame(frame,intensity,false,DisplayIntensityRange::PerFrame,summarize);
  return frame;
}
}  // namespace

std::vector<FrameHandle> ResolveInputFrames(
  const fs::path & input, const std::string & bag_topic, const std::string & imu_topic,
  lidar_viewer::InputLoadState * load)
{
  if (load) load->CheckCancelled();
  if (const auto capture=lidar_viewer::FindLidarPcap(input); !capture.empty()) {
    return lidar_viewer::IndexLidarPcap(capture,load);
  }
  if (IsRos2BagInput(input)) {
    return ResolveBagFrames(input, bag_topic, imu_topic, load);
  }
  if (lidar_viewer::IsDatasetFile(input)) return lidar_viewer::ResolveDatasetFrames(input,load);
  if(input.extension()==".bin" && lidar_viewer::IsNativeDatasetDirectory(input.parent_path()))
    return lidar_viewer::ResolveDatasetFrames(input,load);
  if (input.filename()=="metadata.json" && fs::is_regular_file(input))
    return lidar_viewer::ResolveDatasetFrames(input.parent_path(),load);
  if (fs::is_directory(input)) {
    auto dataset=lidar_viewer::ResolveDatasetFrames(input,load);
    if (!dataset.empty()) return dataset;
  }
  if (fs::is_regular_file(input)) {
    if (input.extension() != ".bin") {
      throw std::runtime_error("Expected .bin, .npy, .pcd, .pcap, dataset metadata.json or ROS 2 bag: " + input.string());
    }
    return ResolveFramesFromFile(input);
  }

  if (!fs::is_directory(input)) {
    throw std::runtime_error("Input path does not exist: " + input.string());
  }

  std::vector<fs::path> files;
  for (const auto & entry : fs::recursive_directory_iterator(input)) {
    if (load) load->CheckCancelled();
    if (entry.is_regular_file() && entry.path().extension() == ".bin") {
      files.push_back(entry.path());
    }
  }

  std::sort(files.begin(), files.end());
  std::vector<FrameHandle> frames;
  for (const auto & file_path : files) {
    if (load) load->CheckCancelled();
    auto resolved = ResolveFramesFromFile(file_path);
    frames.insert(frames.end(), resolved.begin(), resolved.end());
  }

  if (frames.empty()) {
    throw std::runtime_error("No supported .bin frames found in: " + input.string());
  }
  return frames;
}

namespace
{
FrameData ReadFrame(const FrameHandle & handle, FrameIntensity intensity, FrameReadIsolation isolation, bool summarize)
{
  if (handle.format == InputFormat::LidarPcap) {
    auto frame = lidar_viewer::ReadLidarPcapFrame(handle);
    FinalizeFrame(frame,intensity,false,DisplayIntensityRange::Byte,summarize);
    return frame;
  }
  if (handle.format==InputFormat::Numpy || handle.format==InputFormat::Pcd || handle.format==InputFormat::DatasetXyzi || handle.format==InputFormat::NuScenesXyzir) {
    auto frame = lidar_viewer::LoadDatasetFrame(handle, intensity == FrameIntensity::DisplayNormalized);
    FinalizeFrame(frame,intensity,handle.format!=InputFormat::NuScenesXyzir,DisplayIntensityRange::PerFrame,summarize);
    return frame;
  }
  if (handle.format == InputFormat::Ros2Bag) {
    auto frame = LoadBagFrame(handle,isolation==FrameReadIsolation::Independent,
      intensity==FrameIntensity::DisplayNormalized);
    FinalizeFrame(frame,intensity,false,DisplayIntensityRange::PerFrame,summarize);
    return frame;
  }
  if (handle.format == InputFormat::OusterLegacyContainer) {
    return LoadOusterLegacyFrame(handle,intensity,summarize);
  }
  auto frame=LoadKittiFrame(handle.path,intensity,handle.binary_has_source_intensity,summarize);
  frame.timestamp_ns=handle.scan_timestamp_ns;
  frame.acquisition_timestamp_ns=handle.scan_timestamp_ns;
  if(handle.scan_timestamp_ns && handle.imu_timeline) {
    frame.frame_id=handle.imu_timeline->recording_lidar_frame;
    frame.imu=lidar_viewer::MatchFrameImu(*handle.imu_timeline,*handle.scan_timestamp_ns,frame.frame_id);
  }
  return frame;
}
}  // namespace

FrameData LoadFrame(const FrameHandle & handle, FrameIntensity intensity, FrameReadIsolation isolation)
{
  return ReadFrame(handle,intensity,isolation,true);
}

FrameData LoadFramePoints(const FrameHandle & handle)
{
  return ReadFrame(handle,FrameIntensity::Original,FrameReadIsolation::Independent,false);
}
