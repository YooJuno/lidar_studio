#include "lidar_viewer/bag_io.hpp"
#include "lidar_viewer/bag_alignment.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string_view>
#include <unordered_map>
#include <utility>

#ifdef LIDAR_VIEWER_HAS_ROSBAG
#include <rmw/error_handling.h>
#include <rmw/rmw.h>
#include <rosbag2_cpp/reader.hpp>
#include <rosbag2_cpp/info.hpp>
#include <rosbag2_storage/metadata_io.hpp>
#include <rosbag2_storage/storage_filter.hpp>
#include <rosidl_typesupport_cpp/message_type_support.hpp>
#include <sensor_msgs/msg/point_field.hpp>
#include <sensor_msgs/msg/imu.hpp>
#ifdef LIDAR_VIEWER_HAS_STATIC_TF
#include <tf2_msgs/msg/tf_message.hpp>
#endif
#endif

bool IsRos2BagInput(const fs::path & input)
{
  if (fs::is_directory(input)) {
    return fs::is_regular_file(input / "metadata.yaml");
  }
  return fs::is_regular_file(input) &&
    (input.extension() == ".mcap" || input.extension() == ".db3" ||
    input.filename() == "metadata.yaml");
}

bool RosbagInputAvailable()
{
#ifdef LIDAR_VIEWER_HAS_ROSBAG
  return true;
#else
  return false;
#endif
}

namespace
{
std::uint64_t Little64(const unsigned char * bytes)
{
  std::uint64_t value=0;
  for (int i=0;i<8;++i) value|=static_cast<std::uint64_t>(bytes[i])<<(8*i);
  return value;
}

std::optional<std::uint64_t> McapDuration(const fs::path & path)
{
  // MCAP v0 Footer and Statistics, https://mcap.dev/spec . Seek over every
  // schema/chunk index; do not read/decompress messages or scan unfinished bags.
  std::ifstream file(path,std::ios::binary|std::ios::ate);
  if (!file) return {};
  const auto size=file.tellg();
  if (size<45) return {};
  constexpr std::array<unsigned char,8> magic{0x89,'M','C','A','P','0','\r','\n'};
  std::array<unsigned char,8> header{};
  file.seekg(0);file.read(reinterpret_cast<char *>(header.data()),header.size());
  if (header!=magic) return {};
  const auto footer_at=static_cast<std::uint64_t>(size)-37;
  std::array<unsigned char,37> footer{};
  file.seekg(static_cast<std::streamoff>(footer_at));
  file.read(reinterpret_cast<char *>(footer.data()),footer.size());
  if (!file || footer[0]!=0x02 || Little64(footer.data()+1)!=20 ||
      !std::equal(magic.begin(),magic.end(),footer.begin()+29)) return {};
  auto offset=Little64(footer.data()+9);
  const auto offsets_start=Little64(footer.data()+17);
  const auto end=offsets_start ? offsets_start : footer_at;
  if (offset<8 || offset>=end || end>footer_at) return {};
  // A malformed summary must not create an unbounded loop or allocation.
  for (std::size_t records=0;offset<end && records<100000;++records) {
    if (end-offset<9) return {};
    std::array<unsigned char,9> record{};
    file.seekg(static_cast<std::streamoff>(offset));
    file.read(reinterpret_cast<char *>(record.data()),record.size());
    const auto length=Little64(record.data()+1);
    if (!file || length>end-offset-9) return {};
    if (record[0]==0x0b) {
      if (length<46) return {};
      std::array<unsigned char,46> stats{};
      file.read(reinterpret_cast<char *>(stats.data()),stats.size());
      if (!file || !Little64(stats.data())) return {};
      const auto first=Little64(stats.data()+26),last=Little64(stats.data()+34);
      return last>=first ? std::optional<std::uint64_t>(last-first) : std::nullopt;
    }
    offset+=9+length;
  }
  return {};
}
} // namespace

std::optional<std::uint64_t> ReadBagDurationNs(const fs::path & input)
{
  try {
    const auto path=input.filename()=="metadata.yaml" ? input.parent_path() : input;
    if (path.extension()==".mcap" && fs::is_regular_file(path)) return McapDuration(path);
#ifdef LIDAR_VIEWER_HAS_ROSBAG
    rosbag2_storage::BagMetadata metadata;
    if (fs::is_directory(path) && fs::is_regular_file(path/"metadata.yaml") &&
        fs::file_size(path/"metadata.yaml")<=4*1024*1024) {
      metadata=rosbag2_storage::MetadataIo().read_metadata(path.string());
    } else if (path.extension()==".db3" && fs::is_regular_file(path)) {
      metadata=rosbag2_cpp::Info().read_metadata(path.string(),"sqlite3");
    } else return {};
    if (!metadata.message_count || metadata.duration.count()<0) return {};
    return static_cast<std::uint64_t>(metadata.duration.count());
#else
    return {};
#endif
  } catch (const std::exception &) {return {};}
}

#ifdef LIDAR_VIEWER_HAS_ROSBAG
namespace
{
using PointCloud = sensor_msgs::msg::PointCloud2;
using Field = sensor_msgs::msg::PointField;

template<class Message>
void Deserialize(const rmw_serialized_message_t & payload, Message & message)
{
  // The storage message owns the buffer for the duration of this call.
  if (rmw_deserialize(&payload, rosidl_typesupport_cpp::get_message_type_support_handle<Message>(),
      &message) == RMW_RET_OK) return;
  const std::string error = rmw_get_error_string().str;
  rmw_reset_error();
  throw std::runtime_error("Could not decode ROS bag message: " + error);
}

std::optional<std::int64_t> RosHeaderStampNs(std::int32_t seconds, std::uint32_t nanoseconds)
{
  if (seconds < 0 || nanoseconds >= 1000000000u) return {};
  return static_cast<std::int64_t>(seconds) * 1000000000 + nanoseconds;
}

fs::path BagPath(const fs::path & input)
{
  const fs::path path = input.filename() == "metadata.yaml" ? input.parent_path() : input;
  if (!IsRos2BagInput(path)) {
    throw std::runtime_error("Expected a ROS 2 bag directory, .mcap, or .db3: " + input.string());
  }
  return fs::canonical(path);
}

void OpenReader(rosbag2_cpp::Reader & reader, const fs::path & path)
{
  rosbag2_storage::StorageOptions storage;
  storage.uri = path.string();
  if (path.extension() == ".mcap") {
    storage.storage_id = "mcap";
  } else if (path.extension() == ".db3") {
    storage.storage_id = "sqlite3";
  }
  reader.open(storage);
  if (!reader.set_read_order({rosbag2_storage::ReadOrder::ReceivedTimestamp, false})) {
    throw std::runtime_error("Bag storage does not support timestamp-ordered reading: " + path.string());
  }
}

enum class PointFormat {PointCloud2, Livox};

std::optional<PointFormat> FormatFor(const std::string & type)
{
  if (type == "sensor_msgs/msg/PointCloud2") return PointFormat::PointCloud2;
  if (type == "livox_ros_driver2/msg/CustomMsg") return PointFormat::Livox;
  return {};
}

struct PointTopic
{
  std::string name;
  PointFormat format;
  bool cdr;
};

PointTopic ChooseTopic(rosbag2_cpp::Reader & reader, const std::string & requested)
{
  std::vector<PointTopic> point_topics;
  for (const auto & entry : reader.get_all_topics_and_types()) {
    const bool cdr = entry.serialization_format == "cdr";
    if (const auto format = FormatFor(entry.type)) point_topics.push_back({entry.name,*format,cdr});
  }
  const auto checked = [](const PointTopic & topic) {
    if (!topic.cdr) throw std::runtime_error("Point-cloud topic must use ROS CDR serialization: " + topic.name);
    return topic;
  };
  if (!requested.empty()) {
    for (const auto & topic : point_topics) {
      if (topic.name == requested) return checked(topic);
    }
  } else {
    const PointTopic * standard = nullptr;
    std::size_t standard_count = 0;
    for (const auto & topic : point_topics) {
      if (topic.format != PointFormat::PointCloud2) continue;
      if (topic.name == "/b2/points") return checked(topic);
      standard = &topic;
      ++standard_count;
    }
    if (standard_count == 1) return checked(*standard);
    if (point_topics.size() == 1) return checked(point_topics.front());
  }
  std::ostringstream error;
  error << (requested.empty() ? "Choose a point-cloud topic using --topic." :
    "No compatible point-cloud topic '" + requested + "'. Use --topic to select one.");
  error << " Available PointCloud2 or Livox CustomMsg topics:";
  for (const auto & topic : point_topics) {
    error << ' ' << topic.name;
  }
  if (point_topics.empty()) {
    error << " (none)";
  }
  throw std::runtime_error(error.str());
}

void FilterTopic(rosbag2_cpp::Reader & reader, const std::string & topic)
{
  rosbag2_storage::StorageFilter filter;
  filter.topics = {topic};
  reader.set_filter(filter);
}

std::size_t ScalarSize(std::uint8_t type)
{
  switch (type) {
    case Field::INT8:
    case Field::UINT8: return 1;
    case Field::INT16:
    case Field::UINT16: return 2;
    case Field::INT32:
    case Field::UINT32:
    case Field::FLOAT32: return 4;
    case Field::FLOAT64: return 8;
    default: throw std::runtime_error("Unsupported PointField datatype: " + std::to_string(type));
  }
}

const Field * FindField(const PointCloud & cloud, const std::string & name, bool required)
{
  const Field * result = nullptr;
  for (const auto & field : cloud.fields) {
    if (field.name != name) {
      continue;
    }
    if (result) {
      throw std::runtime_error("Duplicate PointCloud2 field: " + name);
    }
    if (field.count != 1 ||
      static_cast<std::uint64_t>(field.offset) + ScalarSize(field.datatype) > cloud.point_step)
    {
      throw std::runtime_error("PointCloud2 field exceeds point_step or is not scalar: " + name);
    }
    result = &field;
  }
  if (required && !result) {
    throw std::runtime_error("PointCloud2 is missing field: " + name);
  }
  return result;
}

template<typename T>
T ReadNumber(const std::uint8_t * bytes, bool swap)
{
  std::array<std::uint8_t, sizeof(T)> data{};
  std::memcpy(data.data(), bytes, sizeof(T));
  if (swap) {
    std::reverse(data.begin(), data.end());
  }
  T value;
  std::memcpy(&value, data.data(), sizeof(T));
  return value;
}

double ReadScalar(const std::uint8_t * point, const Field & field, bool swap)
{
  const auto * bytes = point + field.offset;
  switch (field.datatype) {
    case Field::INT8: return ReadNumber<std::int8_t>(bytes, false);
    case Field::UINT8: return ReadNumber<std::uint8_t>(bytes, false);
    case Field::INT16: return ReadNumber<std::int16_t>(bytes, swap);
    case Field::UINT16: return ReadNumber<std::uint16_t>(bytes, swap);
    case Field::INT32: return ReadNumber<std::int32_t>(bytes, swap);
    case Field::UINT32: return ReadNumber<std::uint32_t>(bytes, swap);
    case Field::FLOAT32: return ReadNumber<float>(bytes, swap);
    case Field::FLOAT64: return ReadNumber<double>(bytes, swap);
    default: throw std::runtime_error("Unsupported PointField scalar datatype");
  }
}

bool HostBigEndian()
{
  const std::uint16_t value = 1;
  std::uint8_t byte;
  std::memcpy(&byte, &value, 1);
  return byte == 0;
}

class LivoxCdr
{
public:
  explicit LivoxCdr(const rmw_serialized_message_t & message)
  {
    if (!message.buffer || message.buffer_length < 4 || message.buffer[0] != 0 || message.buffer[1] > 1) {
      throw std::runtime_error("Livox CustomMsg must use plain CDR1 serialization");
    }
    // Alignment is relative to the payload after the CDR encapsulation.
    payload_ = message.buffer + 4;
    size_ = message.buffer_length - 4;
    swap_ = (message.buffer[1] == 0) != HostBigEndian();
  }

  std::size_t Remaining() const {return size_ - offset_;}
  bool SwapBytes() const {return swap_;}

  const std::uint8_t * Take(std::size_t bytes, std::size_t alignment = 1)
  {
    const auto padding = (alignment - offset_ % alignment) % alignment;
    if (padding > Remaining() || bytes > Remaining() - padding)
      throw std::runtime_error("Truncated Livox CustomMsg payload");
    offset_ += padding;
    const auto * data = payload_ + offset_;
    offset_ += bytes;
    return data;
  }

  std::uint32_t ReadUint32() {return ReadNumber<std::uint32_t>(Take(4, 4), swap_);}

private:
  const std::uint8_t * payload_{};
  std::size_t size_{}, offset_{};
  bool swap_{};
};

struct CloudHeader
{
  std::string frame;
  std::optional<std::int64_t> stamp;
};

CloudHeader ReadCloudHeader(LivoxCdr & cdr)
{
  const auto * stamp_bytes = cdr.Take(8, 4);
  const auto stamp = RosHeaderStampNs(ReadNumber<std::int32_t>(stamp_bytes,cdr.SwapBytes()),
    ReadNumber<std::uint32_t>(stamp_bytes+4,cdr.SwapBytes()));
  const auto size = cdr.ReadUint32();
  const auto * name = cdr.Take(size);
  if (!size || name[size-1] != 0) throw std::runtime_error("Invalid ROS point cloud frame ID");
  return {std::string(reinterpret_cast<const char *>(name),size-1),
    stamp && *stamp > 0 ? stamp : std::nullopt};
}

CloudHeader InspectCloudHeader(const rmw_serialized_message_t & message, PointFormat format)
{
  try {
    LivoxCdr cdr(message);
    return ReadCloudHeader(cdr);
  } catch (const std::runtime_error &) {
    if (format != PointFormat::PointCloud2) return {};
    try {
      PointCloud cloud;
      Deserialize(message,cloud);
      const auto stamp = RosHeaderStampNs(cloud.header.stamp.sec, cloud.header.stamp.nanosec);
      return {cloud.header.frame_id, stamp && *stamp > 0 ? stamp : std::nullopt};
    } catch (const std::exception &) {return {};}
  }
}

FrameData DecodeLivoxCloud(const rmw_serialized_message_t & message, bool preserve_source_intensity)
{
  // Layout defined by Livox-SDK/livox_ros_driver2 CustomMsg and CustomPoint.
  // Read XYZ and reflectivity directly from the bag without a driver dependency.
  LivoxCdr cdr(message);
  const bool swap = cdr.SwapBytes();
  auto header = ReadCloudHeader(cdr);
  cdr.Take(8, 8); // timebase
  const auto point_num = cdr.ReadUint32();
  cdr.Take(4); // lidar_id and reserved bytes
  const std::size_t count = cdr.ReadUint32();
  if (point_num != count) throw std::runtime_error("Livox CustomMsg point counts disagree");

  // offset_time, XYZ, reflectivity, tag and line. CDR pads only before the
  // next point's 4-byte offset_time, so the last point needs just 19 bytes.
  constexpr std::size_t stride = 20, point_bytes = 19;
  FrameData frame;
  frame.acquisition_timestamp_ns = header.stamp;
  if (count > frame.points.max_size() ||
    (count && (cdr.Remaining() < point_bytes || (count - 1) > (cdr.Remaining() - point_bytes) / stride)))
  {
    throw std::runtime_error("Truncated or oversized Livox CustomMsg point array");
  }
  const auto * points = cdr.Take(count ? (count - 1) * stride + point_bytes : 0);
  frame.frame_id = std::move(header.frame);
  frame.points.reserve(count);
  std::shared_ptr<std::vector<float>> original;
  if (preserve_source_intensity && count) {
    original = std::make_shared<std::vector<float>>();
    original->reserve(count);
  }
  for (std::size_t i = 0; i < count; ++i) {
    const auto * point = points + i * stride;
    const KittiPoint decoded{ReadNumber<float>(point + 4, swap), ReadNumber<float>(point + 8, swap),
      ReadNumber<float>(point + 12, swap), static_cast<float>(point[16])};
    if (std::isfinite(decoded.x) && std::isfinite(decoded.y) && std::isfinite(decoded.z)) {
      if (original) original->push_back(decoded.intensity);
      frame.points.push_back(decoded);
    }
  }
  frame.source_intensities = std::move(original);
  return frame;
}

void NormalizeLivoxImuAcceleration(std::vector<lidar_viewer::ImuObservation> & observations)
{
  // Livox Driver2 forwards acceleration in g from the sensor. Confirm the
  // units from the recording, since some publishers already convert to SI.
  constexpr double gravity = 9.80665;
  std::size_t valid = 0, near_one_g = 0;
  for (const auto & sample : observations) {
    if (!sample.acceleration_valid) continue;
    const auto & gyro = sample.angular_velocity;
    const double turn_rate = std::hypot(gyro.x, gyro.y, gyro.z);
    // Use stationary samples to distinguish units, as in gravity estimation.
    const bool gyro_usable = sample.gyro_valid && turn_rate < 20;
    if (gyro_usable && turn_rate >= .35) continue;
    const auto & acceleration = sample.acceleration;
    const double magnitude = std::hypot(acceleration.x, acceleration.y, acceleration.z);
    if (!std::isfinite(magnitude)) continue;
    ++valid;
    if (std::abs(magnitude - 1) < 1.5 / gravity) ++near_one_g;
  }
  if (near_one_g <= valid / 2) return;
  for (auto & sample : observations) {
    auto & acceleration = sample.acceleration;
    acceleration.x *= gravity;
    acceleration.y *= gravity;
    acceleration.z *= gravity;
  }
}

void BuildBagImuTimelines(lidar_viewer::ImuTimeline & timeline,
  std::vector<lidar_viewer::ImuObservation> & observations)
{
  const auto earlier = [](const auto & a, const auto & b) { return a.timestamp_ns < b.timestamp_ns; };
  if (!std::is_sorted(observations.begin(), observations.end(), earlier))
    std::stable_sort(observations.begin(), observations.end(), earlier);
  timeline.received_timestamps.reserve(observations.size());
  for (const auto & sample : observations) timeline.received_timestamps.push_back(sample.timestamp_ns);
  timeline.samples = lidar_viewer::EstimateImuGravity(observations);

  observations.erase(std::remove_if(observations.begin(), observations.end(), [](const auto & sample) {
    return !sample.acquisition_timestamp_ns || *sample.acquisition_timestamp_ns == 0;
  }), observations.end());
  if (observations.size() < 2) return;
  auto & clock = timeline.acquisition;
  clock.references_by_receipt.reserve(observations.size());
  for (auto & sample : observations) {
    clock.references_by_receipt.push_back({sample.timestamp_ns, *sample.acquisition_timestamp_ns});
    sample.timestamp_ns = *sample.acquisition_timestamp_ns;
  }
  // Delivery bursts may reorder IMU samples. Integrate on the original time
  // axis, with a deterministic choice of the first record at duplicate stamps.
  if (!std::is_sorted(observations.begin(), observations.end(), earlier))
    std::stable_sort(observations.begin(), observations.end(), earlier);
  observations.erase(std::unique(observations.begin(), observations.end(), [](const auto & a, const auto & b) {
    return a.timestamp_ns == b.timestamp_ns;
  }), observations.end());
  if (observations.size() < 2) {
    clock = {};
    return;
  }
  clock.timestamps.reserve(observations.size());
  for (const auto & sample : observations) clock.timestamps.push_back(sample.timestamp_ns);
  clock.samples = lidar_viewer::EstimateImuGravity(observations);
}

struct ReaderCache
{
  struct Cursor
  {
    std::int64_t timestamp;
    std::size_t duplicate;
  };
  PointFormat format{PointFormat::PointCloud2};
  std::unique_ptr<rosbag2_cpp::Reader> reader;
  std::optional<Cursor> last;
};
}  // namespace

FrameData DecodePointCloud2(const PointCloud & cloud, bool preserve_source_intensity)
{
  FrameData frame;
  frame.frame_id = cloud.header.frame_id;
  frame.timestamp_ns = RosHeaderStampNs(cloud.header.stamp.sec, cloud.header.stamp.nanosec);
  if (frame.timestamp_ns && *frame.timestamp_ns > 0) frame.acquisition_timestamp_ns = frame.timestamp_ns;
  const std::uint64_t count = static_cast<std::uint64_t>(cloud.width) * cloud.height;
  if (count == 0) {
    frame.has_source_intensity = false;
    return frame;
  }
  const std::uint64_t packed_row = static_cast<std::uint64_t>(cloud.width) * cloud.point_step;
  const std::uint64_t required_bytes = static_cast<std::uint64_t>(cloud.row_step) * cloud.height;
  if (cloud.point_step == 0 || packed_row > cloud.row_step || required_bytes > cloud.data.size()) {
    throw std::runtime_error("Truncated or inconsistent PointCloud2 point_step/row_step/data layout");
  }
  const Field * x = FindField(cloud, "x", true);
  const Field * y = FindField(cloud, "y", true);
  const Field * z = FindField(cloud, "z", true);
  const Field * intensity = FindField(cloud, "intensity", false);
  if (!intensity) {
    intensity = FindField(cloud, "reflectivity", false);
  }
  frame.has_source_intensity = intensity != nullptr;
  if (count > frame.points.max_size()) {
    throw std::runtime_error("PointCloud2 point count exceeds addressable memory");
  }
  frame.points.reserve(static_cast<std::size_t>(count));
  std::shared_ptr<std::vector<float>> original;
  if (intensity && preserve_source_intensity) {
    original = std::make_shared<std::vector<float>>();
    original->reserve(static_cast<std::size_t>(count));
  }
  const bool swap = cloud.is_bigendian != HostBigEndian();
  for (std::uint32_t row = 0; row < cloud.height; ++row) {
    const auto * row_data = cloud.data.data() + static_cast<std::size_t>(row) * cloud.row_step;
    for (std::uint32_t column = 0; column < cloud.width; ++column) {
      const auto * point = row_data + static_cast<std::size_t>(column) * cloud.point_step;
      KittiPoint decoded{
        static_cast<float>(ReadScalar(point, *x, swap)),
        static_cast<float>(ReadScalar(point, *y, swap)),
        static_cast<float>(ReadScalar(point, *z, swap)),
        intensity ? static_cast<float>(ReadScalar(point, *intensity, swap)) : 0.0f
      };
      if (!std::isfinite(decoded.x) || !std::isfinite(decoded.y) || !std::isfinite(decoded.z)) {
        continue;
      }
      if (original) original->push_back(decoded.intensity);
      if (!std::isfinite(decoded.intensity)) {
        decoded.intensity = 0.0f;
      }
      frame.points.push_back(decoded);
    }
  }
  frame.source_intensities = std::move(original);
  return frame;
}

namespace
{
struct IndexedCloud
{
  FrameHandle handle;
  CloudHeader header;
};

void AttachFusion(const std::vector<IndexedCloud> & primary, std::vector<IndexedCloud> & extra, std::size_t topic_index,
  std::vector<std::shared_ptr<lidar_viewer::BagScanFusion>> & combinations,
  const lidar_viewer::BagTransforms & transforms, lidar_viewer::InputLoadState * load)
{
  const auto hasStamp = [](const IndexedCloud & scan) {return scan.header.stamp.has_value();};
  const bool acquisition_clock = std::all_of(primary.begin(),primary.end(),hasStamp) &&
    std::all_of(extra.begin(),extra.end(),hasStamp);
  const auto times = [acquisition_clock](const auto & scans) {
    std::vector<std::int64_t> result;
    result.reserve(scans.size());
    for (const auto & scan : scans) {
      result.push_back(acquisition_clock ? *scan.header.stamp : scan.handle.bag_timestamp_ns);
    }
    return result;
  };
  const auto matches = lidar_viewer::PairBagTimes(times(primary),times(extra),50000000);
  const bool timed_tf = transforms.HasTimedTransforms();
  std::string_view previous_source, previous_target;
  std::optional<lidar_viewer::BagTransform> fixed_alignment;
  for (std::size_t i = 0; i < matches.size(); ++i) {
    if (load && i%256 == 0) load->CheckCancelled();
    auto & fusion = *combinations[i];
    if (!matches[i]) {
      fusion.unavailable.push_back({topic_index,lidar_viewer::BagScanFusion::Reason::NoPairedScan});
      continue;
    }
    auto & scan = extra[*matches[i]];
    const auto & reference = primary[i].header;
    if (!timed_tf && (scan.header.frame != previous_source || reference.frame != previous_target)) {
      previous_source = scan.header.frame;
      previous_target = reference.frame;
      fixed_alignment = transforms.Find(scan.header.frame,reference.frame,std::nullopt);
    }
    const auto transform = timed_tf ? transforms.Match(scan.header.frame,reference.frame,
      scan.header.stamp,reference.stamp) : fixed_alignment;
    if (!transform) {
      fusion.unavailable.push_back({topic_index,lidar_viewer::BagScanFusion::Reason::MissingTf});
      continue;
    }
    fusion.aligned.push_back({std::move(scan.handle),*transform});
  }
}
}  // namespace

std::vector<BagPointTopic> ReadBagPointTopics(const fs::path & input)
{
  rosbag2_cpp::Reader reader;
  OpenReader(reader, BagPath(input));
  std::vector<BagPointTopic> topics;
  for (const auto & entry : reader.get_metadata().topics_with_message_count) {
    const auto & metadata = entry.topic_metadata;
    if (metadata.serialization_format == "cdr" && FormatFor(metadata.type)) {
      topics.push_back({metadata.name,metadata.type,entry.message_count});
    }
  }
  std::sort(topics.begin(),topics.end(),[](const auto & a,const auto & b) {return a.name<b.name;});
  return topics;
}

static std::vector<FrameHandle> IndexBag(const fs::path & input, const std::string & requested_topic,
  const std::vector<std::string> & extra_topics, const std::string & requested_imu, lidar_viewer::InputLoadState * load)
{
  if (load) load->Stage(lidar_viewer::InputLoadStage::Opening);
  const fs::path path = BagPath(input);
  const auto recording_name = path.filename().string();
  rosbag2_cpp::Reader reader;
  OpenReader(reader, path);
  const auto point_topic = ChooseTopic(reader, requested_topic);
  const auto & topic = point_topic.name;
  std::unordered_map<std::string,PointFormat> point_formats{{topic,point_topic.format}};
  auto imu = std::make_shared<lidar_viewer::ImuTimeline>();
  std::unordered_map<std::string, std::uint64_t> counts;
  for (const auto & entry : reader.get_metadata().topics_with_message_count)
    counts[entry.topic_metadata.name] = entry.message_count;
  std::vector<std::string> imu_topics;
  std::string static_tf_topic, dynamic_tf_topic;
  for (const auto & entry : reader.get_all_topics_and_types()) {
    if (entry.serialization_format != "cdr" || counts[entry.name] == 0) continue;
    if (entry.type == "sensor_msgs/msg/Imu") imu_topics.push_back(entry.name);
    if (entry.name == "/tf_static" && entry.type == "tf2_msgs/msg/TFMessage") static_tf_topic = entry.name;
    if (entry.name == "/tf" && entry.type == "tf2_msgs/msg/TFMessage") dynamic_tf_topic = entry.name;
  }
  std::sort(imu_topics.begin(), imu_topics.end());
  if (!requested_imu.empty()) {
    if (std::find(imu_topics.begin(), imu_topics.end(), requested_imu) == imu_topics.end())
      throw std::runtime_error("No nonempty CDR IMU topic: " + requested_imu);
    imu->topic = requested_imu;
  } else if (!imu_topics.empty()) {
    // This adapter explicitly flags the VN100's unavailable attitude, unlike
    // the raw driver which publishes a placeholder identity quaternion.
    const auto vn100 = std::find(imu_topics.begin(), imu_topics.end(), "/vn100/imu/data_ned");
    imu->topic = vn100 == imu_topics.end() ? imu_topics.front() : *vn100;
  }
  rosbag2_storage::StorageFilter filter;
  filter.topics = {topic};
  for (const auto & name : extra_topics) {
    const auto selected = ChooseTopic(reader,name);
    if (point_formats.emplace(name,selected.format).second) filter.topics.push_back(name);
  }
  const bool fuse = point_formats.size() > 1;
  const auto selected_topics = fuse ? std::make_shared<const std::vector<std::string>>(filter.topics) : nullptr;
  if (!imu->topic.empty()) filter.topics.push_back(imu->topic);
#ifdef LIDAR_VIEWER_HAS_STATIC_TF
  if (!static_tf_topic.empty()) filter.topics.push_back(static_tf_topic);
  if (fuse && !dynamic_tf_topic.empty()) filter.topics.push_back(dynamic_tf_topic);
#endif
  reader.set_filter(filter);
  lidar_viewer::InputLoadProgress progress;
  progress.stage=lidar_viewer::InputLoadStage::Indexing;
  progress.total_frames=counts[topic];
  for (const auto & selected : filter.topics) progress.total_messages+=counts[selected];
  if (load) load->Publish(progress);
  auto next_progress=std::chrono::steady_clock::now();
  std::vector<lidar_viewer::ImuObservation> observations;
  bool inconsistent_imu_frame = false;
  std::size_t malformed_imu_records = 0;
  std::unordered_map<std::string,std::vector<IndexedCloud>> clouds;
  lidar_viewer::BagTransforms transforms;
  std::unordered_map<std::string,std::unordered_map<std::int64_t,std::size_t>> duplicates;
  std::cout << "Indexing ROS 2 bag " << path << " topic " << topic
            << " (messages remain on disk)..." << std::endl;
  while (reader.has_next()) {
    if (load) load->CheckCancelled();
    if (load && std::chrono::steady_clock::now()>=next_progress) {
      load->Publish(progress);
      next_progress=std::chrono::steady_clock::now()+std::chrono::milliseconds(80);
    }
    const auto message = reader.read_next();
    ++progress.messages;
    if (message->topic_name == imu->topic && !imu->topic.empty()) {
      try {
        sensor_msgs::msg::Imu sample;
        Deserialize(*message->serialized_data,sample);
        if (imu->frame_id.empty()) imu->frame_id = sample.header.frame_id;
        if (imu->frame_id != sample.header.frame_id || sample.header.frame_id.empty()) inconsistent_imu_frame = true;
        lidar_viewer::ImuObservation observation;
        observation.timestamp_ns = message->recv_timestamp;
        observation.acquisition_timestamp_ns = RosHeaderStampNs(sample.header.stamp.sec, sample.header.stamp.nanosec);
        observation.acceleration = {sample.linear_acceleration.x, sample.linear_acceleration.y, sample.linear_acceleration.z};
        observation.angular_velocity = {sample.angular_velocity.x, sample.angular_velocity.y, sample.angular_velocity.z};
        observation.orientation = {sample.orientation.x, sample.orientation.y, sample.orientation.z, sample.orientation.w};
        observation.acceleration_valid = sample.linear_acceleration_covariance[0] >= 0;
        observation.gyro_valid = sample.angular_velocity_covariance[0] >= 0;
        observation.orientation_valid = sample.orientation_covariance[0] >= 0;
        observation.world_ned = sample.header.frame_id.find("_ned") != std::string::npos;
        observations.push_back(observation);
        ++progress.imu_samples;
      } catch (const std::exception &) { ++malformed_imu_records; }
      continue;
    }
#ifdef LIDAR_VIEWER_HAS_STATIC_TF
    if (message->topic_name == static_tf_topic || (fuse && message->topic_name == dynamic_tf_topic)) {
      try {
        tf2_msgs::msg::TFMessage recorded_tf;
        Deserialize(*message->serialized_data,recorded_tf);
        const bool is_static = message->topic_name == static_tf_topic;
        for (const auto & transform : recorded_tf.transforms) {
          const auto & q = transform.transform.rotation;
          if (is_static) imu->static_rotations.push_back({transform.header.frame_id, transform.child_frame_id, {q.x, q.y, q.z, q.w}});
          if (fuse) {
            const auto stamp = RosHeaderStampNs(transform.header.stamp.sec,transform.header.stamp.nanosec);
            const auto & t = transform.transform.translation;
            if (is_static || (stamp && *stamp > 0)) {
              transforms.Add(transform.header.frame_id,transform.child_frame_id,{{q.x,q.y,q.z,q.w},{t.x,t.y,t.z}},
                is_static ? std::nullopt : stamp);
            }
          }
        }
      } catch (const std::exception &) { /* An invalid optional TF never prevents reading LiDAR. */ }
      continue;
    }
#endif
    const auto format = point_formats.find(message->topic_name);
    if (format == point_formats.end()) continue;
    auto & scans = clouds[message->topic_name];
    FrameHandle handle;
    handle.path = path;
    handle.format = InputFormat::Ros2Bag;
    handle.bag_topic = message->topic_name;
    handle.bag_timestamp_ns = message->recv_timestamp;
    handle.bag_duplicate_index = duplicates[handle.bag_topic][handle.bag_timestamp_ns]++;
    std::ostringstream label;
    label << recording_name << " #" << std::setw(6) << std::setfill('0') << scans.size();
    handle.label = label.str();
    scans.push_back({std::move(handle), fuse ? InspectCloudHeader(*message->serialized_data,format->second) : CloudHeader{}});
    if (message->topic_name == topic) {
      progress.frames=scans.size();
      if (scans.size()%1000 == 0) std::cout << "  indexed " << scans.size() << " point-cloud frames" << std::endl;
    }
  }
  // Readers are configured for receipt order. Keep the primary timeline independent of secondary stamps.
  auto & primary = clouds[topic];
  if (primary.empty()) {
    throw std::runtime_error("Bag topic has no point-cloud messages: " + topic);
  }
  progress.stage=lidar_viewer::InputLoadStage::PreparingImu;
  if (load) load->Publish(progress);
  const auto by_receipt = [](const IndexedCloud & a, const IndexedCloud & b) {
    return a.handle.bag_timestamp_ns < b.handle.bag_timestamp_ns;
  };
  if (!std::is_sorted(primary.begin(),primary.end(),by_receipt)) std::stable_sort(primary.begin(),primary.end(),by_receipt);
  if (fuse) {
    transforms.Sort();
    std::vector<std::shared_ptr<lidar_viewer::BagScanFusion>> combinations;
    combinations.reserve(primary.size());
    for (std::size_t i=0;i<primary.size();++i) {
      auto combination = std::make_shared<lidar_viewer::BagScanFusion>();
      combination->topics = selected_topics;
      combinations.push_back(std::move(combination));
    }
    for (std::size_t i=1;i<selected_topics->size();++i) {
      AttachFusion(primary,clouds[(*selected_topics)[i]],i,combinations,transforms,load);
    }
    for (std::size_t i=0;i<primary.size();++i) primary[i].handle.bag_fusion=std::move(combinations[i]);
  }
  if (inconsistent_imu_frame) imu->status = "IMU frame_id is empty or changes within this bag";
  else {
    // These sensor-family-1 recordings contain a placeholder attitude with
    // zero covariance. Preserve genuine VN100 attitude when it is present.
    if (imu->topic == "/vn100/vectornav_driver_node/imu/data" && imu->frame_id == "vn100_link_ned" &&
      !observations.empty() && std::all_of(observations.begin(), observations.end(), [](const auto & sample) {
        return std::abs(sample.orientation.x) < 1e-8 && std::abs(sample.orientation.y) < 1e-8 &&
          std::abs(sample.orientation.z) < 1e-8 && std::abs(std::abs(sample.orientation.w) - 1) < 1e-8;
      })) {
      for (auto & sample : observations) sample.orientation_valid = false;
    }
    if (point_topic.format == PointFormat::Livox && imu->frame_id == "livox_frame" &&
      (imu->topic == "/livox/imu" || imu->topic.rfind("/livox/imu_", 0) == 0))
    {
      NormalizeLivoxImuAcceleration(observations);
    }
    BuildBagImuTimelines(*imu, observations);
    imu->status = imu->topic.empty() ? "No IMU topic recorded" : "No reliable IMU gravity estimate";
  }
  if (load) load->CheckCancelled();
  std::vector<FrameHandle> frames;
  frames.reserve(primary.size());
  for (auto & scan : primary) {
    scan.handle.imu_timeline = imu;
    frames.push_back(std::move(scan.handle));
  }
  if (!imu->topic.empty()) std::cout << "IMU: " << imu->topic << " | " << imu->samples.size()
    << " receipt-time gravity samples | " << imu->acquisition.samples.size() << " acquisition-time gravity samples | "
    << malformed_imu_records << " malformed records skipped\n";
  std::cout << "Indexed " << frames.size() << " frames; no coordinate, clock, or intensity conversion applied."
            << std::endl;
  return frames;
}

std::vector<FrameHandle> ResolveBagFrames(const fs::path & input, const std::string & requested_topic,
  const std::string & requested_imu, lidar_viewer::InputLoadState * load)
{
  return IndexBag(input,requested_topic,{},requested_imu,load);
}

std::vector<FrameHandle> ResolveBagFusion(const fs::path & input, const std::vector<std::string> & topics,
  const std::string & requested_imu, lidar_viewer::InputLoadState * load)
{
  if (topics.empty() || topics.front().empty()) throw std::invalid_argument("Select a reference point-cloud topic");
  return IndexBag(input,topics.front(),std::vector<std::string>(topics.begin()+1,topics.end()),requested_imu,load);
}

static FrameData ReadBagFrame(const fs::path & path, const FrameHandle & handle, ReaderCache & cache,
  PointCloud & scratch, bool preserve_source_intensity)
{
  if (!cache.reader) {
    auto reader = std::make_unique<rosbag2_cpp::Reader>();
    OpenReader(*reader, path);
    const auto topic = ChooseTopic(*reader, handle.bag_topic);
    FilterTopic(*reader, topic.name);
    cache.format = topic.format;
    cache.reader = std::move(reader);
  }
  const auto target_time = handle.bag_timestamp_ns;
  const auto previous = std::exchange(cache.last, std::nullopt);
  const bool same_time = previous && previous->timestamp == target_time;
  // Continue a short forward read in the current storage chunk. A jump,
  // reread, or backward step needs an exact seek from duplicate zero.
  const bool advance = previous && (same_time ? previous->duplicate < handle.bag_duplicate_index :
    target_time > previous->timestamp && lidar_viewer::TimestampDistanceNs(target_time,previous->timestamp) <= 500000000);
  if (!advance) cache.reader->seek(target_time);
  std::size_t duplicate = 0;
  if (advance && same_time) duplicate = previous->duplicate+1;
  while (cache.reader->has_next()) {
    const auto message = cache.reader->read_next();
    if (message->topic_name != handle.bag_topic || message->recv_timestamp < target_time) {
      continue;
    }
    if (message->recv_timestamp != target_time) {
      break;
    }
    if (duplicate++ != handle.bag_duplicate_index) {
      continue;
    }
    FrameData frame;
    if (cache.format == PointFormat::Livox) {
      frame = DecodeLivoxCloud(*message->serialized_data, preserve_source_intensity);
    } else {
      Deserialize(*message->serialized_data,scratch);
      frame = DecodePointCloud2(scratch,preserve_source_intensity);
    }
    frame.timestamp_ns=target_time;
    if (handle.imu_timeline)
      frame.imu = lidar_viewer::MatchFrameImu(*handle.imu_timeline, handle.bag_timestamp_ns, frame.frame_id,
        50000000, frame.acquisition_timestamp_ns);
    cache.last = ReaderCache::Cursor{target_time,handle.bag_duplicate_index};
    return frame;
  }
  throw std::runtime_error("Indexed bag frame is missing; input bag may have changed: " + handle.label);
}

namespace
{
struct BagReaders
{
  fs::path source, path;
  std::unordered_map<std::string,ReaderCache> topics;
  PointCloud scratch;
};

void AppendAlignedPoints(FrameData & frame, const FrameData & cloud, const lidar_viewer::BagTransform & transform,
  std::vector<float> * intensities)
{
  const auto x = lidar_viewer::RotateImuVector(transform.rotation,{1,0,0});
  const auto y = lidar_viewer::RotateImuVector(transform.rotation,{0,1,0});
  const auto z = lidar_viewer::RotateImuVector(transform.rotation,{0,0,1});
  const auto & t = transform.translation;
  const auto unavailable = std::numeric_limits<float>::quiet_NaN();
  const auto * original = cloud.source_intensities.get();
  for (std::size_t i = 0; i < cloud.points.size(); ++i) {
    const auto & p = cloud.points[i];
    const KittiPoint point{
      static_cast<float>(x.x*p.x + y.x*p.y + z.x*p.z + t.x),
      static_cast<float>(x.y*p.x + y.y*p.y + z.y*p.z + t.y),
      static_cast<float>(x.z*p.x + y.z*p.y + z.z*p.z + t.z),p.intensity};
    if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) continue;
    frame.points.push_back(point);
    if (intensities) intensities->push_back(original ? (*original)[i] : unavailable);
  }
}

FrameData ReadAlignedBagFrame(const FrameHandle & handle, BagReaders & readers, bool preserve_source_intensity)
{
  if (readers.source != handle.path) {
    const auto path = BagPath(handle.path);
    readers.topics.clear();
    readers.path = path;
    readers.source = handle.path;
  }
  auto frame = ReadBagFrame(readers.path,handle,readers.topics[handle.bag_topic],readers.scratch,preserve_source_intensity);
  if (!handle.bag_fusion || handle.bag_fusion->aligned.empty()) return frame;

  std::shared_ptr<std::vector<float>> intensities;
  if (preserve_source_intensity) {
    intensities = frame.source_intensities ? std::make_shared<std::vector<float>>(*frame.source_intensities) :
      std::make_shared<std::vector<float>>(frame.points.size(),std::numeric_limits<float>::quiet_NaN());
  }
  for (const auto & contribution : handle.bag_fusion->aligned) {
    const auto & part = contribution.handle;
    std::optional<FrameData> cloud;
    try {
      cloud = ReadBagFrame(readers.path,part,readers.topics[part.bag_topic],readers.scratch,preserve_source_intensity);
    } catch (const std::runtime_error & error) {
      frame.bag_read_issues.push_back({part.bag_topic,error.what()});
      continue;
    }
    frame.has_source_intensity |= cloud->has_source_intensity;
    AppendAlignedPoints(frame,*cloud,contribution.primary_from_sensor,intensities.get());
  }
  frame.source_intensities = std::move(intensities);
  return frame;
}
}  // namespace

FrameData LoadBagFrame(const FrameHandle & handle, bool independent_reader, bool preserve_source_intensity)
{
  // Readers are owned by the calling worker and close before ROS storage
  // plugins are torn down. Export and playback keep separate cursors.
  thread_local BagReaders playback;
  thread_local BagReaders independent;
  return ReadAlignedBagFrame(handle, independent_reader ? independent : playback, preserve_source_intensity);
}
#else
std::vector<BagPointTopic> ReadBagPointTopics(const fs::path &)
{
  return {};
}

std::vector<FrameHandle> ResolveBagFrames(const fs::path &, const std::string &, const std::string &,
  lidar_viewer::InputLoadState *)
{
  throw std::runtime_error(
    "ROS 2 bag support is not compiled. Source /opt/ros/jazzy/setup.bash and reconfigure CMake "
    "with ROS bag support enabled; .bin loading remains available without ROS.");
}

std::vector<FrameHandle> ResolveBagFusion(const fs::path & input, const std::vector<std::string> &,
  const std::string & imu_topic, lidar_viewer::InputLoadState * load)
{
  return ResolveBagFrames(input, "", imu_topic, load);
}

FrameData LoadBagFrame(const FrameHandle &, bool, bool)
{
  throw std::runtime_error("This viewer was built without ROS 2 bag support");
}
#endif
