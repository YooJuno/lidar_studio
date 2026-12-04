#include "lidar_viewer/bag_io.hpp"
#include "lidar_viewer/bag_alignment.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstring>
#include <future>
#include <fstream>
#include <iostream>
#include <limits>
#include <stdexcept>

#ifdef LIDAR_VIEWER_HAS_ROSBAG
#include <rclcpp/time.hpp>
#include <rosbag2_cpp/writer.hpp>
#include <sensor_msgs/msg/imu.hpp>
#ifdef LIDAR_VIEWER_HAS_STATIC_TF
#include <tf2_msgs/msg/tf_message.hpp>
#endif
#endif

namespace
{
void Check(bool condition, const std::string & message)
{
  if (!condition) {
    throw std::runtime_error(message);
  }
}

template<typename Function>
void Throws(Function function, const std::string & message)
{
  try {
    function();
  } catch (const std::exception &) {
    return;
  }
  throw std::runtime_error(message);
}

void TestSummaryDuration()
{
  const auto path=fs::temp_directory_path()/("lidar-summary-"+
    std::to_string(std::chrono::steady_clock::now().time_since_epoch().count())+".mcap");
  struct Cleanup {fs::path path;~Cleanup() {std::error_code ec;fs::remove(path,ec);}} cleanup{path};
  auto write=[&](std::uint64_t first,std::uint64_t last,std::uint64_t messages,bool summary) {
    const std::string magic("\x89MCAP0\r\n",8);
    std::ofstream file(path,std::ios::binary);
    auto number=[&](std::uint64_t value,int width=8) {
      for (int i=0;i<width;++i) file.put(static_cast<char>((value>>(8*i))&255));
    };
    file.write(magic.data(),8);file<<std::string(1024,'x');
    const auto start=static_cast<std::uint64_t>(file.tellp());
    file.put(0x0b);number(46);number(messages);number(0,2);
    for (int i=0;i<4;++i) number(0,4);
    number(first);number(last);number(0,4);
    file.put(0x02);number(20);number(summary ? start : 0);number(0);number(0,4);
    file.write(magic.data(),8);
  };
  write(5000000000ULL,125200000000ULL,2,true);
  Check(ReadBagDurationNs(path)==120200000000ULL,"MCAP summary timing is wrong");
  write(0,0,1,true);Check(ReadBagDurationNs(path)==0,"Single-frame MCAP lost valid zero duration");
  write(10,9,2,true);Check(!ReadBagDurationNs(path),"Reversed summary clocks accepted");
  write(0,0,0,true);Check(!ReadBagDurationNs(path),"No messages presented as a valid zero-length recording");
  write(1,100,2,false);Check(!ReadBagDurationNs(path),"Unindexed MCAP triggered a fallback scan");
  for (const auto offset : {1033,1096}) {
    write(1,100,2,true);
    std::fstream file(path,std::ios::binary|std::ios::in|std::ios::out);
    file.seekp(offset);for (int i=0;i<8;++i) file.put(static_cast<char>(255));file.close();
    Check(!ReadBagDurationNs(path),"Out-of-file summary offset or oversized record accepted");
  }
  std::ofstream(path,std::ios::binary)<<"truncated";
  Check(!ReadBagDurationNs(path),"Truncated MCAP timing accepted");
  fs::remove(path);Check(!ReadBagDurationNs(path),"Missing recording timing accepted");
}

void TestBagAlignment()
{
  const auto matches = lidar_viewer::PairBagTimes({100,20,80,101}, {87,100,21}, 8);
  Check(matches[0]==1 && matches[1]==2 && matches[2]==0 && !matches[3],
    "Bag synchronization did not sort or reused a secondary scan");
  const auto tied = lidar_viewer::PairBagTimes({100,100,110,120,130},{90,95,95,105,110,125},5);
  Check(tied[0]==2 && tied[1]==3 && tied[2]==4 && tied[3]==5 && !tied[4],
    "Ordered matching changed nearest-scan ties or duplicate identity");
  const auto minimum = std::numeric_limits<std::int64_t>::min();
  const auto maximum = std::numeric_limits<std::int64_t>::max();
  const auto extremes = lidar_viewer::PairBagTimes({maximum-2,maximum},{minimum,maximum-3,maximum-1},1);
  Check(extremes[0]==1 && extremes[1]==2 && !lidar_viewer::PairBagTimes({minimum},{maximum},maximum)[0],
    "Timestamp distance overflowed or lost nanosecond precision");
  lidar_viewer::BagTransforms tf;
  tf.Add("base","left",{{},{1,0,1}},{});
  tf.Add("base","right",{{},{100,0,1}},110);
  tf.Add("base","right",{{},{1,0,1}},10);
  tf.Add("base","right",{{},{3,0,1}},110);
  tf.Add("odom","base",{{},{0,0,0}},10);
  tf.Add("odom","base",{{},{2,0,0}},110);
  tf.Sort();
  const auto aligned = tf.Find("/right","left",60);
  Check(aligned && std::abs(aligned->Apply({0,0,0,.5f}).x-1.f) < 1e-5f,
    "Recorded TF did not interpolate across a chain");
  Check(!tf.Find("right","left",5) && !tf.Find("absent","left",60), "Missing TF was treated as an identity");
  const auto compensated = tf.Match("left","left",10,110);
  Check(compensated && std::abs(compensated->translation.x+2)<1e-5, "Paired scans lost their different odom poses");
  lidar_viewer::BagTransforms cycle;
  cycle.Add("a","b",{},std::nullopt);
  cycle.Add("b","a",{},std::nullopt);
  cycle.Sort();
  Check(!cycle.Find("a","b",std::nullopt),"Cyclic TF was accepted as a real alignment");
}

#ifdef LIDAR_VIEWER_HAS_ROSBAG
using Cloud = sensor_msgs::msg::PointCloud2;
using Field = sensor_msgs::msg::PointField;

Field MakeField(const char * name, std::uint32_t offset, std::uint8_t type)
{
  Field field;
  field.name = name;
  field.offset = offset;
  field.datatype = type;
  field.count = 1;
  return field;
}

template<typename T>
void Store(std::vector<std::uint8_t> & data, std::size_t offset, T value, bool big_endian = false)
{
  std::array<std::uint8_t, sizeof(T)> bytes{};
  std::memcpy(bytes.data(), &value, sizeof(T));
  const std::uint16_t probe = 1;
  std::uint8_t first;
  std::memcpy(&first, &probe, 1);
  if (big_endian != (first == 0)) {
    std::reverse(bytes.begin(), bytes.end());
  }
  std::copy(bytes.begin(), bytes.end(), data.begin() + static_cast<std::ptrdiff_t>(offset));
}

Cloud Xt32Cloud(std::uint32_t width = 2, std::uint32_t height = 1, std::uint32_t padding = 0)
{
  Cloud cloud;
  cloud.header.frame_id = "pandar_xt32";
  cloud.width = width;
  cloud.height = height;
  cloud.point_step = 26;
  cloud.row_step = width * cloud.point_step + padding;
  cloud.fields = {
    MakeField("x", 0, Field::FLOAT32), MakeField("y", 4, Field::FLOAT32),
    MakeField("z", 8, Field::FLOAT32), MakeField("intensity", 12, Field::FLOAT32),
    MakeField("ring", 16, Field::UINT16), MakeField("timestamp", 18, Field::FLOAT64)};
  cloud.data.resize(static_cast<std::size_t>(cloud.row_step) * height, 0x5A);
  for (std::uint32_t row = 0; row < height; ++row) {
    for (std::uint32_t column = 0; column < width; ++column) {
      const std::size_t base = static_cast<std::size_t>(row) * cloud.row_step + column * 26;
      const float number = static_cast<float>(row * width + column + 1);
      Store(cloud.data, base, number);
      Store(cloud.data, base + 4, number * 2);
      Store(cloud.data, base + 8, -number);
      Store(cloud.data, base + 12, number * 10);
      Store(cloud.data, base + 16, static_cast<std::uint16_t>(column));
      Store(cloud.data, base + 18, 1792730000.0 + number * .001);
    }
  }
  return cloud;
}

void TestPointTimestamps()
{
  auto cloud = Xt32Cloud();
  const auto unset = DecodePointCloud2(cloud);
  Check(unset.timestamp_ns == 0 && !unset.acquisition_timestamp_ns,
    "A default live PointCloud2 stamp must retain the legacy timestamp but not supply acquisition time");

  cloud.header.stamp.sec = 1700000000;
  cloud.header.stamp.nanosec = 987000000;
  const auto stamped = DecodePointCloud2(cloud);
  Check(stamped.timestamp_ns == 1700000000987000000LL && stamped.acquisition_timestamp_ns == stamped.timestamp_ns,
    "Live PointCloud2 decoding did not retain a valid header stamp");

  cloud.header.stamp.nanosec = 1000000000;
  const auto malformed = DecodePointCloud2(cloud);
  Check(!malformed.timestamp_ns && !malformed.acquisition_timestamp_ns,
    "Out-of-range PointCloud2 nanoseconds supplied a scan stamp");
  cloud.header.stamp.sec = -1;
  cloud.header.stamp.nanosec = 999999999;
  const auto negative = DecodePointCloud2(cloud);
  Check(!negative.timestamp_ns && !negative.acquisition_timestamp_ns,
    "Negative PointCloud2 seconds supplied a scan stamp");
}

void TestPointLayouts()
{
  const auto cloud = Xt32Cloud(2, 2, 7);
  const auto frame = DecodePointCloud2(cloud);
  Check(frame.points.size() == 4, "Organized rows/padding or unaligned 26-byte stride lost points");
  Check(frame.points[3].x == 4 && frame.points[3].y == 8 && frame.points[3].z == -4 &&
    frame.points[3].intensity == 40, "XYZI values changed during decoding");

  auto big = Xt32Cloud(1);
  big.is_bigendian = true;
  Store(big.data, 0, 1.25f, true);
  Store(big.data, 4, -2.5f, true);
  Store(big.data, 8, 3.75f, true);
  Store(big.data, 12, 44.0f, true);
  auto decoded = DecodePointCloud2(big);
  Check(decoded.points.size() == 1 && decoded.points[0].x == 1.25f &&
    decoded.points[0].y == -2.5f && decoded.points[0].intensity == 44, "Big-endian decoding failed");

  auto nonfinite = Xt32Cloud(3);
  Store(nonfinite.data, 0, std::numeric_limits<float>::quiet_NaN());
  Store(nonfinite.data, 26 + 12, std::numeric_limits<float>::infinity());
  decoded = DecodePointCloud2(nonfinite);
  Check(decoded.points.size() == 2 && decoded.points[0].x == 2 &&
    decoded.points[0].intensity == 0, "Nonfinite XYZ filtering or intensity fallback failed");
  decoded = DecodePointCloud2(nonfinite, true);
  Check(decoded.source_intensities && decoded.source_intensities->size() == 2 &&
    std::isinf(decoded.source_intensities->front()) && decoded.source_intensities->back() == 30 &&
    decoded.points.front().intensity == 0, "Raw PointCloud2 intensity lost XYZ alignment");

  auto no_intensity = Xt32Cloud(1);
  no_intensity.fields.erase(no_intensity.fields.begin() + 3);
  const auto absent = DecodePointCloud2(no_intensity, true);
  Check(absent.points[0].intensity == 0 && !absent.source_intensities && !absent.has_source_intensity,
    "PointCloud2 without an intensity field invented a raw channel");

  auto integer = Xt32Cloud(1);
  integer.fields[3] = MakeField("reflectivity", 12, Field::UINT16);
  Store(integer.data, 12, static_cast<std::uint16_t>(512));
  Check(DecodePointCloud2(integer).points[0].intensity == 512, "Integer reflectivity decoding failed");
  const auto reflectivity = DecodePointCloud2(integer, true);
  Check(reflectivity.source_intensities && reflectivity.source_intensities->front() == 512,
    "Raw PointCloud2 reflectivity was lost");

  auto doubles = Xt32Cloud(1);
  doubles.point_step = 40;
  doubles.row_step = 40;
  doubles.data.resize(40);
  doubles.fields = {MakeField("x", 1, Field::FLOAT64), MakeField("y", 9, Field::FLOAT64),
    MakeField("z", 17, Field::FLOAT64), MakeField("intensity", 25, Field::FLOAT64)};
  Store(doubles.data, 1, 1.125);
  Store(doubles.data, 9, -2.25);
  Store(doubles.data, 17, 3.5);
  Store(doubles.data, 25, 5.125);
  Check(DecodePointCloud2(doubles).points[0].intensity == 5.125f, "Unaligned float64 scalar decoding failed");

  Cloud empty;
  Check(DecodePointCloud2(empty).points.empty(), "Empty cloud should be allowed");
}

void TestMalformedLayouts()
{
  auto cloud = Xt32Cloud();
  cloud.data.pop_back();
  Throws([&] {DecodePointCloud2(cloud);}, "Truncated data accepted");
  cloud = Xt32Cloud(); cloud.row_step = 1;
  Throws([&] {DecodePointCloud2(cloud);}, "Undersized row accepted");
  cloud = Xt32Cloud(); cloud.point_step = 0;
  Throws([&] {DecodePointCloud2(cloud);}, "Zero point stride accepted");
  cloud = Xt32Cloud(); cloud.fields[0].offset = 25;
  Throws([&] {DecodePointCloud2(cloud);}, "Out-of-point field accepted");
  cloud = Xt32Cloud(); cloud.fields.erase(cloud.fields.begin());
  Throws([&] {DecodePointCloud2(cloud);}, "Missing XYZ accepted");
  cloud = Xt32Cloud(); cloud.fields.push_back(cloud.fields.front());
  Throws([&] {DecodePointCloud2(cloud);}, "Duplicate X accepted");
  cloud = Xt32Cloud(); cloud.fields.front().datatype = 99;
  Throws([&] {DecodePointCloud2(cloud);}, "Unknown datatype accepted");
  cloud = Xt32Cloud(); cloud.fields.front().count = 3;
  Throws([&] {DecodePointCloud2(cloud);}, "Nonscalar X accepted");
}

constexpr const char * kLivoxTopic = "/livox/lidar";
constexpr const char * kLivoxType = "livox_ros_driver2/msg/CustomMsg";

std::vector<std::uint8_t> LivoxRecord(const std::vector<KittiPoint> & points, bool big_endian = false,
  const std::string & frame_id = "livox_frame")
{
  std::vector<std::uint8_t> data{0, static_cast<std::uint8_t>(big_endian ? 0 : 1), 0, 0};
  const auto append = [&](auto value) {
    const auto alignment = sizeof(value);
    const auto padding = (alignment - (data.size() - 4) % alignment) % alignment;
    const auto offset = data.size() + padding;
    data.resize(offset + sizeof(value), 0x5a);
    Store(data, offset, value, big_endian);
  };
  append(std::int32_t{1700000000});
  append(std::uint32_t{987000000});
  append(static_cast<std::uint32_t>(frame_id.size() + 1));
  data.insert(data.end(), frame_id.begin(), frame_id.end());
  data.push_back(0);
  append(std::uint64_t{1700000000987000000});
  append(static_cast<std::uint32_t>(points.size()));
  data.insert(data.end(), {42, 0, 0, 0});
  append(static_cast<std::uint32_t>(points.size()));
  for (const auto & point : points) {
    append(std::uint32_t{1000000});
    append(point.x);
    append(point.y);
    append(point.z);
    data.insert(data.end(), {static_cast<std::uint8_t>(point.intensity), 0x10, 2});
  }
  return data;
}

void WriteLivox(rosbag2_cpp::Writer & writer, const std::vector<std::uint8_t> & data, std::int64_t time)
{
  auto serialized = std::make_shared<rclcpp::SerializedMessage>(data.size());
  auto & message = serialized->get_rcl_serialized_message();
  std::memcpy(message.buffer, data.data(), data.size());
  message.buffer_length = data.size();
  writer.write(std::move(serialized), kLivoxTopic, kLivoxType, rclcpp::Time(time));
}

void TestLivoxStorage(bool acceleration_in_g)
{
  const auto nonce = std::chrono::steady_clock::now().time_since_epoch().count();
  const fs::path folder = fs::temp_directory_path() / ("lidar-livox-bag-" + std::to_string(nonce));
  struct Cleanup {fs::path path;~Cleanup() {std::error_code ec;fs::remove_all(path,ec);}} cleanup{folder};
  {
    rosbag2_cpp::Writer writer;
    rosbag2_storage::StorageOptions options;
    options.uri = folder.string();
    options.storage_id = "sqlite3";
    writer.open(options);
    WriteLivox(writer, LivoxRecord({{1.25f, -2.5f, 3.75f, 255},
      {std::numeric_limits<float>::quiet_NaN(), 2, 3, 8}, {10, 11, 12, 41}}), 1000000);
    const auto big = LivoxRecord({{-4.5f, .25f, 8, 128}}, true, "livox_sensor");
    WriteLivox(writer, big, 1000000);
    sensor_msgs::msg::Imu imu;
    imu.header.frame_id = "livox_frame";
    imu.orientation_covariance[0] = -1;
    const double gravity = acceleration_in_g ? 1. : 9.80665;
    imu.linear_acceleration.x = .6 * gravity;
    imu.linear_acceleration.z = .8 * gravity;
    if (acceleration_in_g) imu.angular_velocity.y = 30; // Unusable gyro leaves acceleration available.
    writer.write(imu, "/livox/imu", rclcpp::Time(0));
    writer.write(imu, "/livox/imu", rclcpp::Time(2000000));
    writer.write(imu, "/livox/imu", rclcpp::Time(4000000));
    // Motion dominates this recording. Infer units from the quiet segment.
    imu.angular_velocity.y = 1;
    imu.linear_acceleration.x = 2 * gravity;
    imu.linear_acceleration.z = 0;
    for (const std::int64_t time : {11000000, 12000000, 13000000, 14000000})
      writer.write(imu, "/livox/imu", rclcpp::Time(time));

    auto bad = big;
    bad.pop_back();
    WriteLivox(writer, bad, 5000000);
    bad = big;
    bad[1] = 7; // XCDR2 uses a different data layout.
    WriteLivox(writer, bad, 6000000);
    bad = big;
    Store(bad, 12, std::numeric_limits<std::uint32_t>::max(), true);
    WriteLivox(writer, bad, 7000000);
    // A single final point takes 19 bytes, preceded by the 4-byte array
    // length and, 8 bytes before that, the declared point count.
    const auto sequence_length = big.size() - 19 - 4;
    bad = big;
    Store(bad, sequence_length, std::uint32_t{2}, true);
    WriteLivox(writer, bad, 8000000);
    Store(bad, sequence_length, std::numeric_limits<std::uint32_t>::max(), true);
    Store(bad, sequence_length - 8, std::numeric_limits<std::uint32_t>::max(), true);
    WriteLivox(writer, bad, 9000000);
    auto empty = LivoxRecord({});
    Store(empty, 4, std::int32_t{0});
    Store(empty, 8, std::uint32_t{0});
    WriteLivox(writer, empty, 10000000);
    writer.close();
  }

  const auto handles = ResolveBagFrames(folder, "");
  Check(handles.size() == 8 && handles[0].bag_topic == kLivoxTopic,
    "A sole Livox topic was not automatically selected or indexed");
  const auto big = LoadBagFrame(handles[1], true);
  Check(big.frame_id == "livox_sensor" && big.points.size() == 1 && big.points[0].x == -4.5f && big.points[0].y == .25f &&
    big.points[0].z == 8 && big.points[0].intensity == 128,
    "Big-endian Livox frame or independent seek decoded incorrectly");
  Check(big.acquisition_timestamp_ns == 1700000000987000000LL, "Big-endian Livox header stamp changed");
  const auto little = LoadBagFrame(handles[0]);
  Check(little.points.size() == 2 && little.points[0].x == 1.25f && little.points[0].y == -2.5f &&
    little.points[0].z == 3.75f && little.points[0].intensity == 255 &&
    little.points[1].x == 10 && little.points[1].intensity == 41,
    "Livox frame lost XYZ/reflectivity, sequence padding or nonfinite filtering");
  Check(little.timestamp_ns == 1000000 && little.frame_id == "livox_frame" && little.imu &&
    little.imu->up && little.imu->topic == "/livox/imu" &&
    little.imu->source == lidar_viewer::ImuGravitySource::AccelGyro &&
    std::abs(little.imu->up->x - .6) < 1e-6 && std::abs(little.imu->up->z - .8) < 1e-6,
    "Livox playback lost the bag timestamp, frame ID or IMU pairing");
  Check(little.acquisition_timestamp_ns == 1700000000987000000LL,
    "Little-endian Livox scan stamp was lost or replaced by bag receipt time");
  Check(LoadBagFrame(handles[1]).points[0].x == -4.5f, "Livox duplicate timestamp lookup failed");
  for (std::size_t i = 2; i < 7; ++i)
    Throws([&] {LoadBagFrame(handles[i]);}, "An invalid Livox payload was accepted");
  const auto empty = LoadBagFrame(handles[7]);
  Check(empty.points.empty() && LoadBagFrame(handles[0]).points.size() == 2,
    "Livox reader did not recover from malformed input or lost a valid empty scan");
  Check(empty.timestamp_ns == 10000000 && !empty.acquisition_timestamp_ns,
    "Livox with an unset header stamp must use receipt time, without substituting the timebase");
}

void TestImuAcquisitionClock()
{
  const auto nonce = std::chrono::steady_clock::now().time_since_epoch().count();
  const auto folder = fs::temp_directory_path() / ("lidar-bag-imu-clock-" + std::to_string(nonce));
  struct Cleanup {fs::path path; ~Cleanup() {std::error_code ec; fs::remove_all(path, ec);}} cleanup{folder};
  constexpr std::int64_t receipt_epoch = 10000000000;
  constexpr auto point_topic = "/b2/points";
  {
    rosbag2_cpp::Writer writer;
    rosbag2_storage::StorageOptions options;
    options.uri = folder.string();
    options.storage_id = "mcap";
    writer.open(options);
    const auto add_imu = [&](int received_ms, int acquired_ms, double pitch) {
      sensor_msgs::msg::Imu imu;
      imu.header.frame_id = "pandar_xt32";
      imu.header.stamp.sec = 1;
      imu.header.stamp.nanosec = acquired_ms * 1000000;
      const auto q = lidar_viewer::ImuRotationFromRpy(0, pitch, 0);
      imu.orientation.y = q.y;
      imu.orientation.w = q.w;
      imu.linear_acceleration_covariance[0] = -1;
      imu.angular_velocity_covariance[0] = -1;
      writer.write(imu, "/imu", rclcpp::Time(receipt_epoch + received_ms * 1000000));
    };
    add_imu(20, 0, .2);
    add_imu(30, 80, 0);
    add_imu(40, 40, .4);  // Earlier header delivered in a later batch.
    add_imu(45, 40, -.4); // Repeated header must not supersede the first observation.
    add_imu(150, 140, -.2);
    const auto add_cloud = [&](int received_ms, int seconds, int nanoseconds) {
      auto cloud = Xt32Cloud(1);
      cloud.header.stamp.sec = seconds;
      cloud.header.stamp.nanosec = nanoseconds;
      writer.write(cloud, point_topic, rclcpp::Time(receipt_epoch + received_ms * 1000000));
    };
    add_cloud(151, 1, 40000000);
    add_cloud(152, 0, 0);
    add_cloud(153, 50, 40000000);
    add_cloud(154, 1, 240000000);
    writer.close();
  }
  const auto handles = ResolveBagFrames(folder, point_topic);
  Check(handles.size() == 4, "Timestamp fixture lost cloud records");
  const auto aligned = LoadBagFrame(handles[0]);
  Check(aligned.timestamp_ns == receipt_epoch + 151000000 && aligned.acquisition_timestamp_ns == 1040000000,
    "IMU clock selection changed playback or acquisition timestamps");
  Check(aligned.imu && aligned.imu->acquisition_clock && aligned.imu->up &&
    std::abs(aligned.imu->up->x + std::sin(.4)) < 1e-6 && aligned.imu->skew_ms == 0,
    "Burst arrival or duplicate stamps selected the wrong acquisition attitude");
  for (const auto index : {1, 2}) {
    const auto fallback = LoadBagFrame(handles[index]);
    Check(fallback.imu && !fallback.imu->acquisition_clock && fallback.imu->up &&
      std::abs(fallback.imu->up->x - std::sin(.2)) < 1e-6,
      "Missing or unrelated headers did not fall back to bag receipt time");
  }
  const auto stale = LoadBagFrame(handles[3]);
  Check(stale.imu && stale.imu->acquisition_clock && !stale.imu->up,
    "A nearby receipt-time sample concealed an acquisition-time gap");
}

void TestStorage(const std::string & storage_id)
{
  const auto nonce = std::chrono::steady_clock::now().time_since_epoch().count();
  const fs::path folder = fs::temp_directory_path() /
    ("lidar-bag-io-test-" + storage_id + "-" + std::to_string(nonce));
  try {
    {
      rosbag2_cpp::Writer writer;
      rosbag2_storage::StorageOptions options;
      options.uri = folder.string();
      options.storage_id = storage_id;
      writer.open(options);
      auto first = Xt32Cloud(1);
      first.header.stamp.sec = 22;
      first.header.stamp.nanosec = 200000000;
      auto second = first;
      second.header.stamp.nanosec = 300000000;
      Store(second.data, 0, 9.0f);
      writer.write(first, "/b2/points", rclcpp::Time(1000000));
      writer.write(second, "/b2/points", rclcpp::Time(1000000));
      auto right = second;
      right.header.frame_id = "fixture_right";
      writer.write(right, "/another/cloud", rclcpp::Time(2000000));
      auto missing_tf = right;
      missing_tf.header.frame_id = "unlinked";
      writer.write(missing_tf, "/unlinked/cloud", rclcpp::Time(2000000));
      auto side = first;
      side.header.stamp = second.header.stamp;
      side.header.frame_id = "fixture_side";
      writer.write(side, "/side/cloud", rclcpp::Time(2000000));
      auto roof = side;
      roof.header.frame_id = "fixture_roof";
      writer.write(roof, "/roof/cloud", rclcpp::Time(2000000));
      writer.write(second, "/b2/points", rclcpp::Time(3000000));
      WriteLivox(writer, LivoxRecord({{3, 4, 5, 200}}), 2500000);
      sensor_msgs::msg::Imu imu;
      imu.header.frame_id = "fixture_imu";
      const auto q = lidar_viewer::ImuRotationFromRpy(.1, -.2, .7);
      imu.orientation.x = q.x; imu.orientation.y = q.y; imu.orientation.z = q.z; imu.orientation.w = q.w;
      imu.linear_acceleration_covariance[0] = -1;
      imu.angular_velocity_covariance[0] = -1;
      writer.write(imu, "/fixture/imu", rclcpp::Time(0));
      writer.write(imu, "/fixture/imu", rclcpp::Time(2000000));
      writer.write(imu, "/fixture/imu", rclcpp::Time(4000000));
      imu.header.frame_id = "vn100_link_ned";
      imu.orientation.x = imu.orientation.y = imu.orientation.z = 0; imu.orientation.w = 1;
      imu.linear_acceleration.z = -9.80665;
      imu.linear_acceleration_covariance.fill(0);
      imu.angular_velocity_covariance.fill(0);
      writer.write(imu, "/vn100/vectornav_driver_node/imu/data", rclcpp::Time(0));
      writer.write(imu, "/vn100/vectornav_driver_node/imu/data", rclcpp::Time(4000000));
#ifdef LIDAR_VIEWER_HAS_STATIC_TF
      tf2_msgs::msg::TFMessage transforms;
      geometry_msgs::msg::TransformStamped transform;
      transform.header.frame_id = "fixture_base"; transform.child_frame_id = "fixture_imu";
      transform.transform.rotation.w = 1;
      transforms.transforms.push_back(transform);
      transform.child_frame_id = "pandar_xt32";
      transforms.transforms.push_back(transform);
      transform.child_frame_id = "fixture_hinge";
      transform.transform.translation.x=10;
      transforms.transforms.push_back(transform);
      transform.child_frame_id = "fixture_side";
      transform.transform.translation.x=-1;
      transform.transform.translation.y=1;
      transforms.transforms.push_back(transform);
      transform.child_frame_id = "fixture_roof";
      transform.transform.translation.x=0;
      transform.transform.translation.y=0;
      transform.transform.translation.z=2;
      transforms.transforms.push_back(transform);
      writer.write(transforms, "/tf_static", rclcpp::Time(500000));
      transforms.transforms.clear();
      transform.header.frame_id="fixture_hinge";
      transform.child_frame_id="fixture_right";
      transform.header.stamp.sec=22;
      transform.header.stamp.nanosec=200000000;
      transform.transform.translation.x=0;
      transform.transform.translation.z=0;
      transform.transform.rotation.z=std::sqrt(.5);
      transform.transform.rotation.w=std::sqrt(.5);
      transforms.transforms.push_back(transform);
      transform.header.stamp.nanosec=400000000;
      transform.transform.translation.x=2;
      transforms.transforms.push_back(transform);
      writer.write(transforms,"/tf",rclcpp::Time(3000000));
#endif
      writer.close();
    }
    Check(IsRos2BagInput(folder) && IsRos2BagInput(folder / "metadata.yaml"), "Bag detection failed");
    Check(ReadBagDurationNs(folder)==4000000ULL,"Bag duration did not include all recorded topics");
    Check(ReadBagDurationNs(folder/"metadata.yaml")==4000000ULL,"Selected metadata duration is wrong");
    for (const auto & item:fs::directory_iterator(folder))
      if (item.path().extension()==".mcap" || item.path().extension()==".db3")
        Check(ReadBagDurationNs(item.path())==4000000ULL,"Loose storage and bag metadata timing differ");
    lidar_viewer::InputLoadState load;
    const auto handles = ResolveBagFrames(folder,"/b2/points","",&load);
    const auto progress=load.Snapshot();
    Check(progress.frames==3 && progress.total_frames==3 && progress.imu_samples==3 &&
      progress.messages==progress.total_messages && progress.messages>=6 &&
      progress.stage==lidar_viewer::InputLoadStage::PreparingImu,
      "Loading progress did not match the filtered bag metadata and actual reads");
    load.Cancel();
    bool canceled=false;
    try {ResolveBagFrames(folder,"/b2/points","",&load);}
    catch (const lidar_viewer::InputLoadCancelled &) {canceled=true;}
    Check(canceled,"Canceled indexing continued or was reported as an input error");
    Check(handles.size() == 3, "Topic filtering lost or included other messages");
    const auto matched = LoadBagFrame(handles[0]);
    const auto adjacent = LoadBagFrame(handles[1]);
    Check(matched.timestamp_ns == 1000000 && adjacent.timestamp_ns == matched.timestamp_ns &&
      matched.acquisition_timestamp_ns == 22200000000LL && adjacent.acquisition_timestamp_ns == 22300000000LL,
      "PointCloud2 playback or acquisition clocks changed for duplicate receipt times");
    Check(matched.imu && matched.imu->up && matched.imu->topic == "/fixture/imu" &&
      matched.imu->source == lidar_viewer::ImuGravitySource::Orientation, "Recorded IMU was not paired with LiDAR");
#ifdef LIDAR_VIEWER_HAS_STATIC_TF
    Check(matched.imu->imu_to_lidar.has_value(), "Static TF mount rotation was not read from the bag");
    Check(lidar_viewer::ComputeImuLeveling(matched.imu, {}).applied, "Valid recorded orientation/TF could not level LiDAR");
#endif
    Throws([&] { ResolveBagFrames(folder, "/b2/points", "/missing_imu"); }, "Explicit missing IMU topic was accepted");
    const auto raw_handles = ResolveBagFrames(folder, "/b2/points", "/vn100/vectornav_driver_node/imu/data");
    const auto raw = LoadBagFrame(raw_handles.front());
    Check(raw.imu && raw.imu->up && raw.imu->source == lidar_viewer::ImuGravitySource::AccelGyro &&
      raw.imu->up->z < -.99, "VN100 placeholder quaternion was mistaken for a fused attitude");
    Check(handles[0].bag_duplicate_index == 0 && handles[1].bag_duplicate_index == 1,
      "Duplicate receipt timestamps lost exact frame identity");
    Check(LoadBagFrame(handles[2]).points[0].x == 9 && LoadBagFrame(handles[0]).points[0].x == 1 &&
      LoadBagFrame(handles[1]).points[0].x == 9, "Backward seeking/duplicate frame access failed");
    const auto retained = LoadBagFrame(handles[0],true,true);
    auto missing_duplicate = handles[0];
    missing_duplicate.bag_duplicate_index = 5;
    Throws([&] { LoadBagFrame(missing_duplicate,true,true); }, "Invalid duplicate read consumed a different scan");
    Check(LoadBagFrame(handles[1],true,true).points.front().x == 9 &&
      LoadBagFrame(handles[2],true,true).points.front().x == 9 && retained.points.front().x == 1 &&
      retained.source_intensities && retained.source_intensities->front() == 10,
      "A failed read poisoned the cursor or shared message storage overwrote a previous frame");
    const auto read_sequence = [&handles](bool reverse,bool independent) {
        for (std::size_t iteration = 0; iteration < 48; ++iteration) {
          const auto slot = iteration % handles.size();
          const auto index = reverse ? handles.size() - 1 - slot : slot;
          const auto frame = LoadBagFrame(handles[index],independent);
          Check(frame.points.size() == 1 && frame.points[0].x == (index == 0 ? 1 : 9),
            "Concurrent reader seeks mixed point-cloud frames");
        }
      };
    auto forward = std::async(std::launch::async, read_sequence, false,false);
    auto backward = std::async(std::launch::async, read_sequence, true,false);
    auto exporting = std::async(std::launch::async, read_sequence, true,true);
    forward.get();
    backward.get();
    exporting.get();
    Check(ResolveBagFrames(folder / "metadata.yaml", "/another/cloud").size() == 1,
      "Explicit topic/metadata.yaml selection failed");
    const auto options = ReadBagPointTopics(folder);
    Check(options.size()==6 && options.front().name=="/another/cloud",
      "Recording topics were not available for the picker");
    const auto single = ResolveBagFusion(folder,{"/another/cloud"});
    Check(single.size()==1 && LoadBagFrame(single.front()).frame_id=="fixture_right", "Picker changed single-topic playback");
#ifdef LIDAR_VIEWER_HAS_STATIC_TF
    const std::vector<std::string> selected{"/b2/points","/another/cloud","/side/cloud","/roof/cloud","/unlinked/cloud"};
    const auto fused = ResolveBagFusion(folder,selected);
    using Reason = lidar_viewer::BagScanFusion::Reason;
    Check(fused.size()==3 && fused[0].bag_fusion->unavailable.size()==4 &&
      fused[0].bag_fusion->unavailable.front().reason==Reason::NoPairedScan &&
      fused[1].bag_fusion->aligned.size()==3 && fused[1].bag_fusion->unavailable.size()==1 &&
      fused[2].bag_fusion->unavailable.size()==4, "Multi-LiDAR pairing used a missing TF or reused a secondary frame");
    const auto & missing = fused[1].bag_fusion->unavailable.front();
    Check(missing.reason==Reason::MissingTf &&
      (*fused[1].bag_fusion->topics)[missing.topic_index]=="/unlinked/cloud",
      "Unavailable topic was not reported individually");
    const auto composite = LoadBagFrame(fused[1],true,true);
    Check(composite.frame_id=="pandar_xt32" && composite.points.size()==4 &&
      composite.source_intensities && composite.source_intensities->size()==4,
      "Aligned composite lost its reference coordinates or raw intensity");
    const auto & secondary = composite.points[1];
    Check(std::abs(secondary.x-9.f)<1e-4f && std::abs(secondary.y-9.f)<1e-4f &&
      secondary.z==-1.f && secondary.intensity==10.f,
      "Secondary point was not transformed through both static and interpolated TF");
    Check(composite.points[2].x==0.f && composite.points[2].y==3.f && composite.points[3].z==1.f,
      "Additional sensors did not use their individual TF links");
    const auto from_roof = ResolveBagFusion(folder,{"/roof/cloud","/side/cloud","/another/cloud","/b2/points"});
    Check(from_roof.size()==1 && from_roof[0].bag_fusion->unavailable.empty(),
      "Selecting a different reference did not align all four streams");
    const auto roof_composite = LoadBagFrame(from_roof.front(),false);
    Check(roof_composite.frame_id=="fixture_roof" && roof_composite.points.size()==4 &&
      roof_composite.points.back().z==-3.f, "Alternative reference coordinates were not used");
#endif
    Check(ResolveBagFrames(folder, "").size() == 3, "Automatic preferred topic selection failed");
    const auto livox = ResolveBagFrames(folder, kLivoxTopic);
    Check(livox.size() == 1 && LoadBagFrame(livox.front()).points[0].intensity == 200 &&
      LoadBagFrame(handles[0]).points[0].x == 1,
      "Switching between explicit Livox and PointCloud2 topics used the wrong decoder");
    const auto raw_livox = LoadBagFrame(livox.front(), false, true);
    Check(raw_livox.source_intensities && raw_livox.source_intensities->front() == 200,
      "Raw Livox CustomMsg reflectivity was lost");
    Throws([&] {ResolveBagFrames(folder, "/missing");}, "Missing topic should fail clearly");
    for (const auto & entry : fs::directory_iterator(folder)) {
      if (entry.path().extension() == ".mcap" || entry.path().extension() == ".db3") {
        Check(ResolveBagFrames(entry.path()).size() == 3, "Direct storage-file input failed");
        Check(ReadBagPointTopics(entry.path()).size()==6,"Direct storage file lost its topic inventory");
      }
    }
  } catch (...) {
    fs::remove_all(folder);
    throw;
  }
  fs::remove_all(folder);
}

#ifdef LIDAR_VIEWER_HAS_STATIC_TF
void TestStaticFusionEdges()
{
  const auto folder = fs::temp_directory_path()/("lidar-static-fusion-" +
    std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
  struct Cleanup {fs::path path; ~Cleanup() {std::error_code ec; fs::remove_all(path,ec);}} cleanup{folder};
  {
    rosbag2_cpp::Writer writer;
    rosbag2_storage::StorageOptions options;
    options.uri = folder.string();
    options.storage_id = "mcap";
    writer.open(options);
    tf2_msgs::msg::TFMessage transforms;
    geometry_msgs::msg::TransformStamped link;
    link.header.frame_id = "reference";
    link.transform.rotation.w = 1;
    link.child_frame_id = "aux_left";
    link.transform.translation.x = 2;
    transforms.transforms.push_back(link);
    link.child_frame_id = "aux_right";
    link.transform.translation.x = -4;
    transforms.transforms.push_back(link);
    link.child_frame_id = "other";
    link.transform.translation.x = 6;
    transforms.transforms.push_back(link);
    writer.write(transforms,"/tf_static",rclcpp::Time(9000000000LL));
    const std::array<const char *,4> frames{"aux_left","aux_right","unlinked","aux_left"};
    for (std::size_t i=0;i<frames.size();++i) {
      const auto stamp = 10000000000LL+static_cast<std::int64_t>(i)*100000000;
      const auto time = rclcpp::Time(stamp);
      auto reference = Xt32Cloud(1);
      reference.header.stamp = time;
      reference.header.frame_id = "reference";
      writer.write(reference,"/ref/cloud",time);
      auto aux = reference;
      aux.header.frame_id = frames[i];
      if (i==3) aux.fields.erase(aux.fields.begin()+2); // Keep the header readable, with an invalid point layout.
      writer.write(aux,"/aux/cloud",time);
      reference.header.frame_id = "other";
      writer.write(reference,"/other/cloud",time);
    }
    writer.close();
  }
  const auto handles = ResolveBagFusion(folder,{"/ref/cloud","/aux/cloud","/other/cloud"});
  Check(handles.size()==4,"Static fusion did not keep the reference timeline");
  const auto first = LoadBagFrame(handles[0],true,true);
  const auto changed = LoadBagFrame(handles[1],true,true);
  Check(first.points.size()==3 && changed.points.size()==3 && first.points[1].x==3 && changed.points[1].x==-3,
    "Static alignment was reused after a topic changed its frame ID");
  const auto unlinked = LoadBagFrame(handles[2],true,true);
  Check(unlinked.points.size()==2 && unlinked.bag_read_issues.empty() &&
    handles[2].bag_fusion->unavailable.size()==1,"Missing TF did not isolate an auxiliary scan");
  const auto corrupt = LoadBagFrame(handles[3],true,true);
  Check(corrupt.points.size()==2 && corrupt.points.front().x==1 && corrupt.points.back().x==7 &&
    corrupt.source_intensities && corrupt.source_intensities->size()==2 && corrupt.bag_read_issues.size()==1 &&
    corrupt.bag_read_issues.front().topic=="/aux/cloud" &&
    corrupt.bag_read_issues.front().message.find("missing field: z")!=std::string::npos,
    "Malformed auxiliary scan hid the valid clouds or lost its error");
  Check(LoadBagFrame(handles[0],true,true).points[1].x==3,"Scrubbing back after a malformed scan failed");
}
#endif
#endif
}  // namespace

int main(int argc, char ** argv)
{
  try {
    TestSummaryDuration();
    TestBagAlignment();
#ifdef LIDAR_VIEWER_HAS_ROSBAG
    Check(RosbagInputAvailable(), "Bag-enabled build reports unavailable");
    TestPointTimestamps();
    TestPointLayouts();
    TestMalformedLayouts();
    TestLivoxStorage(true);
    TestLivoxStorage(false);
    TestStorage("mcap");
    TestStorage("sqlite3");
    TestImuAcquisitionClock();
#ifdef LIDAR_VIEWER_HAS_STATIC_TF
    TestStaticFusionEdges();
#endif
    if (argc == 2) {
      const auto frames = ResolveBagFrames(argv[1], "");
      const auto first = LoadBagFrame(frames.front());
      const auto last = LoadBagFrame(frames.back());
      Check(!first.points.empty() && !last.points.empty(), "Real bag first/last frame empty");
      std::cout << "Real bag: " << frames.size() << " frames, first/last points "
                << first.points.size() << '/' << last.points.size() << '\n';
      const auto middle = LoadBagFrame(frames[frames.size()/2]);
      if (middle.imu) {
        std::size_t matched = 0;
        for (const auto & handle : frames) {
          if (handle.imu_timeline && lidar_viewer::MatchFrameImu(*handle.imu_timeline,
            handle.bag_timestamp_ns, first.frame_id).up) ++matched;
        }
        std::cout << "IMU coverage within 50 ms: " << matched << '/' << frames.size() << " frames\n";
        lidar_viewer::ImuMountSettings mount;
        mount.confirmed = true; mount.imu_frame = "vn100_link_ned"; mount.lidar_frame = "pandar_xt32"; mount.roll_deg = 180;
        const auto level = lidar_viewer::ComputeImuLeveling(middle.imu, mount);
        std::cout << "Real IMU: " << middle.imu->topic << " | " << level.status
                  << " | roll " << level.roll_deg << " pitch " << level.pitch_deg << '\n';
        if (middle.imu->up && middle.imu->imu_frame == mount.imu_frame && middle.imu->lidar_frame == mount.lidar_frame)
          Check(level.applied, "Recorded VN100 sample failed to level the configured sensor mount");
      }
    }
#else
    (void)argc;
    (void)argv;
    Check(!RosbagInputAvailable(), "No-ROS build reports available");
    Throws([] {ResolveBagFrames("missing");}, "Disabled backend did not explain unsupported bag input");
#endif
    std::cout << "bag_io_smoke: all checks passed\n";
    return 0;
  } catch (const std::exception & error) {
    std::cerr << "bag_io_smoke: " << error.what() << '\n';
    return 1;
  }
}
