#include "grandtour_clip.hpp"

#include <archive.h>
#include <archive_entry.h>
#include <blosc.h>
#include <boost/property_tree/json_parser.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string_view>
#include <unordered_map>
#include <vector>

namespace lidar_viewer {
namespace {
namespace fs=std::filesystem;
constexpr std::size_t max_chunk_bytes=512ull*1024*1024;

void CheckRunning(const std::function<bool()> & keep_running) {
  if (!keep_running()) throw std::runtime_error("Download canceled");
}

class TarMembers {
  struct Member {std::streamoff offset;std::size_t bytes;};
  std::ifstream input_;
  std::unordered_map<std::string,Member> members_;

public:
  TarMembers(const fs::path & source,std::string_view source_group,const std::function<bool()> & keep_running):
    input_(source,std::ios::binary) {
    std::unique_ptr<struct archive,decltype(&archive_read_free)> reader(archive_read_new(),archive_read_free);
    if (!input_ || !reader || archive_read_support_format_tar(reader.get())!=ARCHIVE_OK)
      throw std::runtime_error("Cannot initialize GrandTour TAR reader");
#ifdef _WIN32
    const auto opened=archive_read_open_filename_w(reader.get(),source.c_str(),65536);
#else
    const auto opened=archive_read_open_filename(reader.get(),source.c_str(),65536);
#endif
    if (opened!=ARCHIVE_OK) throw std::runtime_error("Cannot open GrandTour TAR");
    const auto source_bytes=fs::file_size(source);
    for (;;) {
      CheckRunning(keep_running);
      archive_entry * entry=nullptr;
      const auto status=archive_read_next_header(reader.get(),&entry);
      if (status==ARCHIVE_EOF) break;
      if (status!=ARCHIVE_OK) throw std::runtime_error("Cannot read GrandTour TAR header");
      const auto name=archive_entry_pathname_utf8(entry);
      if (!name || archive_entry_filetype(entry)==AE_IFDIR) continue;
      const std::string_view path=name;
      if (path.substr(0,source_group.size())!=source_group) continue;
      const auto offset=archive_filter_bytes(reader.get(),0);
      const auto bytes=archive_entry_size(entry);
      if (archive_entry_filetype(entry)!=AE_IFREG || archive_entry_hardlink(entry) ||
          archive_entry_sparse_count(entry) || offset<0 || bytes<0 ||
          static_cast<std::uint64_t>(offset)>source_bytes ||
          static_cast<std::uint64_t>(bytes)>source_bytes-static_cast<std::uint64_t>(offset) ||
          !members_.emplace(std::string(path.substr(source_group.size())),
            Member{offset,static_cast<std::size_t>(bytes)}).second)
        throw std::runtime_error("Invalid GrandTour TAR member");
    }
  }

  std::vector<char> Read(const std::string & path,std::size_t max_bytes) {
    const auto it=members_.find(path);
    if (it==members_.end() || !it->second.bytes || it->second.bytes>max_bytes)
      throw std::runtime_error("Missing or invalid GrandTour member "+path);
    const auto & member=it->second;
    std::vector<char> data(member.bytes);
    input_.seekg(member.offset);
    input_.read(data.data(),static_cast<std::streamsize>(data.size()));
    if (!input_) throw std::runtime_error("Truncated GrandTour member "+path);
    return data;
  }
};

using boost::property_tree::ptree;
ptree ReadMetadata(TarMembers & tar,const std::string & path) {
  const auto data=tar.Read(path,4096);
  std::istringstream in(std::string(data.begin(),data.end()));
  ptree metadata;
  boost::property_tree::read_json(in,metadata);
  return metadata;
}
std::vector<std::size_t> Dimensions(const ptree & metadata,const char * field) {
  std::vector<std::size_t> result;
  for (const auto & child:metadata.get_child(field)) result.push_back(child.second.get_value<std::size_t>());
  return result;
}

// Reads one Zarr chunk at a time. The publisher stores complete rows in
// each chunk and pads the final chunk to the declared chunk shape.
template<class T>
class ScanArray {
  TarMembers & tar_;
  std::string name_,suffix_;
  std::size_t rows_,chunk_rows_,row_values_;
  std::size_t first_row_{0},end_row_{0};
  std::vector<T> chunk_;

public:
  ScanArray(TarMembers & tar,std::string name,const char * dtype,const std::vector<std::size_t> & shape):
    tar_(tar),name_(std::move(name)),rows_(shape.front()) {
    const ptree metadata=ReadMetadata(tar_,name_+"/.zarray");
    const auto chunks=Dimensions(metadata,"chunks");
    if (metadata.get<int>("zarr_format")!=2 || metadata.get<std::string>("dtype")!=dtype ||
        metadata.get<std::string>("order")!="C" || metadata.get<std::string>("filters")!="null" ||
        metadata.get<std::string>("compressor.id")!="blosc" ||
        Dimensions(metadata,"shape")!=shape || chunks.size()!=shape.size() || !chunks.front() ||
        !std::equal(chunks.begin()+1,chunks.end(),shape.begin()+1))
      throw std::runtime_error("Unsupported GrandTour Zarr layout for "+name_);
    chunk_rows_=chunks.front();
    row_values_=1;
    for (auto dim=shape.begin()+1;dim!=shape.end();++dim) {
      row_values_*=*dim;
      suffix_+=".0";
    }
    if (chunk_rows_>max_chunk_bytes/sizeof(T)/row_values_)
      throw std::runtime_error("GrandTour Zarr chunk exceeds the supported size");
  }

  const T * Row(std::size_t index) {
    if (index<first_row_ || index>=end_row_) {
      const auto chunk_index=index/chunk_rows_;
      const auto compressed=tar_.Read(name_+"/"+std::to_string(chunk_index)+suffix_,max_chunk_bytes+BLOSC_MAX_OVERHEAD);
      const auto expected=chunk_rows_*row_values_*sizeof(T);
      std::size_t decoded=0;
      if (blosc_cbuffer_validate(compressed.data(),compressed.size(),&decoded)!=0 || decoded!=expected)
        throw std::runtime_error("Invalid GrandTour Blosc chunk for "+name_);
      first_row_=chunk_index*chunk_rows_;
      const auto rows=std::min(chunk_rows_,rows_-first_row_);
      const auto values=rows*row_values_;
      chunk_.resize(values);
      std::size_t typesize=0;
      int flags=0;
      blosc_cbuffer_metainfo(compressed.data(),&typesize,&flags);
      if (typesize!=sizeof(T)) throw std::runtime_error("Invalid GrandTour array element size for "+name_);
      const auto read=rows==chunk_rows_ ? blosc_decompress_ctx(compressed.data(),chunk_.data(),decoded,2) :
        blosc_getitem(compressed.data(),0,static_cast<int>(values),chunk_.data());
      if (read!=static_cast<int>(values*sizeof(T)))
        throw std::runtime_error("Cannot decode GrandTour Blosc chunk for "+name_);
      end_row_=first_row_+rows;
    }
    return chunk_.data()+(index-first_row_)*row_values_;
  }
};
}

void ConvertGrandTourRecording(const fs::path & source,const fs::path & stage,std::size_t scan_count,
    const std::function<bool()> & keep_running) {
  constexpr std::size_t points_per_scan=69000;
  const std::uint16_t little_endian=1;
  if (*reinterpret_cast<const unsigned char *>(&little_endian)!=1)
    throw std::runtime_error("GrandTour examples require little-endian playback");
  TarMembers tar(source,"hesai_points_undistorted/",keep_running);
  ScanArray<float> points(tar,"points","<f4",{scan_count,points_per_scan,3});
  ScanArray<float> intensity(tar,"intensity","<f4",{scan_count,points_per_scan});
  ScanArray<std::uint32_t> valid(tar,"valid","<u4",{scan_count,1});
  ScanArray<double> timestamps(tar,"timestamp","<f8",{scan_count});
  std::vector<std::array<float,4>> scan;
  scan.reserve(points_per_scan);
  std::int64_t previous_stamp=0;
  for (std::size_t frame=0;frame<scan_count;++frame) {
    CheckRunning(keep_running);
    const auto time=*timestamps.Row(frame);
    if (!std::isfinite(time) || time<1.0 || time>4.0e9)
      throw std::runtime_error("Invalid GrandTour scan time");
    const auto stamp=std::llround(time*1e6);
    if (stamp<=previous_stamp) throw std::runtime_error("Unordered GrandTour scan times");
    previous_stamp=stamp;
    const auto xyz=points.Row(frame);
    const auto intensities=intensity.Row(frame);
    const auto count=*valid.Row(frame);
    if (count>points_per_scan) throw std::runtime_error("Invalid GrandTour scan point count");
    scan.clear();
    for (std::size_t i=0;i<count;++i) {
      const auto * point=xyz+3*i;
      if (std::isfinite(point[0]) && std::isfinite(point[1]) && std::isfinite(point[2]))
        scan.push_back({point[0],point[1],point[2],intensities[i]});
    }
    std::ofstream output(stage/(std::to_string(stamp)+".bin"),std::ios::binary);
    output.write(reinterpret_cast<const char *>(scan.data()),
      static_cast<std::streamsize>(scan.size()*sizeof(scan.front())));
    output.close();
    if (scan.empty() || !output) throw std::runtime_error("Cannot save GrandTour scan "+std::to_string(frame+1));
  }
}

ImuTimeline ReadGrandTourImu(const fs::path & source,const std::function<bool()> & keep_running) {
  TarMembers tar(source,"adis_imu/",keep_running);
  const auto shape=Dimensions(ReadMetadata(tar,"timestamp/.zarray"),"shape");
  if (shape.size()!=1 || !shape.front() || shape.front()>1000000)
    throw std::runtime_error("Unsupported GrandTour IMU sample count");
  const auto count=shape.front();
  ScanArray<double> times(tar,"timestamp","<f8",{count});
  ScanArray<double> acceleration(tar,"lin_acc","<f8",{count,3});
  ScanArray<double> angular_velocity(tar,"ang_vel","<f8",{count,3});
  const auto attrs=ReadMetadata(tar,".zattrs");
  const auto vector=[](const double * values) {return ImuVector{values[0],values[1],values[2]};};
  ImuTimeline result;
  result.frame_id=attrs.get<std::string>("frame_id");
  result.recording_lidar_frame="hesai_lidar";
  result.topic="/boxi/adis/imu";
  // Both sensor rotations are reported as box_base from sensor. The Hesai
  // quaternion is shared by the three pinned recordings.
  const auto & rotation=attrs.get_child("transform.rotation");
  result.static_rotations={
    {attrs.get<std::string>("transform.base_frame_id"),result.frame_id,
      {rotation.get<double>("x"),rotation.get<double>("y"),rotation.get<double>("z"),rotation.get<double>("w")}},
    {"box_base","hesai_lidar",{-0.7093301791430758,0.7048516039326548,0.003921407292290494,-0.004419949690193552}}
  };
  std::vector<ImuObservation> samples;
  samples.reserve(count);
  for (std::size_t index=0;index<count;++index) {
    if (index%256==0) CheckRunning(keep_running);
    const double stamp=*times.Row(index);
    if (!std::isfinite(stamp) || stamp<=0 || stamp>4e9) throw std::runtime_error("Invalid GrandTour IMU timestamp");
    ImuObservation sample;
    sample.timestamp_ns=std::llround(stamp*1e9);
    sample.acceleration=vector(acceleration.Row(index));
    sample.angular_velocity=vector(angular_velocity.Row(index));
    sample.acceleration_valid=sample.gyro_valid=true;
    samples.push_back(sample);
    result.received_timestamps.push_back(sample.timestamp_ns);
  }
  std::sort(result.received_timestamps.begin(),result.received_timestamps.end());
  result.samples=EstimateImuGravity(samples);
  return result;
}
}
