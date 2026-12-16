#include "mid360_clip.hpp"
#include "example_archive.hpp"
#include "vigs_clip.hpp"

#include <sqlite3.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string_view>
#include <unordered_map>

namespace lidar_viewer {
namespace {
namespace fs=std::filesystem;
constexpr auto sensor_frame="livox_mid360";
constexpr std::size_t max_record=64*1024*1024;
constexpr std::size_t maximum_points=100000;
using Bytes=std::string_view;
using Point=std::array<float,4>;

void CheckRunning(const std::function<bool()> & keep_running) {
  if(!keep_running()) throw std::runtime_error("Download canceled");
}

template<class T> T Take(Bytes & data) {
  if(data.size()<sizeof(T)) throw std::runtime_error("Truncated MID-360 data");
  T value;
  std::memcpy(&value,data.data(),sizeof(T));
  data.remove_prefix(sizeof(T));
  return value;
}

Bytes TakeBytes(Bytes & data,std::size_t count) {
  if(data.size()<count) throw std::runtime_error("Truncated MID-360 data");
  const auto result=data.substr(0,count);
  data.remove_prefix(count);
  return result;
}

std::string ReadBytes(std::istream & stream,std::size_t count) {
  if(count>max_record) throw std::runtime_error("MID-360 input record exceeds the size limit");
  std::string data(count,'\0');
  if(!stream.read(data.data(),static_cast<std::streamsize>(data.size())))
    throw std::runtime_error("Truncated MID-360 recording");
  return data;
}

std::uint32_t ReadSize(std::istream & stream) {
  const auto stored=ReadBytes(stream,4);
  Bytes bytes=stored;
  return Take<std::uint32_t>(bytes);
}

struct PacketHeader {
  std::uint8_t operation{0};
  std::uint32_t connection{0};
  std::string_view topic,type,compression;
  std::uint32_t chunk_size{0};
};

// Reads only the header fields required by the two published Livox topics.
PacketHeader RosFields(Bytes data) {
  PacketHeader result;
  while(!data.empty()) {
    const auto size=Take<std::uint32_t>(data);
    const auto field=TakeBytes(data,size);
    const auto equal=field.find('=');
    if(equal==field.npos) throw std::runtime_error("Invalid ROS 1 record header");
    const auto name=field.substr(0,equal);
    auto value=field.substr(equal+1);
    if(name=="op") result.operation=Take<std::uint8_t>(value);
    else if(name=="conn") result.connection=Take<std::uint32_t>(value);
    else if(name=="topic") result.topic=value;
    else if(name=="type") result.type=value;
    else if(name=="compression") result.compression=value;
    else if(name=="size") result.chunk_size=Take<std::uint32_t>(value);
  }
  return result;
}

std::uint64_t RosStamp(Bytes & message) {
  Take<std::uint32_t>(message); // Sequence number.
  const auto seconds=Take<std::uint32_t>(message);
  const auto nanoseconds=Take<std::uint32_t>(message);
  const auto name_length=Take<std::uint32_t>(message);
  TakeBytes(message,name_length);
  if(nanoseconds>=1000000000 || seconds>=4000000000u)
    throw std::runtime_error("Invalid MID-360 message timestamp");
  return 1000000000ull*seconds+nanoseconds;
}

class ScanWriter {
  fs::path stage_;
  std::uint64_t previous_us_{0};
  std::vector<std::array<char,6>> timing_;
public:
  std::vector<Point> points;
  explicit ScanWriter(const fs::path & stage):stage_(stage) { points.reserve(25000); }
  void AddTimed(const Point & point,std::uint64_t offset,std::uint8_t tag,std::uint8_t line) {
    if(offset>=1000000000) throw std::runtime_error("Invalid MID-360 point offset");
    std::array<char,6> timing{};
    const auto nanoseconds=static_cast<std::uint32_t>(offset);
    std::memcpy(timing.data(),&nanoseconds,sizeof(nanoseconds));
    timing[4]=static_cast<char>(tag);
    timing[5]=static_cast<char>(line);
    points.push_back(point);
    timing_.push_back(timing);
  }
  void Write(std::uint64_t stamp_ns) {
    if(points.empty()) return;
    const auto stamp_us=stamp_ns/1000;
    if(stamp_us<=previous_us_ || stamp_us>4000000000000000ull)
      throw std::runtime_error("Unordered MID-360 scan times");
    previous_us_=stamp_us;
    std::ostringstream name;
    name<<std::setw(16)<<std::setfill('0')<<stamp_us<<".bin";
    std::ofstream stream(stage_/name.str(),std::ios::binary);
    stream.write(reinterpret_cast<const char *>(points.data()),
      static_cast<std::streamsize>(points.size()*sizeof(Point)));
    stream.close();
    if(!stream) throw std::runtime_error("Cannot save MID-360 scan");
    if(!timing_.empty()) {
      auto timing_path=stage_/name.str();
      timing_path.replace_extension(kLivoxTimingExtension);
      std::ofstream timing(timing_path,std::ios::binary);
      timing.write(reinterpret_cast<const char *>(&stamp_ns),sizeof(stamp_ns));
      timing.write(reinterpret_cast<const char *>(timing_.data()),
        static_cast<std::streamsize>(timing_.size()*sizeof(timing_.front())));
      timing.close();
      if(!timing) throw std::runtime_error("Cannot save MID-360 point timing");
    }
    points.clear();
    timing_.clear();
  }
};

void WriteImuSample(std::ofstream & imu,std::uint64_t stamp,const std::array<double,3> & accel,
    const std::array<double,3> & gyro,std::size_t & count) {
  const auto finite=[](double value){return std::isfinite(value);};
  if(!std::all_of(gyro.begin(),gyro.end(),finite) || !std::all_of(accel.begin(),accel.end(),finite)) return;
  imu<<stamp;
  for(const auto value:accel) imu<<'\t'<<value;
  for(const auto value:gyro) imu<<'\t'<<value;
  imu<<'\n';
  ++count;
}

void WriteIilabsScan(Bytes payload,std::uint64_t stamp,ScanWriter & scan);

void ConvertLivoxBag(const fs::path & source,const fs::path & stage,bool iilabs,
    const std::function<bool()> & keep_running) {
  std::ifstream input(source,std::ios::binary);
  if(ReadBytes(input,13)!="#ROSBAG V2.0\n") throw std::runtime_error("Expected a ROS 1 bag v2.0");
  std::ofstream imu(stage/kMid360ImuFile);
  if(!imu) throw std::runtime_error("Cannot save MID-360 IMU");
  imu<<std::setprecision(std::numeric_limits<double>::max_digits10);
  enum class Topic { Points, Imu };
  std::unordered_map<std::uint32_t,Topic> topics;
  std::size_t imu_count=0;
  std::uint64_t first_stamp=0,previous_stamp=0;
  ScanWriter scan(stage);
  while(input.peek()!=std::char_traits<char>::eof()) {
    CheckRunning(keep_running);
    const auto fields=ReadBytes(input,ReadSize(input));
    const auto header=RosFields(fields);
    const auto data_size=ReadSize(input);
    if(header.operation!=0x05) {
      input.seekg(data_size,std::ios::cur);
      if(!input) throw std::runtime_error("Invalid ROS 1 record extent");
      continue;
    }
    if(header.compression!="none" || data_size!=header.chunk_size)
      throw std::runtime_error("The MID-360 example requires uncompressed ROS 1 chunks");
    const auto chunk=ReadBytes(input,data_size);
    Bytes records=chunk;
    while(!records.empty()) {
      const auto field_size=Take<std::uint32_t>(records);
      const auto record=RosFields(TakeBytes(records,field_size));
      const auto payload_size=Take<std::uint32_t>(records);
      auto payload=TakeBytes(records,payload_size);
      if(record.operation==0x07) {
        const auto connection=RosFields(payload);
        const auto clouds=iilabs ?
          record.topic=="/eve/lidar3d" && connection.type=="sensor_msgs/PointCloud2" :
          record.topic=="/livox/lidar" && connection.type.size()>10 &&
            connection.type.substr(connection.type.size()-10)=="/CustomMsg";
        if(clouds)
          topics.insert_or_assign(record.connection,Topic::Points);
        else if(record.topic==(iilabs ? "/eve/livox/imu" : "/livox/imu") && connection.type=="sensor_msgs/Imu")
          topics.insert_or_assign(record.connection,Topic::Imu);
        continue;
      }
      if(record.operation!=0x02) continue;
      const auto topic=topics.find(record.connection);
      if(topic==topics.end()) continue;
      const auto stamp=RosStamp(payload);
      if(topic->second==Topic::Points) {
        if(!stamp || stamp<=previous_stamp) throw std::runtime_error("Unordered Livox point timestamps");
        previous_stamp=stamp;
        if(iilabs) {
          WriteIilabsScan(payload,stamp,scan);
          continue;
        }
        // The published bags use both 10 Hz scans and 50 Hz sub-scans.
        // A 90 ms threshold groups the latter while tolerating scan-clock jitter.
        if(!first_stamp || stamp-first_stamp>=90000000) {
          scan.Write(first_stamp);
          first_stamp=stamp;
        }
        TakeBytes(payload,8); // Sensor timebase.
        const auto count=Take<std::uint32_t>(payload);
        TakeBytes(payload,4); // LiDAR ID and reserved bytes.
        if(Take<std::uint32_t>(payload)!=count || count>maximum_points-scan.points.size() || payload.size()!=count*19ull)
          throw std::runtime_error("Invalid Livox CustomMsg point count");
        for(std::uint32_t i=0;i<count;++i) {
          const auto offset=Take<std::uint32_t>(payload);
          const auto x=Take<float>(payload), y=Take<float>(payload), z=Take<float>(payload);
          const auto reflectivity=Take<std::uint8_t>(payload);
          const auto tag=Take<std::uint8_t>(payload),line=Take<std::uint8_t>(payload);
          if(std::isfinite(x) && std::isfinite(y) && std::isfinite(z) && (x!=0 || y!=0 || z!=0))
            scan.AddTimed({x,y,z,static_cast<float>(reflectivity)},stamp-first_stamp+offset,tag,line);
        }
      } else {
        if(payload.size()!=296) throw std::runtime_error("Invalid ROS 1 IMU message");
        TakeBytes(payload,104); // Orientation and covariance.
        const std::array<double,3> gyro{Take<double>(payload),Take<double>(payload),Take<double>(payload)};
        TakeBytes(payload,72); // Angular velocity covariance.
        const std::array<double,3> accel{Take<double>(payload),Take<double>(payload),Take<double>(payload)};
        WriteImuSample(imu,stamp,accel,gyro,imu_count);
      }
    }
  }
  scan.Write(first_stamp);
  imu.close();
  if(!imu || !imu_count) throw std::runtime_error("No MID-360 IMU samples were saved");
}

// The driving example stores little-endian ROS CDR messages in SQLite.
class CdrView {
  Bytes payload_;
  std::size_t offset_{0};
public:
  explicit CdrView(Bytes bytes) {
    if(TakeBytes(bytes,4).substr(0,2)!=Bytes("\x00\x01",2))
      throw std::runtime_error("Unsupported ROS 2 message serialization");
    payload_=bytes;
  }
  Bytes Read(std::size_t count,std::size_t alignment=1) {
    const auto padding=(alignment-offset_%alignment)%alignment;
    TakeBytes(payload_,padding);
    offset_+=padding+count;
    return TakeBytes(payload_,count);
  }
  template<class T> T Scalar() {
    auto bytes=Read(sizeof(T),sizeof(T));
    return Take<T>(bytes);
  }
  std::string_view String() {
    const auto value=Read(Scalar<std::uint32_t>());
    if(value.empty() || value.back()!=0) throw std::runtime_error("Invalid ROS 2 string");
    return value.substr(0,value.size()-1);
  }
  std::uint64_t Stamp() {
    const auto seconds=Scalar<std::uint32_t>(), nanoseconds=Scalar<std::uint32_t>();
    String(); // frame ID
    if(nanoseconds>=1000000000 || seconds>=4000000000u)
      throw std::runtime_error("Invalid ROS 2 MID-360 timestamp");
    return 1000000000ull*seconds+nanoseconds;
  }
};

class RosPointCloudView {
  Bytes data_;
public:
  explicit RosPointCloudView(Bytes payload):data_(payload) {}
  template<class T> T Scalar() {return Take<T>(data_);}
  Bytes Read(std::size_t count) {return TakeBytes(data_,count);}
  std::string_view String() {return Read(Scalar<std::uint32_t>());}
};

template<class Reader> void WritePointCloud(Reader & reader,std::uint64_t stamp,ScanWriter & scan) {
  const auto height=reader.template Scalar<std::uint32_t>(),width=reader.template Scalar<std::uint32_t>();
  struct Field {std::uint32_t offset;std::uint8_t type;};
  std::unordered_map<std::string_view,Field> fields;
  const auto count=reader.template Scalar<std::uint32_t>();
  if(count>64 || !height || !width || std::uint64_t(height)*width>maximum_points)
    throw std::runtime_error("Invalid MID-360 PointCloud2 dimensions");
  for(std::uint32_t i=0;i<count;++i) {
    const auto name=reader.String();
    const auto offset=reader.template Scalar<std::uint32_t>();
    const auto type=reader.template Scalar<std::uint8_t>();
    if(reader.template Scalar<std::uint32_t>()==1) fields.emplace(name,Field{offset,type});
  }
  const auto endian=reader.template Scalar<std::uint8_t>();
  const auto step=reader.template Scalar<std::uint32_t>(),row_step=reader.template Scalar<std::uint32_t>();
  const auto data=reader.Read(reader.template Scalar<std::uint32_t>());
  if(endian || !step || step>256 || std::uint64_t(width)*step>row_step ||
     std::uint64_t(height)*row_step>data.size())
    throw std::runtime_error("Invalid MID-360 PointCloud2 layout");
  const auto field=[&](std::string_view name) {
    const auto it=fields.find(name);
    if(it==fields.end()) throw std::runtime_error("Missing MID-360 point field "+std::string(name));
    const auto field=it->second;
    const std::uint32_t size=field.type==8 ? 8 : field.type==7 ? 4 : field.type==2 ? 1 : 0;
    if(!size || field.offset>step || size>step-field.offset)
      throw std::runtime_error("Invalid MID-360 point field "+std::string(name));
    return field;
  };
  const auto x=field("x"),y=field("y"),z=field("z"),intensity=field("intensity");
  const auto timestamp=field("timestamp"),tag=field("tag"),line=field("line");
  if(x.type!=7 || y.type!=7 || z.type!=7 || (intensity.type!=7 && intensity.type!=2) ||
      timestamp.type!=8 || tag.type!=2 || line.type!=2)
    throw std::runtime_error("Unexpected MID-360 PointCloud2 field types");
  const auto scalar=[](Bytes point,Field field) {
    auto column=point.substr(field.offset);
    return field.type==7 ? Take<float>(column) : static_cast<float>(Take<std::uint8_t>(column));
  };
  for(std::uint32_t row=0;row<height;++row) {
    for(std::uint32_t col=0;col<width;++col) {
      const auto bytes=data.substr(std::size_t(row)*row_step+std::size_t(col)*step,step);
      const auto px=scalar(bytes,x),py=scalar(bytes,y),pz=scalar(bytes,z);
      if(!std::isfinite(px) || !std::isfinite(py) || !std::isfinite(pz) || (px==0 && py==0 && pz==0))
        continue;
      auto timestamp_bytes=bytes.substr(timestamp.offset);
      const auto time=Take<double>(timestamp_bytes);
      if(!std::isfinite(time) || time<=0 || time>4e18)
        throw std::runtime_error("Invalid PointCloud2 point timestamp");
      // This recording stores epoch nanoseconds in float64. Quantization near
      // a scan's header timestamp can round the earliest point below the header.
      const auto offset=std::llround(time)-static_cast<std::int64_t>(stamp);
      if(offset < -256 || offset>=1000000000)
        throw std::runtime_error("PointCloud2 point timestamp is outside its scan");
      scan.AddTimed({px,py,pz,scalar(bytes,intensity)},static_cast<std::uint64_t>(std::max(0ll,offset)),
        static_cast<std::uint8_t>(bytes[tag.offset]),static_cast<std::uint8_t>(bytes[line.offset]));
    }
  }
  scan.Write(stamp);
}

void WriteIilabsScan(Bytes payload,std::uint64_t stamp,ScanWriter & scan) {
  RosPointCloudView reader(payload);
  WritePointCloud(reader,stamp,scan);
}

void WriteDrivingScan(CdrView & reader,ScanWriter & scan) {
  const auto stamp=reader.Stamp();
  WritePointCloud(reader,stamp,scan);
}

void ConvertDrivingArchive(const fs::path & source,const fs::path & stage,const std::function<bool()> & keep_running) {
  constexpr ExampleFile database{"driving.db3",kMid360DrivingDbBytes,nullptr,nullptr,
    "rosbag2_2024_04_16-14_17_01/rosbag2_2024_04_16-14_17_01_0.db3"};
  const auto scratch=stage/"db";
  fs::create_directory(scratch);
  UnpackExampleArchive(source,scratch,&database,1,keep_running,true);
  {
    sqlite3 * handle=nullptr;
    const auto open=sqlite3_open_v2((scratch/database.name).u8string().c_str(),&handle,SQLITE_OPEN_READONLY,nullptr);
    const std::unique_ptr<sqlite3,decltype(&sqlite3_close)> db(handle,sqlite3_close);
    if(open!=SQLITE_OK) throw std::runtime_error("Cannot open MID-360 driving recording");
    constexpr auto query=
      "SELECT t.name, m.data FROM messages m JOIN topics t ON m.topic_id=t.id "
      "WHERE t.serialization_format='cdr' AND ((t.name='/livox/lidar' AND t.type='sensor_msgs/msg/PointCloud2') "
      "OR (t.name='/livox/imu' AND t.type='sensor_msgs/msg/Imu')) ORDER BY m.timestamp,m.id";
    sqlite3_stmt * raw=nullptr;
    const auto prepare=sqlite3_prepare_v2(db.get(),query,-1,&raw,nullptr);
    const std::unique_ptr<sqlite3_stmt,decltype(&sqlite3_finalize)> rows(raw,sqlite3_finalize);
    if(prepare!=SQLITE_OK) throw std::runtime_error("Cannot read MID-360 driving topics");
    ScanWriter scan(stage);
    std::ofstream imu(stage/kMid360ImuFile);
    imu<<std::setprecision(std::numeric_limits<double>::max_digits10);
    std::size_t imu_count=0;
    for(int status=sqlite3_step(rows.get());status!=SQLITE_DONE;status=sqlite3_step(rows.get())) {
      CheckRunning(keep_running);
      if(status!=SQLITE_ROW) throw std::runtime_error("Cannot read MID-360 driving message");
      const auto name=reinterpret_cast<const char *>(sqlite3_column_text(rows.get(),0));
      const auto * payload=reinterpret_cast<const char *>(sqlite3_column_blob(rows.get(),1));
      const auto size=sqlite3_column_bytes(rows.get(),1);
      if(!name || !payload || size<4) throw std::runtime_error("Missing MID-360 driving message");
      CdrView reader({payload,static_cast<std::size_t>(size)});
      if(std::string_view(name)=="/livox/lidar") WriteDrivingScan(reader,scan);
      else {
        const auto stamp=reader.Stamp();
        reader.Read(104,8); // Orientation and covariance.
        const std::array<double,3> gyro{reader.Scalar<double>(),reader.Scalar<double>(),reader.Scalar<double>()};
        reader.Read(72,8); // Angular velocity covariance.
        const std::array<double,3> accel{reader.Scalar<double>(),reader.Scalar<double>(),reader.Scalar<double>()};
        WriteImuSample(imu,stamp,accel,gyro,imu_count);
      }
    }
    imu.close();
    if(!imu || !imu_count) throw std::runtime_error("No MID-360 driving IMU samples were saved");
  }
  fs::remove_all(scratch);
}
}

void ConvertMid360Recording(const fs::path & source,const fs::path & stage,ExamplePreparation preparation,
    const std::function<bool()> & keep_running,const fs::path & metadata,std::string_view scene) {
  const std::uint16_t little_endian=1;
  if(*reinterpret_cast<const unsigned char *>(&little_endian)!=1)
    throw std::runtime_error("MID-360 examples require little-endian playback");
  if(preparation==ExamplePreparation::LivoxBag || preparation==ExamplePreparation::IilabsBag) {
    const bool iilabs=preparation==ExamplePreparation::IilabsBag;
    ConvertLivoxBag(source,stage,iilabs,keep_running);
    if(iilabs) {
      std::ofstream mount(stage/kExampleLioTranslationFile);
      mount<<"0 0 0\n";
      if(!mount) throw std::runtime_error("Cannot save the IILABS LiDAR-to-IMU calibration");
    }
  } else if(preparation==ExamplePreparation::ElevatorVigs) {
    ScanWriter scan(stage);
    ReadVigsScans(source,scene,keep_running,[&](const VigsScan & frame) {
      for(std::size_t i=0;i<frame.points.size();++i) {
        const auto & p=frame.points[i];
        if(!std::isfinite(p[0]) || !std::isfinite(p[1]) || !std::isfinite(p[2]) ||
            !std::isfinite(p[3]) || (p[0]==0 && p[1]==0 && p[2]==0)) continue;
        scan.AddTimed(p,frame.timestamps[i]-frame.stamp,0,0);
      }
      scan.Write(frame.stamp);
    });
    std::ofstream imu(stage/kMid360ImuFile);
    imu<<std::setprecision(std::numeric_limits<double>::max_digits10);
    std::size_t count=0;
    ReadVigsMotion(metadata,stage,scene,keep_running,[&](std::uint64_t time,const std::array<double,3> & accel,
        const std::array<double,3> & gyro) {WriteImuSample(imu,time,accel,gyro,count);});
    imu.close();
    if(!imu || count<200) throw std::runtime_error("Elevator-VIGS IMU data is incomplete");
  } else if(preparation==ExamplePreparation::LivoxSqlite) ConvertDrivingArchive(source,stage,keep_running);
  else throw std::invalid_argument("Unknown MID-360 recording format");
}

ImuTimeline ReadMid360Imu(const fs::path & stage,const std::function<bool()> & keep_running) {
  std::ifstream input(stage/kMid360ImuFile);
  if(!input) throw std::runtime_error("Saved MID-360 IMU data is missing");
  ImuTimeline result;
  result.topic="/livox/imu";
  result.frame_id=sensor_frame;
  result.recording_lidar_frame=sensor_frame;
  std::vector<ImuObservation> samples;
  for(std::string line;std::getline(input,line);) {
    if(samples.size()%256==0) CheckRunning(keep_running);
    ImuObservation sample;
    auto & a=sample.acceleration;
    auto & g=sample.angular_velocity;
    std::istringstream fields(line);
    std::string trailing;
    if(samples.size()>=1000000 || !(fields>>sample.timestamp_ns>>a.x>>a.y>>a.z>>g.x>>g.y>>g.z) ||
        sample.timestamp_ns<0 || sample.timestamp_ns>4000000000000000000ll || fields>>trailing)
      throw std::runtime_error("Invalid saved MID-360 IMU samples");
    sample.acceleration_valid=sample.gyro_valid=true;
    samples.push_back(sample);
    result.received_timestamps.push_back(sample.timestamp_ns);
  }
  if(!input.eof() || samples.empty()) throw std::runtime_error("Saved MID-360 IMU data is incomplete");
  std::sort(result.received_timestamps.begin(),result.received_timestamps.end());
  NormalizeLivoxImuAcceleration(samples);
  result.samples=EstimateImuGravity(samples);
  return result;
}
}
