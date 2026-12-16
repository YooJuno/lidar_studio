#include "vigs_clip.hpp"
#include "lidar_viewer/example_dataset.hpp"

#include <archive.h>
#include <archive_entry.h>
#include <algorithm>
#include <cmath>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <locale>
#include <memory>
#include <regex>
#include <sstream>
#include <stdexcept>
#include <string_view>

namespace lidar_viewer {
namespace {
namespace fs=std::filesystem;
using Archive=std::unique_ptr<archive,decltype(&archive_read_free)>;
std::string Root(std::string_view scene) {
  if(scene!="Office1" && scene!="Office2") throw std::runtime_error("Unknown Elevator-VIGS recording");
  return "real/"+std::string(scene)+"/";
}

void Require(archive * input,int result,const char * operation) {
  if(result==ARCHIVE_OK) return;
  const char * detail=archive_error_string(input);
  throw std::runtime_error(detail ? std::string(operation)+": "+detail : operation);
}

Archive NewZip() {
  Archive zip(archive_read_new(),archive_read_free);
  if(!zip) throw std::runtime_error("Cannot allocate the Elevator-VIGS ZIP reader");
  Require(zip.get(),archive_read_support_format_zip(zip.get()),"Cannot read Elevator-VIGS ZIP");
  return zip;
}

Archive OpenZip(const fs::path & file) {
  auto zip=NewZip();
#ifdef _WIN32
  const auto result=archive_read_open_filename_w(zip.get(),file.c_str(),65536);
#else
  const auto result=archive_read_open_filename(zip.get(),file.c_str(),65536);
#endif
  Require(zip.get(),result,"Cannot open Elevator-VIGS ZIP");
  return zip;
}

std::string EntryData(archive * zip,archive_entry * item,std::size_t maximum) {
  const auto size=archive_entry_size(item);
  if(archive_entry_filetype(item)!=AE_IFREG || archive_entry_hardlink(item) ||
     archive_entry_is_encrypted(item)>0 || size<0 || static_cast<std::uint64_t>(size)>maximum)
    throw std::runtime_error("Invalid Elevator-VIGS archive member");
  std::string data(static_cast<std::size_t>(size),'\0');
  std::size_t offset=0;
  while(offset<data.size()) {
    const auto read=archive_read_data(zip,data.data()+offset,data.size()-offset);
    if(read<=0) throw std::runtime_error("Incomplete Elevator-VIGS archive member");
    offset+=static_cast<std::size_t>(read);
  }
  char end{};
  if(archive_read_data(zip,&end,1)!=0) throw std::runtime_error("Invalid Elevator-VIGS archive member length");
  return data;
}

template<class Receive> void Entries(archive * zip,const std::function<bool()> & keep_running,Receive receive) {
  for(;;) {
    if(!keep_running()) throw std::runtime_error("Download canceled");
    archive_entry * entry=nullptr;
    const auto status=archive_read_next_header(zip,&entry);
    if(status==ARCHIVE_EOF) break;
    Require(zip,status,"Cannot read Elevator-VIGS archive header");
    const auto * path=archive_entry_pathname_utf8(entry);
    if(path) receive(std::string_view(path),entry);
  }
}

// NumPy uses a Python-literal header. The publisher's three arrays are C-order
// little-endian v1 files, with a fixed set of element types and dimensions.
std::string_view NpyData(const std::string & file,std::string_view type,std::size_t columns) {
  if(file.size()<10 || file.compare(0,8,"\x93NUMPY\x01\x00",8)!=0)
    throw std::runtime_error("Unsupported Elevator-VIGS NumPy format");
  const auto length=static_cast<unsigned char>(file[8])+256u*static_cast<unsigned char>(file[9]);
  if(length>file.size()-10) throw std::runtime_error("Incomplete Elevator-VIGS NumPy header");
  const std::string header=file.substr(10,length);
  const auto shape=header.find("'shape':");
  const auto left=header.find('(',shape),right=header.find(')',left);
  if(header.find("'descr': '"+std::string(type)+"'")==std::string::npos ||
      header.find("'fortran_order': False")==std::string::npos || right==std::string::npos)
    throw std::runtime_error("Unexpected Elevator-VIGS array layout");
  std::istringstream dimensions(header.substr(left+1,right-left-1));
  dimensions.imbue(std::locale::classic());
  std::size_t rows{},width{};
  char comma{};
  if(!(dimensions>>rows>>comma) || comma!=',' || !rows || rows>100000 ||
      (columns!=1 && (!(dimensions>>width) || width!=columns)))
    throw std::runtime_error("Unexpected Elevator-VIGS array dimensions");
  if(dimensions>>comma) throw std::runtime_error("Unexpected Elevator-VIGS array rank");
  const auto data=std::string_view(file).substr(10+length);
  const auto element=type=="<f4" ? sizeof(float) : sizeof(std::uint64_t);
  if(data.size()!=rows*columns*element) throw std::runtime_error("Truncated Elevator-VIGS NumPy array");
  return data;
}

std::uint64_t SecondsToNs(const std::string & text) {
  std::istringstream input(text);
  input.imbue(std::locale::classic());
  long double seconds{};
  char extra{};
  if(!(input>>seconds) || input>>extra || !std::isfinite(seconds) || seconds<=0 || seconds>=4e9)
    throw std::runtime_error("Invalid Elevator-VIGS timestamp");
  return static_cast<std::uint64_t>(std::llround(seconds*1e9L));
}

VigsScan DecodeScan(const std::string & bytes,std::uint64_t stamp,const std::function<bool()> & keep_running) {
  auto zip=NewZip();
  Require(zip.get(),archive_read_open_memory(zip.get(),bytes.data(),bytes.size()),"Cannot read Elevator-VIGS NPZ");
  std::string xyz,intensity,time;
  Entries(zip.get(),keep_running,[&](std::string_view path,archive_entry * entry) {
    auto & output=path=="data.npy" ? xyz : path=="intensity.npy" ? intensity : time;
    if((path!="data.npy" && path!="intensity.npy" && path!="timestamp.npy") || !output.empty())
      throw std::runtime_error("Unexpected Elevator-VIGS NPZ member");
    output=EntryData(zip.get(),entry,2*1024*1024);
  });
  const auto coordinates=NpyData(xyz,"<f4",3);
  const auto reflectivity=NpyData(intensity,"<f4",1);
  const auto stamps=NpyData(time,"<u8",1);
  const auto count=coordinates.size()/(3*sizeof(float));
  if(reflectivity.size()!=count*sizeof(float) || stamps.size()!=count*sizeof(std::uint64_t))
    throw std::runtime_error("Elevator-VIGS point arrays have unequal lengths");
  VigsScan scan;
  scan.stamp=stamp;
  scan.points.resize(count);
  scan.timestamps.resize(count);
  std::memcpy(scan.timestamps.data(),stamps.data(),stamps.size());
  for(std::size_t i=0;i<count;++i) {
    if(scan.timestamps[i]<stamp || scan.timestamps[i]-stamp>=1000000000u)
      throw std::runtime_error("Elevator-VIGS point time falls outside the scan");
    auto & point=scan.points[i];
    std::memcpy(point.data(),coordinates.data()+i*3*sizeof(float),3*sizeof(float));
    std::memcpy(point.data()+3,reflectivity.data()+i*sizeof(float),sizeof(float));
  }
  return scan;
}

std::array<std::uint64_t,2> ControlWindow(const std::string & json,const char * key) {
  const std::regex pattern(std::string("\"")+key+"\"\\s*:\\s*\\[\\s*([0-9.]+)\\s*,\\s*([0-9.]+)\\s*\\]");
  std::smatch match;
  if(!std::regex_search(json,match,pattern)) throw std::runtime_error("Missing Elevator-VIGS control window");
  const auto start=SecondsToNs(match[1]),end=SecondsToNs(match[2]);
  if(start>=end) throw std::runtime_error("Unordered Elevator-VIGS control window");
  return {start,end};
}

} // namespace

void ReadVigsScans(const fs::path & archive,std::string_view scene,const std::function<bool()> & keep_running,
    const std::function<void(const VigsScan &)> & receive) {
  auto zip=OpenZip(archive);
  const auto prefix=Root(scene)+"lidar/";
  std::uint64_t previous=0;
  Entries(zip.get(),keep_running,[&](std::string_view path,archive_entry * entry) {
    if(path.substr(0,prefix.size())!=prefix || path.size()<=prefix.size()+4 ||
        path.substr(path.size()-4)!=".npz") return;
    const auto stamp=SecondsToNs(std::string(path.substr(prefix.size(),path.size()-prefix.size()-4)));
    if(stamp<=previous) throw std::runtime_error("Unordered Elevator-VIGS scans");
    previous=stamp;
    const auto data=EntryData(zip.get(),entry,4*1024*1024);
    receive(DecodeScan(data,stamp,keep_running));
  });
  if(!previous) throw std::runtime_error("No Elevator-VIGS point clouds were found");
}

void ReadVigsMotion(const fs::path & archive,const fs::path & stage,std::string_view scene,
    const std::function<bool()> & keep_running,
    const std::function<void(std::uint64_t,const std::array<double,3> &,const std::array<double,3> &)> & receive) {
  auto zip=OpenZip(archive);
  std::string imu,control;
  const auto root=Root(scene);
  Entries(zip.get(),keep_running,[&](std::string_view path,archive_entry * entry) {
    if(path.substr(0,root.size())!=root) return;
    const auto name=path.substr(root.size());
    if(name=="imu.txt") {
      if(!imu.empty()) throw std::runtime_error("Duplicate Elevator-VIGS IMU file");
      imu=EntryData(zip.get(),entry,32*1024*1024);
    } else if(name=="control_points.json") {
      if(!control.empty()) throw std::runtime_error("Duplicate Elevator-VIGS control file");
      control=EntryData(zip.get(),entry,65536);
    }
  });
  const auto before=ControlWindow(control,"B1"),after=ControlWindow(control,"C1");
  if(before[1]>=after[0]) throw std::runtime_error("Elevator-VIGS control windows overlap");
  std::istringstream rows(imu);
  std::uint64_t previous=0;
  for(std::string line;std::getline(rows,line);) {
    if(!keep_running()) throw std::runtime_error("Download canceled");
    if(line.empty() || line.front()=='#') continue;
    std::replace(line.begin(),line.end(),',',' ');
    std::istringstream row(line);
    row.imbue(std::locale::classic());
    std::string stamp,trailing;
    std::array<double,3> accel{},gyro{};
    if(!(row>>stamp>>gyro[0]>>gyro[1]>>gyro[2]>>accel[0]>>accel[1]>>accel[2]) || row>>trailing)
      throw std::runtime_error("Invalid Elevator-VIGS IMU row");
    const auto time=SecondsToNs(stamp);
    if(time<=previous) throw std::runtime_error("Unordered Elevator-VIGS IMU samples");
    previous=time;
    receive(time,accel,gyro);
  }
  if(!previous) throw std::runtime_error("No Elevator-VIGS IMU samples were found");
  std::ofstream height(stage/kExampleHeightReferenceFile);
  height.imbue(std::locale::classic());
  height<<(scene=="Office1" ? 14.27 : 16.78)<<'\t'<<before[0]<<'\t'<<before[1]<<'\t'<<after[0]<<'\t'<<after[1]<<'\n';
  std::ofstream mount(stage/kExampleLioTranslationFile);
  mount<<"-0.0254 0.0330 0.0221\n";
  if(!height || !mount) throw std::runtime_error("Cannot save Elevator-VIGS reference data");
}
}
