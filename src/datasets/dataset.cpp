#include "lidar_viewer/dataset.hpp"
#include "lidar_viewer/roi.hpp"
#include "public_dataset.hpp"
#include <cmath>
#include <boost/property_tree/json_parser.hpp>
#include <algorithm>
#include <array>
#include <cstring>
#include <fstream>
#include <limits>
#include <map>
#include <regex>
#include <set>
#include <sstream>
#include <stdexcept>

namespace lidar_viewer
{
namespace
{
using Tree=boost::property_tree::ptree;
constexpr std::size_t kMaxPoints=20000000;
Tree Json(const fs::path & path)
{
  if (fs::file_size(path)>8*1024*1024) throw std::runtime_error("Dataset JSON is too large: "+path.u8string());
  std::ifstream file(path);Tree tree;boost::property_tree::read_json(file,tree);return tree;
}
fs::path Inside(const fs::path & root,const std::string & name)
{
  const auto path=fs::weakly_canonical(root/fs::u8path(name));
  const auto relative=path.lexically_relative(fs::weakly_canonical(root));
  if (relative.empty() || *relative.begin()==".." || relative.is_absolute())
    throw std::runtime_error("Dataset file must stay inside its folder");
  return path;
}
std::uint64_t Integer(std::istream & in,unsigned bytes)
{
  std::uint64_t value=0;
  for (unsigned i=0;i<bytes;++i) {const auto c=in.get();if (c<0) throw std::runtime_error("Truncated NumPy header");value|=std::uint64_t(c)<<(8*i);}
  return value;
}
double Scalar(const char * bytes,std::size_t width,char type,bool big=false)
{
  std::array<char,8> value{};
  const std::uint16_t endian=1;const bool host_little=*reinterpret_cast<const unsigned char *>(&endian)==1;
  if (big==host_little) std::reverse_copy(bytes,bytes+width,value.begin());else std::copy(bytes,bytes+width,value.begin());
  if (type=='f' || type=='F') {if (width==4) {float x;std::memcpy(&x,value.data(),4);return x;}
    if (width==8) {double x;std::memcpy(&x,value.data(),8);return x;}}
  if (type=='u' || type=='U') {if(width==1) return static_cast<unsigned char>(bytes[0]);
    if(width==2) {std::uint16_t x;std::memcpy(&x,value.data(),2);return x;}
    if(width==4) {std::uint32_t x;std::memcpy(&x,value.data(),4);return x;}
    if(width==8) {std::uint64_t x;std::memcpy(&x,value.data(),8);return static_cast<double>(x);}}
  if (type=='i' || type=='I') {if(width==1) return static_cast<signed char>(bytes[0]);
    if(width==2) {std::int16_t x;std::memcpy(&x,value.data(),2);return x;}
    if(width==4) {std::int32_t x;std::memcpy(&x,value.data(),4);return x;}
    if(width==8) {std::int64_t x;std::memcpy(&x,value.data(),8);return static_cast<double>(x);}}
  throw std::runtime_error("Unsupported numeric point format");
}
struct Array
{
  std::ifstream file;std::size_t rows{},columns{},width{};char type{};bool big{};
  explicit Array(const fs::path & path):file(path,std::ios::binary) {
    char magic[6];file.read(magic,6);
    if (!file || std::memcmp(magic,"\x93NUMPY",6)) throw std::runtime_error("Invalid NumPy file: "+path.u8string());
    const int version=file.get(),minor=file.get();(void)minor;
    if (version<1 || version>3) throw std::runtime_error("Unsupported NumPy version");
    const auto size=Integer(file,version==1 ? 2 : 4);
    if (size>65536) throw std::runtime_error("NumPy header exceeds 64 KiB");
    std::string header(static_cast<std::size_t>(size),' ');file.read(header.data(),static_cast<std::streamsize>(size));
    std::smatch match;
    if (!file || !std::regex_search(header,match,std::regex("['\"]descr['\"]\\s*:\\s*['\"]([<>=|])([fiu])([1248])['\"]")))
      throw std::runtime_error("Only numeric NumPy arrays are supported (no objects or pickle)");
    big=match[1]==">";type=match.str(2)[0];width=static_cast<std::size_t>(std::stoul(match[3]));
    if (!std::regex_search(header,std::regex("['\"]fortran_order['\"]\\s*:\\s*False")))
      throw std::runtime_error("NumPy array must use C row order");
    if (!std::regex_search(header,match,std::regex("['\"]shape['\"]\\s*:\\s*\\(\\s*([0-9]+)\\s*,\\s*([0-9]*)\\s*,?\\s*\\)")))
      throw std::runtime_error("Expected a one- or two-dimensional NumPy array");
    rows=static_cast<std::size_t>(std::stoull(match[1]));columns=match[2].length() ? static_cast<std::size_t>(std::stoull(match[2])) : 1;
    if (rows>kMaxPoints || columns<1 || columns>64 || width>8) throw std::runtime_error("NumPy shape exceeds viewer limits");
    const auto offset=file.tellg();
    if (offset<0 || fs::file_size(path)-static_cast<std::uintmax_t>(offset)!=rows*columns*width)
      throw std::runtime_error("NumPy payload size does not match its shape");
  }
};
FrameData Numpy(const fs::path & path, bool preserve_source_intensity, std::vector<float> & raw_reflectivity)
{
  Array array(path);
  if (array.type!='f' || (array.width!=4 && array.width!=8) || (array.columns!=3 && array.columns!=4))
    throw std::runtime_error("Point arrays must be float32/float64 N x 3 or N x 4");
  FrameData frame;frame.points.resize(array.rows);
  frame.has_source_intensity = array.columns == 4;
  const std::uint16_t endian=1;
  const bool packed=array.columns==4 && array.width==4 && !array.big && *reinterpret_cast<const unsigned char *>(&endian)==1;
  if(packed) {
    static_assert(sizeof(KittiPoint)==16,"Packed XYZI required");
    array.file.read(reinterpret_cast<char *>(frame.points.data()),static_cast<std::streamsize>(frame.points.size()*sizeof(KittiPoint)));
    if(!array.file) throw std::runtime_error("Truncated NumPy point payload");
  }
  else {
    // Convert bounded blocks instead of making one stream call per point.
    const auto stride=array.columns*array.width;
    constexpr std::size_t block_rows=16384;
    std::vector<char> block(block_rows*stride);
    for(std::size_t begin=0;begin<array.rows;begin+=block_rows) {
      const auto count=std::min(block_rows,array.rows-begin);
      array.file.read(block.data(),static_cast<std::streamsize>(count*stride));
      if(!array.file) throw std::runtime_error("Truncated NumPy point payload");
      for(std::size_t i=0;i<count;++i) {
        const auto * data=block.data()+i*stride;
        frame.points[begin+i]={static_cast<float>(Scalar(data,array.width,'f',array.big)),
          static_cast<float>(Scalar(data+array.width,array.width,'f',array.big)),
          static_cast<float>(Scalar(data+2*array.width,array.width,'f',array.big)),
          array.columns==4 ? static_cast<float>(Scalar(data+3*array.width,array.width,'f',array.big)) : 1.f};
      }
    }
  }
  if(!array.file) throw std::runtime_error("Truncated point array: "+path.u8string());
  if (path.filename() != "coord.npy" || frame.has_source_intensity) return frame;

  const auto intensity = path.parent_path() / "intensity.npy";
  const auto reflectivity = path.parent_path() / "reflectivity.npy";
  const bool legacy_intensity = fs::is_regular_file(intensity);
  if (!legacy_intensity && (!preserve_source_intensity || !fs::is_regular_file(reflectivity)))
    return frame;

  Array values(legacy_intensity ? intensity : reflectivity);
  if (values.rows != array.rows || values.columns != 1)
    throw std::runtime_error("Intensity array does not match coordinate count");
  frame.has_source_intensity = true;
  if (!legacy_intensity) raw_reflectivity.reserve(array.rows);
  constexpr std::size_t block_rows=16384;
  std::vector<char> block(block_rows*values.width);
  for(std::size_t begin=0;begin<array.rows;begin+=block_rows) {
    const auto count=std::min(block_rows,array.rows-begin);
    values.file.read(block.data(),static_cast<std::streamsize>(count*values.width));
    if(!values.file) throw std::runtime_error("Truncated intensity array");
    for(std::size_t i=0;i<count;++i) {
      const float value=static_cast<float>(Scalar(block.data()+i*values.width,values.width,values.type,values.big));
      if(legacy_intensity) frame.points[begin+i].intensity=value;
      else raw_reflectivity.push_back(value);
    }
  }
  if (!values.file) throw std::runtime_error("Truncated intensity array");
  return frame;
}
FrameData Pcd(const fs::path & path, bool preserve_source_intensity, std::vector<float> & raw_reflectivity)
{
  std::ifstream file(path,std::ios::binary);std::vector<std::string> names;std::vector<std::size_t> sizes,counts;
  std::vector<char> types;std::size_t points=0,width=0,height=1,header_size=0;std::string format,line;
  while (std::getline(file,line)) {
    header_size+=line.size()+1;if(header_size>65536) throw std::runtime_error("PCD header exceeds 64 KiB");
    std::istringstream row(line);std::string key;row>>key;if (key.empty() || key[0]=='#') continue;
    if(key=="FIELDS" || key=="FIELD") {std::string v;while(row>>v) names.push_back(v);}
    else if(key=="SIZE") {std::size_t v;while(row>>v) sizes.push_back(v);}
    else if(key=="TYPE") {char v;while(row>>v) types.push_back(v);}
    else if(key=="COUNT") {std::size_t v;while(row>>v) counts.push_back(v);}
    else if(key=="POINTS") row>>points;else if(key=="WIDTH") row>>width;else if(key=="HEIGHT") row>>height;
    else if(key=="DATA") {row>>format;break;}
  }
  if (!points && width<=kMaxPoints && height<=kMaxPoints && height && width<=kMaxPoints/height) points=width*height;
  if (counts.empty()) counts.assign(names.size(),1);
  if (names.empty() || names.size()>64 || sizes.size()!=names.size() || types.size()!=names.size() || counts.size()!=names.size() || points>kMaxPoints)
    throw std::runtime_error("Invalid PCD fields or point count");
  std::vector<std::size_t> offsets(names.size()),columns(names.size());std::size_t stride=0,fields=0;
  std::array<int,4> selected{{-1,-1,-1,-1}};
  int reflectivity = -1, ring = -1, time_ns = -1;
  for(std::size_t i=0;i<names.size();++i) {
    if((sizes[i]!=1 && sizes[i]!=2 && sizes[i]!=4 && sizes[i]!=8) || counts[i]<1 || counts[i]>64)
      throw std::runtime_error("Invalid PCD field size");
    offsets[i]=stride;columns[i]=fields;stride+=sizes[i]*counts[i];fields+=counts[i];
    for(int j=0;j<4;++j) if(names[i]==std::array<const char *,4>{{"x","y","z","intensity"}}[static_cast<std::size_t>(j)]) selected[static_cast<std::size_t>(j)]=static_cast<int>(i);
    if (names[i] == "reflectivity") reflectivity = static_cast<int>(i);
    if (counts[i]==1 && (names[i]=="ring" || names[i]=="scan_id")) ring=static_cast<int>(i);
    if (counts[i]==1 && names[i]=="timestamp_ns") time_ns=static_cast<int>(i);
  }
  if(selected[0]<0 || selected[1]<0 || selected[2]<0 || (format!="binary" && format!="ascii"))
    throw std::runtime_error("PCD needs x/y/z fields and binary or ascii data; binary_compressed is not supported");
  FrameData frame;frame.points.reserve(points);std::vector<char> bytes;std::vector<double> values(fields);
  frame.has_source_intensity = selected[3] >= 0;
  const bool save_reflectivity = preserve_source_intensity && !frame.has_source_intensity && reflectivity >= 0;
  if (save_reflectivity) {
    frame.has_source_intensity = true;
    raw_reflectivity.reserve(points);
  }
  const std::uint16_t endian=1;
  bool packed=format=="binary" && ring<0 && time_ns<0 && stride==sizeof(KittiPoint) && *reinterpret_cast<const unsigned char *>(&endian)==1;
  for(std::size_t j=0;j<4 && packed;++j) {
    const auto field=selected[j];
    packed=field>=0 && offsets[static_cast<std::size_t>(field)]==j*4 && sizes[static_cast<std::size_t>(field)]==4 &&
      types[static_cast<std::size_t>(field)]=='F' && counts[static_cast<std::size_t>(field)]==1;
  }
  if(packed) {
    frame.points.resize(points);
    file.read(reinterpret_cast<char *>(frame.points.data()),static_cast<std::streamsize>(points*sizeof(KittiPoint)));
    if(!file) throw std::runtime_error("Truncated PCD data");
    return frame;
  }
  const char * record=nullptr;
  const auto read_field = [&](std::size_t field) {
    return format == "binary" ? Scalar(record + offsets[field], sizes[field], types[field]) : values[columns[field]];
  };
  // Keep memory bounded even for large PCD records; never retain a second cloud.
  const auto block_rows=std::max<std::size_t>(1,1048576/stride);
  if(format=="binary") bytes.resize(std::min(points,block_rows)*stride);
  for(std::size_t i=0;i<points;++i) {
    if(format=="binary") {
      if(i%block_rows==0) {
        const auto count=std::min(points-i,block_rows);
        file.read(bytes.data(),static_cast<std::streamsize>(count*stride));
        if(!file) throw std::runtime_error("Truncated PCD data");
      }
      record=bytes.data()+(i%block_rows)*stride;
    }
    else for(auto & value:values) if(!(file>>value)) throw std::runtime_error("Invalid ASCII PCD data");
    std::array<float,4> point{{0,0,0,1}};
    for (std::size_t j = 0; j < point.size(); ++j)
      if (selected[j] >= 0) point[j] = static_cast<float>(read_field(static_cast<std::size_t>(selected[j])));
    if (save_reflectivity) raw_reflectivity.push_back(read_field(static_cast<std::size_t>(reflectivity)));
    frame.points.push_back({point[0],point[1],point[2],point[3]});
    if (ring>=0) {
      const auto value=read_field(static_cast<std::size_t>(ring));
      frame.point_rings.push_back(value>=0 && value<256 && std::floor(value)==value ?
        static_cast<std::uint16_t>(value) : UINT16_MAX);
    }
    if (time_ns>=0) {
      const auto value=read_field(static_cast<std::size_t>(time_ns));
      frame.point_times_ns.push_back(value>0 && value<=4e18 ? static_cast<std::int64_t>(value) : 0);
    }
  }
  return frame;
}
FrameData BinaryXyzi(const fs::path & path, bool with_ring=false)
{
  const auto bytes=fs::file_size(path);
  const auto stride=with_ring ? 20u : sizeof(KittiPoint);
  if(bytes%stride || bytes/stride>kMaxPoints)
    throw std::runtime_error(with_ring ? "nuScenes points must contain float32 XYZI + ring (20 bytes per point)" :
      "BIN points must contain float32 XYZI records (16 bytes per point)");
  FrameData frame;frame.points.resize(static_cast<std::size_t>(bytes/stride));
  std::ifstream input(path,std::ios::binary);
  if(with_ring) {
    frame.point_rings.reserve(frame.points.size());
    std::array<std::array<float,5>,16384> block{};
    for(std::size_t begin=0;begin<frame.points.size();begin+=block.size()) {
      const auto count=std::min(block.size(),frame.points.size()-begin);
      input.read(reinterpret_cast<char *>(block.data()),static_cast<std::streamsize>(count*stride));
      if(!input) throw std::runtime_error("Truncated nuScenes point cloud");
      for(std::size_t i=0;i<count;++i) {
        frame.points[begin+i]={block[i][0],block[i][1],block[i][2],block[i][3]};
        const float ring=block[i][4];
        frame.point_rings.push_back(ring>=0 && ring<256 && std::floor(ring)==ring ?
          static_cast<std::uint16_t>(ring) : UINT16_MAX);
      }
    }
  } else input.read(reinterpret_cast<char *>(frame.points.data()),static_cast<std::streamsize>(bytes));
  if(!input) throw std::runtime_error("Cannot read BIN point cloud: "+path.u8string());
  return frame;
}
void Add(std::vector<FrameHandle> & frames,const fs::path & root,const fs::path & points,const fs::path & metadata,const std::string & name={})
{
  if (!fs::is_regular_file(points)) throw std::runtime_error("Missing dataset sample: "+points.u8string());
  auto sample=std::make_shared<DatasetSample>();sample->root=root;sample->metadata=metadata;
  sample->name=name.empty() ? points.stem().u8string() : name;sample->coordinate_space="stored";sample->annotation_status="unlabeled";
  if(sample->name.size()>512) throw std::runtime_error("Dataset sample name exceeds 512 bytes");
  for(auto & c:sample->name) if(static_cast<unsigned char>(c)<32) c=' ';
  if(fs::is_regular_file(metadata)) {
    const auto info=Json(metadata);sample->coordinate_space=info.get<std::string>("coordinate_space","sensor");
    sample->annotation_status=info.get<std::string>("annotation_status",info.get<std::string>("label_type","unlabeled"));
    sample->category=info.get<std::string>("category","");sample->source=info.get<std::string>("source.path",info.get<std::string>("source_bag",""));
    if(const auto hints=info.get_child_optional("labeling.regions")) for(const auto & entry:*hints) {
      const auto name=entry.second.get<std::string>("class_name","");
      if(name.size()>128 || sample->class_hints.size()>=128) throw std::runtime_error("Class hints exceed review limits");
      if(!name.empty() && std::find(sample->class_hints.begin(),sample->class_hints.end(),name)==sample->class_hints.end()) sample->class_hints.push_back(name);
    }
    sample->source_frame=info.get<std::size_t>("source.frame_number",info.get<std::size_t>("frame_index",0));
    sample->point_count=info.get<std::size_t>("point_count",0);
    if(!sample->source_frame) if(const auto index=info.get_optional<std::size_t>("source.frame_index")) sample->source_frame=*index+1;
    if(sample->source.size()>32768 || sample->coordinate_space.size()>64 || sample->annotation_status.size()>256 || sample->category.size()>256)
      throw std::runtime_error("Dataset metadata field exceeds viewer limits");
  }
  for(const auto & labels:{points.parent_path()/"segment.npy",root/"labels"/fs::u8path(points.stem().u8string()+".npy")})
    if(fs::is_regular_file(labels)) {sample->labels=labels;break;}
  public_dataset::Describe(points,*sample);
  FrameHandle frame;frame.path=points;frame.format=points.extension()==".npy" ? InputFormat::Numpy : points.extension()==".bin" ? InputFormat::DatasetXyzi : InputFormat::Pcd;
  if(sample->format==DatasetSample::Format::NuScenes) {
    const auto name=points.filename().u8string();const auto separator=name.rfind("__");
    if(separator!=std::string::npos) {
      const auto end=name.find('.',separator+2);const auto stamp=name.substr(separator+2,end-separator-2);
      if(stamp.size()>=15 && stamp.size()<=16 && stamp.find_first_not_of("0123456789")==std::string::npos) {
        const auto micros=std::stoll(stamp);
        if(micros<=std::numeric_limits<std::int64_t>::max()/1000) frame.bag_timestamp_ns=micros*1000;
      }
    }
  }
  frame.label=sample->name;frame.dataset_sample=sample;frames.push_back(std::move(frame));
}
void AddFile(std::vector<FrameHandle> & frames,const fs::path & points)
{
  auto root=points.parent_path();
  if((root.filename()=="points" || root.filename()=="pointcloud") &&
      (fs::is_directory(root.parent_path()/"metadata") || fs::is_directory(root.parent_path()/"labels") || fs::is_regular_file(root.parent_path()/"metadata.json"))) root=root.parent_path();
  const auto metadata=points.filename()=="coord.npy" && fs::is_regular_file(root/"meta.json") ? root/"meta.json" : root/"metadata"/fs::u8path(points.stem().u8string()+".json");
  Add(frames,root,points,metadata);
}
// Compare digit runs by value without integer conversion or overflow.
bool NaturalLess(const std::string & a,const std::string & b)
{
  std::size_t i=0,j=0;
  while(i<a.size() && j<b.size()) {
    if(a[i]>='0' && a[i]<='9' && b[j]>='0' && b[j]<='9') {
      auto end_a=i,end_b=j;while(end_a<a.size() && a[end_a]>='0' && a[end_a]<='9') ++end_a;
      while(end_b<b.size() && b[end_b]>='0' && b[end_b]<='9') ++end_b;
      auto first_a=i,first_b=j;while(first_a<end_a && a[first_a]=='0') ++first_a;while(first_b<end_b && b[first_b]=='0') ++first_b;
      if(end_a-first_a!=end_b-first_b) return end_a-first_a<end_b-first_b;
      const int compared=a.compare(first_a,end_a-first_a,b,first_b,end_b-first_b);
      if(compared) return compared<0;
      i=end_a;j=end_b;
    } else {if(a[i]!=b[j]) return static_cast<unsigned char>(a[i])<static_cast<unsigned char>(b[j]);++i;++j;}
  }
  if(i!=a.size() || j!=b.size()) return i==a.size();
  return a<b; // Deterministic ties for zero-padded spellings.
}
void Scan(const fs::path & root,std::vector<FrameHandle> & frames,InputLoadState * load,bool include_bin,unsigned depth=0)
{
  if(load) load->CheckCancelled();
  if(depth>32) throw std::runtime_error("Dataset nesting exceeds 32 folders");
  if(fs::is_directory(root/"samples/LIDAR_TOP")) {
    Scan(root/"samples/LIDAR_TOP",frames,load,include_bin,depth+1);return;
  }
  if(fs::is_regular_file(root/"metadata.json")) {
    const auto manifest=Json(root/"metadata.json");
    if(manifest.get<std::string>("schema","")=="lidar_studio.roi_dataset") {
      if(manifest.get<std::string>("status","")!="complete") throw std::runtime_error("Dataset export is incomplete");
      for(const auto & entry:manifest.get_child("samples")) {
        if(load) load->CheckCancelled();
        const auto & sample=entry.second;
        auto points=Inside(root,sample.get<std::string>("points"));
        if(!fs::is_regular_file(points)) points=Inside(root,sample.get<std::string>("pcd"));
        Add(frames,root,points,Inside(root,sample.get<std::string>("metadata")),sample.get<std::string>("id",""));
      }
      return;
    }
  }
  if(fs::is_regular_file(root/"coord.npy")) {Add(frames,root,root/"coord.npy",root/"meta.json",root.filename().u8string());return;}
  std::vector<fs::path> children,files;
  for(const auto & entry:fs::directory_iterator(root,fs::directory_options::skip_permission_denied)) {
    if(entry.is_symlink()) continue;
    if(entry.is_directory()) children.push_back(entry.path());
    else if(entry.is_regular_file() && (IsDatasetFile(entry.path()) || ((include_bin || public_dataset::PointDirectory(root)) && entry.path().extension()==".bin"))) files.push_back(entry.path());
  }
  const auto by_name=[](const fs::path & a,const fs::path & b) {return NaturalLess(a.filename().u8string(),b.filename().u8string());};
  std::sort(files.begin(),files.end(),by_name);std::sort(children.begin(),children.end(),by_name);
  for(const auto & file:files) {
    if(load) load->CheckCancelled();
    const auto stem=file.stem().u8string();
    if(stem=="intensity" || stem=="reflectivity" || stem=="segment" || stem=="weak_segment" || stem=="ring" || stem=="point_time" || stem=="point_index" || stem=="draft_segment" || stem=="label_confidence" || stem=="source_cache_point_index") continue;
    if(file.extension()==".pcd" && fs::is_regular_file(file.parent_path()/fs::u8path(file.stem().u8string()+".npy"))) continue;
    AddFile(frames,file);
  }
  for(const auto & child:children) {
    const auto name=child.filename().u8string();
    if(name==".lidar_studio_trash" || name=="labels" || name=="annotations" || name=="metadata" || name==".git" || name=="__pycache__" || name=="voxels" || name=="image_2" || name=="image_3" || name=="calib" || name=="label_2") continue;
    // Native nuScenes trees contain camera/radar assets alongside LIDAR_TOP.
    if((root.filename()=="samples" || root.filename()=="sweeps") && fs::is_directory(root/"LIDAR_TOP") && name!="LIDAR_TOP") continue;
    if(name=="training" && !fs::is_directory(child/"velodyne")) continue;
    if(name=="sweeps" && fs::is_directory(root/"samples/LIDAR_TOP")) continue; // Root opens keyframes; sweeps may be opened explicitly.
    Scan(child,frames,load,include_bin,depth+1);
  }
}
}  // namespace
bool IsDatasetFile(const fs::path & path) {return path.extension()==".npy" || path.extension()==".pcd";}
bool IsNativeDatasetDirectory(const fs::path & path) {return public_dataset::PointDirectory(path);}
std::vector<FrameHandle> ResolveDatasetFrames(const fs::path & path,InputLoadState * load,bool include_bin)
{
  if((path.filename()=="points" || path.filename()=="pointcloud") && fs::is_regular_file(path.parent_path()/"metadata.json"))
    return ResolveDatasetFrames(path.parent_path(),load,include_bin);
  std::vector<FrameHandle> frames;
  if(fs::is_regular_file(path)) {
    if(!IsDatasetFile(path) && !((include_bin || public_dataset::PointDirectory(path.parent_path())) && path.extension()==".bin")) throw std::runtime_error("Choose an NPY, PCD or XYZI BIN point cloud");
    AddFile(frames,path);
  } else Scan(path,frames,load,include_bin);
  std::map<std::string,std::size_t> names;
  for(const auto & frame:frames) ++names[frame.label];
  for(auto & frame:frames) if(names[frame.label]>1) {
    const auto prefix=frame.dataset_sample->root.lexically_relative(path).generic_u8string();
    if(!prefix.empty() && prefix!=".") frame.label=frame.dataset_sample->root.filename().u8string()==frame.label ? prefix : prefix+"/"+frame.label;
  }
  std::stable_sort(frames.begin(),frames.end(),[](const FrameHandle & a,const FrameHandle & b) {
    return a.label==b.label ? NaturalLess(a.path.generic_u8string(),b.path.generic_u8string()) : NaturalLess(a.label,b.label);
  });
  // Scans runs perception on raw native clouds. Samples (include_bin) reviews
  // their supplied labels without applying alignment or detection to annotations.
  if(!include_bin) for(auto & frame:frames) {
    const auto format=frame.dataset_sample->format;
    if(format==DatasetSample::Format::Generic) continue;
    frame.format=format==DatasetSample::Format::NuScenes ? InputFormat::NuScenesXyzir : InputFormat::KittiXyzi;
    frame.dataset_sample.reset();
  }
  return frames;
}
FrameData LoadDatasetFrame(const FrameHandle & handle, bool preserve_source_intensity)
{
  std::vector<float> raw_reflectivity;
  auto frame = handle.format == InputFormat::Numpy ? Numpy(handle.path, preserve_source_intensity, raw_reflectivity) :
    (handle.format == InputFormat::DatasetXyzi || handle.format == InputFormat::NuScenesXyzir) ?
    BinaryXyzi(handle.path,handle.format==InputFormat::NuScenesXyzir || (handle.dataset_sample &&
      handle.dataset_sample->format==DatasetSample::Format::NuScenes)) :
    Pcd(handle.path, preserve_source_intensity, raw_reflectivity);
  frame.timestamp_ns=handle.bag_timestamp_ns;
  if(!handle.dataset_sample) {
    if(!raw_reflectivity.empty())
      frame.source_intensities=std::make_shared<const std::vector<float>>(std::move(raw_reflectivity));
    return frame;
  }
  auto annotation=std::make_shared<DatasetAnnotations>();
  const auto root=handle.path.parent_path();
  const auto sample=handle.dataset_sample;
  bool draft_metadata=false;
  try {
    if(sample) public_dataset::ReadAnnotations(*sample,frame.points.size(),*annotation);
    if(sample && fs::is_regular_file(sample->metadata)) {
      const auto meta=Json(sample->metadata);
      const auto status=meta.get<std::string>("annotation_status","")+" "+meta.get<std::string>("label_type","")+" "+meta.get<std::string>("annotation.state","");
      for(const auto * word:{"weak","draft","pseudo","predicted"}) draft_metadata|=status.find(word)!=std::string::npos;
      if(const auto classes=meta.get_child_optional("classes")) {
        int id=0;for(const auto & entry:*classes) {
          const auto name=entry.second.get_value<std::string>();
          if(name.size()>128 || id>=256) throw std::runtime_error("Class names exceed review limits");
          annotation->class_names.emplace_back(id++,name);
        }
      }
      if(const auto target=meta.get_optional<int>("target_class_id"))
        annotation->class_names.emplace_back(*target,meta.get<std::string>("category","Class "+std::to_string(*target)));
    }
    const auto manual=sample ? sample->labels : fs::path{};
    for(const auto & file:{manual,root/"draft_segment.npy",root/"weak_segment.npy"}) {
      if(sample && sample->format==DatasetSample::Format::SemanticKitti && !sample->labels.empty()) break;
      if(file.empty() || !fs::is_regular_file(file)) continue;
      if(file.extension()==".label") continue; // Already decoded by the native dataset adapter.
      Array values(file);
      if(values.rows!=frame.points.size() || values.columns!=1 || (values.type!='i' && values.type!='u'))
        throw std::runtime_error("Point labels must be N integers in the same order as points: "+file.u8string());
      std::vector<std::int32_t> labels;labels.reserve(values.rows);bool known=false;
      constexpr std::size_t block_rows=16384;
      std::vector<char> block(block_rows*values.width);
      for(std::size_t begin=0;begin<values.rows;begin+=block_rows) {
        const auto count=std::min(block_rows,values.rows-begin);
        values.file.read(block.data(),static_cast<std::streamsize>(count*values.width));
        if(!values.file) throw std::runtime_error("Truncated point label array: "+file.u8string());
        for(std::size_t i=0;i<count;++i) {
          const auto value=Scalar(block.data()+i*values.width,values.width,values.type,values.big);
          if(!std::isfinite(value) || value < -1 || value>65535) throw std::runtime_error("Label IDs must be -1 or 0..65535");
          labels.push_back(static_cast<std::int32_t>(value));known|=value>=0;
        }
      }
      annotation->point_labels=std::move(labels);annotation->source=file.filename().u8string();annotation->draft=file!=manual || draft_metadata;
      if(known) break;
    }
    const auto box_name=fs::u8path(handle.path.stem().u8string()+".json");
    const auto boxes=sample && fs::is_regular_file(sample->root/"annotations"/box_name) ?
      sample->root/"annotations"/box_name : root/"annotations.json";
    if(fs::is_regular_file(boxes)) {
      const auto info=Json(boxes);
      if(sample && sample->coordinate_space!="stored" && info.get<std::string>("coordinate_space",sample->coordinate_space)!=sample->coordinate_space)
        throw std::runtime_error("Box annotation coordinate space differs from points");
      const auto vector=[](const Tree & tree) {
        if(tree.size()!=3) throw std::runtime_error("Annotation vectors need three numbers");
        auto it=tree.begin();Vec3 p;p.x=(it++)->second.get_value<float>();p.y=(it++)->second.get_value<float>();p.z=it->second.get_value<float>();return p;
      };
      for(const auto & entry:info.get_child("boxes")) {
        if(annotation->boxes.size()>=4096) throw std::runtime_error("Too many annotation boxes");
        const auto & data=entry.second;RoiBox box;
        box.name=data.get<std::string>("class_name");box.center=vector(data.get_child("center_m"));box.size=vector(data.get_child("size_m"));box.yaw_deg=data.get<float>("yaw_deg");ValidateRoiBox(box);
        annotation->boxes.push_back({box.name,box.center,box.size,box.yaw_deg});
      }
      annotation->box_annotations=true;
    }
  } catch(const std::exception & error) {
    annotation->error=error.what();std::vector<std::int32_t>().swap(annotation->point_labels);std::vector<DatasetBox>().swap(annotation->boxes);
  }
  // Keep sidecar values in lockstep when invalid XYZ samples are discarded.
  if(!annotation->point_labels.empty()) {
    const bool have_reflectivity = !raw_reflectivity.empty();
    std::size_t retained=0;
    for(std::size_t i=0;i<frame.points.size();++i) {
      const auto p=frame.points[i];if(!std::isfinite(p.x)||!std::isfinite(p.y)||!std::isfinite(p.z)) continue;
      frame.points[retained]=p;annotation->point_labels[retained]=annotation->point_labels[i];
      if (have_reflectivity) raw_reflectivity[retained] = raw_reflectivity[i];
      ++retained;
    }
    frame.points.resize(retained);annotation->point_labels.resize(retained);
    if (have_reflectivity) raw_reflectivity.resize(retained);
  }
  if (!raw_reflectivity.empty())
    frame.source_intensities = std::make_shared<const std::vector<float>>(std::move(raw_reflectivity));
  if(!annotation->point_labels.empty()) {
    std::vector<std::size_t> counts(65537);
    for(const auto label:annotation->point_labels) ++counts[static_cast<std::size_t>(label+1)];
    for(std::size_t i=0;i<counts.size();++i) if(counts[i]) annotation->label_counts.emplace_back(static_cast<int>(i)-1,counts[i]);
  }
  frame.annotations=std::move(annotation);return frame;
}
}  // namespace lidar_viewer
