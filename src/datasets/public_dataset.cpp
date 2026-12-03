#include "public_dataset.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <fstream>
#include <sstream>
#include <stdexcept>

namespace lidar_viewer::public_dataset {
namespace {
using Format=DatasetSample::Format;
using Matrix=std::array<double,9>;
constexpr Matrix identity{1,0,0,0,1,0,0,0,1};
Vec3 Apply(const Matrix & m,const Vec3 & p) {
  return {static_cast<float>(m[0]*p.x+m[1]*p.y+m[2]*p.z),
    static_cast<float>(m[3]*p.x+m[4]*p.y+m[5]*p.z),
    static_cast<float>(m[6]*p.x+m[7]*p.y+m[8]*p.z)};
}
Matrix Inverse(const Matrix & m) {
  const double det=m[0]*(m[4]*m[8]-m[5]*m[7])-m[1]*(m[3]*m[8]-m[5]*m[6])+m[2]*(m[3]*m[7]-m[4]*m[6]);
  if(!std::isfinite(det) || std::abs(det)<1e-8) throw std::runtime_error("Invalid KITTI calibration rotation");
  Matrix r{m[4]*m[8]-m[5]*m[7],m[2]*m[7]-m[1]*m[8],m[1]*m[5]-m[2]*m[4],
    m[5]*m[6]-m[3]*m[8],m[0]*m[8]-m[2]*m[6],m[2]*m[3]-m[0]*m[5],
    m[3]*m[7]-m[4]*m[6],m[1]*m[6]-m[0]*m[7],m[0]*m[4]-m[1]*m[3]};
  for(auto & value:r) value/=det;
  return r;
}
void KittiBoxes(const DatasetSample & sample,DatasetAnnotations & result) {
  if(!fs::is_regular_file(sample.boxes)) return; // Official test split has no labels.
  if(fs::file_size(sample.boxes)>4*1024*1024 || !fs::is_regular_file(sample.calibration) ||
      fs::file_size(sample.calibration)>65536) throw std::runtime_error("KITTI labels require a matching calib/<frame>.txt");
  Matrix rect=identity,rotation{};Vec3 translation{};bool have_rect=false,have_transform=false;
  std::ifstream calib(sample.calibration);std::string line;
  while(std::getline(calib,line)) {
    std::istringstream row(line);std::string key;row>>key;
    if(key=="R0_rect:" || key=="R_rect:") {
      for(auto & value:rect) if(!(row>>value) || !std::isfinite(value)) throw std::runtime_error("Invalid KITTI rectification");
      have_rect=true;
    } else if(key=="Tr_velo_to_cam:" || key=="Tr_velo_cam:") {
      std::array<double,12> values{};
      for(auto & value:values) if(!(row>>value) || !std::isfinite(value)) throw std::runtime_error("Invalid KITTI extrinsics");
      rotation={values[0],values[1],values[2],values[4],values[5],values[6],values[8],values[9],values[10]};
      translation={static_cast<float>(values[3]),static_cast<float>(values[7]),static_cast<float>(values[11])};have_transform=true;
    }
  }
  if(!have_rect || !have_transform) throw std::runtime_error("KITTI calibration needs R0_rect and Tr_velo_to_cam");
  const auto inverse_rect=Inverse(rect),inverse_rotation=Inverse(rotation);
  std::ifstream labels(sample.boxes);
  while(std::getline(labels,line)) {
    if(line.find_first_not_of(" \t\r")==std::string::npos) continue;
    if(result.boxes.size()>=4096) throw std::runtime_error("Too many KITTI boxes");
    std::istringstream row(line);std::string name;row>>name;
    if(name=="DontCare") continue; // 2D ignore region, not a valid 3D annotation.
    std::array<double,14> value{};
    for(auto & number:value) if(!(row>>number) || !std::isfinite(number)) throw std::runtime_error("Invalid KITTI object label");
    const auto h=value[7],w=value[8],length=value[9],yaw=value[13];
    if(name.size()>128 || h<=0 || w<=0 || length<=0 || std::max({h,w,length})>100)
      throw std::runtime_error("Invalid KITTI box dimensions");
    const Vec3 camera{static_cast<float>(value[10]),static_cast<float>(value[11]-h*.5),static_cast<float>(value[12])};
    const auto center=Apply(inverse_rotation,Apply(inverse_rect,camera)-translation);
    const auto heading=Apply(inverse_rotation,Apply(inverse_rect,{static_cast<float>(std::cos(yaw)),0,static_cast<float>(-std::sin(yaw))}));
    const auto angle=std::atan2(heading.y,heading.x)*180.f/3.14159265358979323846f;
    if(!std::isfinite(center.x) || !std::isfinite(center.y) || !std::isfinite(center.z) || !std::isfinite(angle))
      throw std::runtime_error("Nonfinite KITTI box after calibration");
    result.boxes.push_back({name,center,{static_cast<float>(length),static_cast<float>(w),static_cast<float>(h)},angle});
  }
  result.source="KITTI label_2 + calib";result.box_annotations=true;
}
}  // namespace

bool PointDirectory(const fs::path & path) {
  const auto name=path.filename();
  const auto root=path.parent_path();
  return (name=="velodyne" && (fs::is_directory(root/"labels") || fs::is_directory(root/"calib") ||
    fs::is_directory(root/"label_2") || root.parent_path().filename()=="sequences")) ||
    (name=="LIDAR_TOP" && (root.filename()=="samples" || root.filename()=="sweeps"));
}
void Describe(const fs::path & points,DatasetSample & sample) {
  if(points.extension()!=".bin") return;
  const auto directory=points.parent_path(),root=directory.parent_path();
  const auto label_name=fs::u8path(points.stem().u8string()+".label");
  const auto text_name=fs::u8path(points.stem().u8string()+".txt");
  if(directory.filename()=="LIDAR_TOP" && (root.filename()=="samples" || root.filename()=="sweeps")) {
    sample.format=Format::NuScenes;sample.root=root.parent_path();sample.source="nuScenes / LIDAR_TOP (XYZI + ring)";
    sample.coordinate_space="sensor";
  } else if(directory.filename()=="velodyne" && (fs::is_directory(root/"label_2") || fs::is_directory(root/"calib"))) {
    sample.format=Format::KittiObject;sample.root=root;sample.source="KITTI Object";sample.coordinate_space="sensor";
    sample.boxes=root/"label_2"/text_name;sample.calibration=root/"calib"/text_name;
  } else if(directory.filename()=="velodyne" && (fs::is_directory(root/"labels") || root.parent_path().filename()=="sequences")) {
    sample.format=Format::SemanticKitti;sample.root=root;sample.source="SemanticKITTI";sample.coordinate_space="sensor";
    const auto path=root/"labels"/label_name;
    if(fs::is_regular_file(path)) sample.labels=path;
  }
}
void ReadAnnotations(const DatasetSample & sample,std::size_t count,DatasetAnnotations & result) {
  if(sample.format==Format::KittiObject) KittiBoxes(sample,result);
  if(sample.format!=Format::SemanticKitti || sample.labels.empty()) return;
  if(fs::file_size(sample.labels)!=count*4) throw std::runtime_error("SemanticKITTI labels must match the point count (uint32 per point)");
  std::vector<unsigned char> bytes(count*4);std::ifstream file(sample.labels,std::ios::binary);
  file.read(reinterpret_cast<char *>(bytes.data()),static_cast<std::streamsize>(bytes.size()));
  if(!file) throw std::runtime_error("Truncated SemanticKITTI labels");
  result.point_labels.resize(count);
  // The high 16 bits are instance IDs, not semantic classes. Decode LE explicitly.
  for(std::size_t i=0;i<count;++i) result.point_labels[i]=bytes[i*4] | (int(bytes[i*4+1])<<8);
  result.class_names={{0,"unlabeled"},{1,"outlier"},{10,"car"},{11,"bicycle"},{13,"bus"},{15,"motorcycle"},
    {16,"on-rails"},{18,"truck"},{20,"other-vehicle"},{30,"person"},{31,"bicyclist"},{32,"motorcyclist"},
    {40,"road"},{44,"parking"},{48,"sidewalk"},{49,"other-ground"},{50,"building"},{51,"fence"},
    {52,"other-structure"},{60,"lane-marking"},{70,"vegetation"},{71,"trunk"},{72,"terrain"},{80,"pole"},
    {81,"traffic-sign"},{99,"other-object"},{252,"moving-car"},{253,"moving-bicyclist"},{254,"moving-person"},
    {255,"moving-motorcyclist"},{256,"moving-on-rails"},{257,"moving-bus"},{258,"moving-truck"},{259,"moving-other-vehicle"}};
  result.source="SemanticKITTI semantic IDs (lower 16 bits)";
}
}  // namespace lidar_viewer::public_dataset
