#include "lidar_viewer/dataset.hpp"
#include "lidar_viewer/dataset_curation.hpp"
#include <chrono>
#include <cmath>
#include <fstream>
#include <iostream>
#include <limits>
#include <stdexcept>

namespace {
void Check(bool condition,const char * message) {if(!condition) throw std::runtime_error(message);}
void Text(const fs::path & path,const std::string & value) {fs::create_directories(path.parent_path());std::ofstream file(path);file<<value;}
template<class T> void Binary(const fs::path & path,const std::vector<T> & values) {
  fs::create_directories(path.parent_path());std::ofstream file(path,std::ios::binary);
  file.write(reinterpret_cast<const char *>(values.data()),static_cast<std::streamsize>(values.size()*sizeof(T)));
}
}
int main() {
  const auto root=fs::temp_directory_path()/fs::u8path("studio-public-datasets-한글-"+
    std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
  try {
    const auto semantic=root/"semantic/sequences/00";
    const std::vector<KittiPoint> scan{{1,2,3,42},{4,5,6,84},{std::numeric_limits<float>::quiet_NaN(),0,0,99}};
    Binary(semantic/"velodyne/000000.bin",scan);
    Binary<std::uint32_t>(semantic/"labels/000000.label",{(7u<<16)|40u,(123u<<16)|30u,(42u<<16)|10u});
    Text(semantic/"velodyne/draft_segment.npy","A draft sidecar must never override supplied native labels");
    Text(semantic/"voxels/000000.bin","not a point cloud");
    auto review=lidar_viewer::ResolveDatasetFrames(root/"semantic",nullptr,true);
    Check(review.size()==1 && review[0].dataset_sample->source=="SemanticKITTI","Native SemanticKITTI indexing failed");
    auto frame=LoadFrame(review[0]);
    Check(frame.points.size()==2 && frame.annotations->point_labels==std::vector<std::int32_t>({40,30}),"Instance bits or invalid XYZ corrupted semantic labels");
    Check(frame.source_intensities && *frame.source_intensities==std::vector<float>({42,84}),"Label filtering lost source reflectivity");
    Check(frame.annotations->class_names.size()>20 && frame.annotations->label_counts.size()==2,"SemanticKITTI class names/counts missing");
    const auto scans=ResolveInputFrames(root/"semantic");
    Check(scans.size()==1 && !scans[0].dataset_sample && !LoadFrame(scans[0]).annotations,"Scans must allow perception on native data");
    Binary<std::uint32_t>(semantic/"labels/000000.label",{40});
    frame=LoadFrame(review[0]);Check(!frame.annotations->error.empty() && frame.annotations->point_labels.empty(),"Mismatched native labels were accepted");

    const auto kitti=root/"kitti/training";
    Binary(kitti/"velodyne/000001.bin",scan);
    Text(kitti/"calib/000001.txt","R0_rect: 1 0 0 0 1 0 0 0 1\nTr_velo_to_cam: 0 -1 0 1 0 0 -1 2 1 0 0 3\n");
    Text(kitti/"label_2/000001.txt","Car 0 0 0 0 0 100 100 2 2 4 1 3 13 0\nDontCare -1 -1 -10 0 0 1 1 -1 -1 -1 -1000 -1000 -1000 -10\n");
    review=lidar_viewer::ResolveDatasetFrames(root/"kitti",nullptr,true);
    Check(review.size()==1 && review[0].dataset_sample->source=="KITTI Object","KITTI training layout not recognized");
    frame=LoadFrame(review[0]);
    Check(frame.annotations->error.empty() && frame.annotations->boxes.size()==1 && frame.annotations->box_annotations,"KITTI object labels missing");
    const auto & box=frame.annotations->boxes[0];
    Check(box.class_name=="Car" && std::abs(box.center.x-10)<1e-5 && std::abs(box.center.y)<1e-5 &&
      std::abs(box.center.z)<1e-5 && std::abs(box.yaw_deg+90)<1e-4 && box.size.x==4 && box.size.y==2 && box.size.z==2,
      "KITTI bottom-centered camera boxes were not calibrated into sensor coordinates");
    const auto trash=lidar_viewer::TrashDatasetSample(review[0]);
    Check(!fs::exists(kitti/"label_2/000001.txt") && fs::exists(kitti/"calib/000001.txt"),"Curation must move the per-frame label and preserve calibration");
    lidar_viewer::RestoreDatasetSample(trash);Check(fs::exists(kitti/"label_2/000001.txt"),"Native annotation restore failed");
    fs::remove(kitti/"calib/000001.txt");
    Check(!LoadFrame(review[0]).annotations->error.empty(),"Missing calibration must report a label error");

    const auto nuscenes=root/"nuscenes";
    const auto cloud=nuscenes/"samples/LIDAR_TOP/sensor__1234567890000000.pcd.bin";
    Binary<float>(cloud,{1,2,3,42,7,4,5,6,84,8});
    Text(nuscenes/"samples/RADAR_FRONT/not-lidar.bin","garbage");
    Text(nuscenes/"lidarseg/v1.0-mini/label.bin","labels are not point records");
    Binary<float>(nuscenes/"sweeps/LIDAR_TOP/sensor__1234567889000000.pcd.bin",{1,2,3,42,0});
    review=lidar_viewer::ResolveDatasetFrames(nuscenes,nullptr,true);
    Check(review.size()==1 && review[0].dataset_sample->source.find("nuScenes")==0,"nuScenes root must index LIDAR_TOP keyframes only");
    frame=LoadFrame(review[0],FrameIntensity::Original);
    Check(frame.points.size()==2 && frame.points[1].x==4 && frame.points[1].intensity==84,"nuScenes fifth ring field leaked into XYZI");
    Check(frame.timestamp_ns==1234567890000000000LL,"nuScenes microsecond timestamps were lost");
    auto playback=ResolveInputFrames(cloud);
    Check(playback.size()==1 && playback[0].format==InputFormat::NuScenesXyzir && !playback[0].dataset_sample,
      "Opening an individual nuScenes BIN did not preserve raw Scans mode");
    Check(!LoadFrame(playback[0]).annotations && LoadFrame(playback[0]).points.size()==2,"nuScenes Scans cannot run detection");
    Check(ResolveInputFrames(nuscenes/"sweeps/LIDAR_TOP").size()==1,"Explicit nuScenes sweeps indexing failed");
    Text(cloud,"malformed");
    bool rejected=false;try {LoadFrame(playback[0]);} catch(const std::exception &) {rejected=true;}
    Check(rejected,"Malformed five-field points were accepted");
    fs::remove_all(root);std::cout<<"Native dataset smoke checks passed\n";return 0;
  } catch(const std::exception & error) {fs::remove_all(root);std::cerr<<error.what()<<'\n';return 1;}
}
