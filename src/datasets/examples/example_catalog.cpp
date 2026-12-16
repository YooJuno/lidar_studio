#include "lidar_viewer/example_dataset.hpp"
#include <algorithm>
#include <iterator>
#include <stdexcept>

namespace lidar_viewer {
const std::array<ExampleFile,6> & DrivingExampleFiles() {
  static constexpr std::array<ExampleFile,6> files{{
    {"000000.bin",1994688,"bf272996d5b6d25cc5589e1089137cb20a98b63bd4823a7fea5631b359f6d68c"},
    {"000001.bin",1993680,"d937cb1bc1ce9ca4e03ccaf69b7537e175c625ecef631b6d668b96aee002faa8"},
    {"000002.bin",1991648,"35ff6de88522818c44984113a3cbf9663e36dae8ae5d0f13f3dfb3bd389d15f2"},
    {"000003.bin",1986672,"7325ce02b1270bee72f4e11bf933cef4747edbf7671c8bdddee93fdec30dee8f"},
    {"000004.bin",1983504,"7d056c5acfbdb56f6c8cc78afb4db6dd0619acb54dd7d4e9cdce7abc4ad6238f"},
    {"000005.bin",1982784,"40eb337a4dc11381be53cfcbd005423dc3ff78f657bf90cbe8ab5e56a7043436"}
  }};return files;
}

namespace {
constexpr ExampleFile urban_files[]{
#include "example_urbanv2x.inc"
};
constexpr ExampleFile hdl32_files[]{
#include "example_hdl32.inc"
};
constexpr ExampleFile at128_files[]{
#include "example_at128.inc"
};
constexpr ExampleFile urban_roadside_scans[]{
#include "example_urban_rsi2.inc"
};
constexpr ExampleFile boreas_traffic[]{
#include "example_boreas_traffic.inc"
};
constexpr ExampleFile boreas_pedestrians[]{
#include "example_boreas_pedestrians.inc"
};
constexpr ExampleFile boreas_winter[]{
#include "example_boreas_winter.inc"
};
constexpr auto urban_source="TAS Lab, Hong Kong Polytechnic University";
constexpr auto urban_license="CC BY-NC-SA 4.0 (non-commercial)";
constexpr auto hdl32_url="https://huggingface.co/datasets/polyutaslab/UrbanV2X/resolve/71a5320fd03b42026fd2b6154ae9e84653c9de08/hkstp_s_01/lidar/hdl32/";
constexpr auto xt32_url="https://huggingface.co/datasets/polyutaslab/UrbanV2X/resolve/71a5320fd03b42026fd2b6154ae9e84653c9de08/hkstp_s_01/lidar/xt32/";
constexpr auto at128_url="https://huggingface.co/datasets/polyutaslab/UrbanV2X/resolve/71a5320fd03b42026fd2b6154ae9e84653c9de08/hkstp_s_02/lidar/at128p/";
constexpr auto ouster_url="https://data.ouster.io/sdk-samples/Rev-06-fw23/";
constexpr auto ouster_license="CC BY-NC-SA 2.0 (non-commercial)";
constexpr auto boreas_source="Autonomous Space Robotics Lab, University of Toronto";
constexpr auto boreas_objects_url="https://boreas.s3.us-west-2.amazonaws.com/boreas-objects-v1/lidar/";
constexpr auto boreas_coverage="360 x 40 deg / vehicle-mounted";
constexpr auto xt32_coverage="360 x 31 deg / tilted front mount";
constexpr auto hdl32_coverage="360 x 41.3 deg / roof-mounted";
constexpr auto at128_coverage="120 x 25.4 deg / forward-facing";
constexpr auto heightfusion_source="Bingwen Wang et al. / Figshare";
constexpr auto figshare_url="https://ndownloader.figshare.com/files/";
constexpr auto grandtour_source="Robotic Systems Lab, ETH Zurich / GrandTour authors";
constexpr auto grandtour_url="https://huggingface.co/datasets/leggedrobotics/grand_tour_dataset/resolve/af6b6dd6f91696f8ec8c98134e195514834911b2/";
constexpr auto grandtour_coverage="360 x 31 deg / ANYmal D with Boxi";
constexpr auto grandtour_license="CC BY-SA 4.0";
constexpr auto grandtour_alignment="Published Hesai-to-Boxi rotation; estimated sensor height";
constexpr DisplayAlignment grandtour_mount{-89.636875f,-.038255f,179.323984f,.55f};
constexpr ExampleFile grandtour_eth{"grandtour-eth-2.tar",2498754560,
  "102743e19c49d59ac8d3715d9f187b07349dd69bdaee2c9541b51174ff9dcd8a",nullptr,nullptr,
  "2024-10-01-11-47-44/data/hesai_points_undistorted.tar?download=true"};
constexpr ExampleFile grandtour_albis{"grandtour-alb-3.tar",1333422080,
  "f8ee265c1f9f3f181c87d496c9607c8d658734d6a12bf4acd2f31ae642d272ef",nullptr,nullptr,
  "2024-11-15-12-06-03/data/hesai_points_undistorted.tar?download=true"};
constexpr ExampleFile grandtour_industrial{"grandtour-spx-1.tar",1650606080,
  "dddd19c8f0376bf28c1a4f7eb1e559cb6da6849d88c2491521e6bcb5d2f6e478",nullptr,nullptr,
  "2024-11-02-17-10-25/data/hesai_points_undistorted.tar?download=true"};
constexpr ExampleFile grandtour_eth_files[]{grandtour_eth,{"adis-imu.tar",10557440,
  "cff55470001645ff654f4b2d5916b119421a9e726cf19e0663e8de7fceefde7e",nullptr,nullptr,
  "2024-10-01-11-47-44/data/adis_imu.tar?download=true"}};
constexpr ExampleFile grandtour_albis_files[]{grandtour_albis,{"adis-imu.tar",8652800,
  "d45e5fc59f183cbdf181d14cabb5b135bb0501c23e509470e2aa1d07749bd4be",nullptr,nullptr,
  "2024-11-15-12-06-03/data/adis_imu.tar?download=true"}};
constexpr ExampleFile grandtour_industrial_files[]{grandtour_industrial,{"adis-imu.tar",10147840,
  "ec659357e20a1c052f27c19373cbe448043bea5543c019c64d1fd9e0626dbeda",nullptr,nullptr,
  "2024-11-02-17-10-25/data/adis_imu.tar?download=true"}};
constexpr auto mid360_sensor="Livox MID-360";
constexpr auto mid360_coverage="360 x 59 deg / non-repetitive";
constexpr ExampleFile iilabs_elevator{"iilabs-elevator.bag",2199605248,nullptr,nullptr,nullptr,
  "livox_elevator_2025-02-06-18-13-55.bag","67acd808-831b5000"};
constexpr ExampleFile vigs_office1_files[]{
  {"office1-lidar.zip",681064278,"cb4d2c946ac85f1db6d286384ce4c2cd4fae58ff62a6b3c19015928f6cbfd807",
    nullptr,nullptr,"real/Office1_lidar.zip?download=true"},
  {"office1-sensors.zip",626297068,"3fbf52b5aafa89cb672c116b275a17edb6749c32b1b8a73e356c3fa2f24c5566",
    nullptr,nullptr,"real/Office1.zip?download=true"},
};
constexpr ExampleFile vigs_office2_files[]{
  {"office2-lidar.zip",449018762,"9c4f43bb363c9c8fad2a02f98121890f88f0629e03e0b434f61da503fc2cba88",
    nullptr,nullptr,"real/Office2_lidar.zip?download=true"},
  {"office2-sensors.zip",474619544,"d6e8d5465e29737f8809144ffc2e1b0f248c6ab1ab5416165877a30b250aa55a",
    nullptr,nullptr,"real/Office2.zip?download=true"},
};
constexpr auto elevator_source="Yifan Zhang et al. / Shanghai Jiao Tong University";
constexpr auto elevator_url="https://huggingface.co/datasets/xiaofan0100/Elevator-LIO-Dataset/resolve/972a33f0f02a9a04c283bcf664b33bed989ee2cf/";
constexpr auto elevator_license="CC BY 4.0";
constexpr DisplayAlignment elevator_mount{-90.f,0.f,0.f,.15f};
constexpr auto elevator_alignment="Published LiDAR-to-vehicle yaw; sensor height from vehicle calibration";
constexpr ExampleFile mid360_driving{"mid360-driving.zip",517088133,
  "f8f89eebf2aaf9cc1d465bfa5451bbb599cd92d079b59949104bb4e5cb619bdd",nullptr,nullptr,
  "rosbag2_2024_04_16-14_17_01.zip?download=1"};
constexpr auto elevator_project="https://huggingface.co/datasets/xiaofan0100/Elevator-LIO-Dataset";
constexpr ExampleRecordingInfo ElevatorDetails(const char * location,const char * description) {
  return {location,description,elevator_project,
    "Timestamped XYZI scans, per-point timing, and synchronized MID-360 IMU",ExampleImuAvailability::Playback};
}
struct ElevatorRecording {
  ExampleKind kind;
  ExampleFile file;
  const char * id;
  const char * profile;
  const char * ui_id;
  const char * label;
  std::size_t scan_count;
  std::size_t source_point_messages;
  ExampleRecordingInfo details;
};
// Download sizes, hashes, and LiDAR message counts from the pinned publisher revision.
constexpr ElevatorRecording elevator_recordings[]{
  {ExampleKind::Mid360CampusLong,
    {"Campus1.bag",1090123731,"915c59a4a3cb0b49fc3cdbe924ab025da2d6a50f907d0748047852126758c6f7"},
    "mid360-campus1-v1","example-mid360-campus1","example_mid360_campus_long","Campus1 · Extended campus route",
    2808,14038,ElevatorDetails("Campus building","Campus1. Extended multi-floor route through a campus building and a reflective elevator.")},
  {ExampleKind::Mid360Campus2,
    {"Campus2.bag",2739794218,"be6062b32ab3b4454683c9b747809cad19cee7481f3de3df8abd237bb1d68456"},
    "mid360-campus2-v1","example-mid360-campus2","example_mid360_campus2","Campus2 · Campus elevator",
    0,35281,ElevatorDetails("Campus building","Campus2. MID-360 LiDAR and IMU recorded in a campus building.")},
  {ExampleKind::Mid360Campus,
    {"Campus3.bag",535320590,"dfb18c6409c49c93680e92afc732b36f7e44cac4f9446e9e586c18b9f57330d2"},
    "mid360-campus3-v1","example-mid360-campus3","example_mid360_campus","Campus3 · Campus elevator",
    1379,6894,ElevatorDetails("Campus building","Campus3. Multi-floor route through a campus building and a reflective elevator.")},
  {ExampleKind::Mid360Campus4,
    {"Campus4.bag",1294670686,"5277dda9629c8cd247c06fabe878a461ab843ef32e2fb4d0dcfdc9ad2cd7ce08"},
    "mid360-campus4-v1","example-mid360-campus4","example_mid360_campus4","Campus4 · Campus elevator",
    0,16673,ElevatorDetails("Campus building","Campus4. MID-360 LiDAR and IMU recorded in a campus building.")},
  {ExampleKind::Mid360Dormitory,
    {"Dormitory1.bag",383936361,"3c8f8cdaa9f2511839b0098507a8649cdf2aea4632d7486e7162934d0862c7d5"},
    "mid360-dormitory1-v1","example-mid360-dormitory1","example_mid360_dormitory","Dormitory1 · Dormitory elevator",
    989,4944,ElevatorDetails("Dormitory building","Dormitory1. Multi-floor route through a dormitory and elevator.")},
  {ExampleKind::Mid360Dormitory2,
    {"Dormitory2.bag",657587261,"f2df756dd2ab3f38c234f032d4267ee3fdc56419aa7fed215cf911c1797bc69b"},
    "mid360-dormitory2-v1","example-mid360-dormitory2","example_mid360_dormitory2","Dormitory2 · Dormitory elevator",
    0,8468,ElevatorDetails("Dormitory building","Dormitory2. MID-360 LiDAR and IMU recorded in a dormitory building.")},
  {ExampleKind::Mid360Dormitory3,
    {"Dormitory3.bag",649783583,"295010b73ffa93619547237d931500d79604bd4f784216bb9cc0c48564073cf7"},
    "mid360-dormitory3-v1","example-mid360-dormitory3","example_mid360_dormitory3","Dormitory3 · Dormitory elevator",
    0,8368,ElevatorDetails("Dormitory building","Dormitory3. MID-360 LiDAR and IMU recorded in a dormitory building.")},
  {ExampleKind::Mid360Dormitory4,
    {"Dormitory4.bag",1333647066,"fb3384f6cdd0cde611fe0c8df6ea6784c637662b2a4ffa3b61ff079c54f72099"},
    "mid360-dormitory4-v1","example-mid360-dormitory4","example_mid360_dormitory4","Dormitory4 · Dormitory elevator",
    0,17174,ElevatorDetails("Dormitory building","Dormitory4. MID-360 LiDAR and IMU recorded in a dormitory building.")},
  {ExampleKind::Mid360Mall,
    {"Mall1.bag",801277562,"71a2aff7cc48501ff8feefd749756814d0bd41e1455347ac01472b160d3d16a7"},
    "mid360-mall1-v1","example-mid360-mall1","example_mid360_mall","Mall1 · Shopping mall elevator",
    2066,2066,ElevatorDetails("Shopping mall","Mall1. Shopping mall route with elevator motion and strong reflections.")},
  {ExampleKind::Mid360Mall2,
    {"Mall2.bag",1006722815,"9563aa6a0cac1e539e0395338ae264199ccd04b5cdf6fccfddb3f363ad87ac5b"},
    "mid360-mall2-v1","example-mid360-mall2","example_mid360_mall2","Mall2 · Shopping mall elevator",
    0,7196,ElevatorDetails("Shopping mall","Mall2. MID-360 LiDAR and IMU recorded in a shopping mall.")},
  {ExampleKind::Mid360Office1,
    {"Office1.bag",365145569,"570521eb09437403c5c12725694ffa675d7cd17e575a88de1261800249397e96"},
    "mid360-office1-v1","example-mid360-office1","example_mid360_office1","Office1 · Office elevator",
    0,4706,ElevatorDetails("Office building","Office1. MID-360 LiDAR and IMU recorded in a office building.")},
  {ExampleKind::Mid360Office,
    {"Office2.bag",424282665,"60c50929c6a9fecb6ece91404ae34c72e56ca16d4f2d5d66bbf414c524051349"},
    "mid360-office2-v1","example-mid360-office2","example_mid360_office","Office2 · Office elevator",
    1095,1095,ElevatorDetails("Office building","Office2. Multi-floor office route recorded with a moving MID-360.")},
  {ExampleKind::Mid360Office3,
    {"Office3.bag",1781999719,"03d82867a5e9cffc032b223247c4e9ccc832555a4b62ce344db6780745f65975"},
    "mid360-office3-v1","example-mid360-office3","example_mid360_office3","Office3 · Office elevator",
    0,11458,ElevatorDetails("Office building","Office3. MID-360 LiDAR and IMU recorded in a office building.")},
  {ExampleKind::Mid360Office4,
    {"Office4.bag",372852332,"f8acdeebd495bc26140e929d21a5cc9b6a2f5b2c615b1af544d724602cb9f119"},
    "mid360-office4-v1","example-mid360-office4","example_mid360_office4","Office4 · Office elevator",
    0,4805,ElevatorDetails("Office building","Office4. MID-360 LiDAR and IMU recorded in a office building.")},
  {ExampleKind::Mid360Office5,
    {"Office5.bag",369840863,"a76783e6ad5985fc60e5a423c1bfd25ef044cb6f1e1d0e1d3017419500a07366"},
    "mid360-office5-v1","example-mid360-office5","example_mid360_office5","Office5 · Office elevator",
    0,955,ElevatorDetails("Office building","Office5. MID-360 LiDAR and IMU recorded in a office building.")},
  {ExampleKind::Mid360Office6,
    {"Office6.bag",1064203576,"83282fa8e5617bda414d5321ee0d38b6a060a6e44c0df174ccc9b73bc8911617"},
    "mid360-office6-v1","example-mid360-office6","example_mid360_office6","Office6 · Office elevator",
    0,2746,ElevatorDetails("Office building","Office6. MID-360 LiDAR and IMU recorded in a office building.")},
  {ExampleKind::Mid360Office7,
    {"Office7.bag",539850703,"6cfa546de3dd4a30cd3da66e0bdd05cde15be9b357b3738114cfa65e181abc31"},
    "mid360-office7-v1","example-mid360-office7","example_mid360_office7","Office7 · Office elevator",
    0,1392,ElevatorDetails("Office building","Office7. MID-360 LiDAR and IMU recorded in a office building.")},
  {ExampleKind::Mid360Office8,
    {"Office8.bag",417968677,"394c3f771f0fd3c9c8fcefb18bf252d1d14e0f67f3f2a6278fada2f80f4a7d09"},
    "mid360-office8-v1","example-mid360-office8","example_mid360_office8","Office8 · Office elevator",
    0,1081,ElevatorDetails("Office building","Office8. MID-360 LiDAR and IMU recorded in a office building.")},
  {ExampleKind::Mid360Office9,
    {"Office9.bag",1154999704,"a975e14bbb641bea7b2d6703622f612cd225376860989ec34973bde4b15036a5"},
    "mid360-office9-v1","example-mid360-office9","example_mid360_office9","Office9 · Office elevator",
    0,2981,ElevatorDetails("Office building","Office9. MID-360 LiDAR and IMU recorded in a office building.")},
  {ExampleKind::Mid360Office10,
    {"Office10.bag",582506694,"f1e0e9b0884406fb1137c2071fb23d5dbed963bd1c20ab7b1b078d773913e2f2"},
    "mid360-office10-v1","example-mid360-office10","example_mid360_office10","Office10 · Office elevator",
    0,1502,ElevatorDetails("Office building","Office10. MID-360 LiDAR and IMU recorded in a office building.")},
};
constexpr ExampleDefinition ElevatorExample(const ElevatorRecording & recording) {
  return {recording.kind,recording.id,recording.label,elevator_source,elevator_url,&recording.file,1,
    mid360_sensor,0,recording.profile,"Elevator-LIO",recording.label,elevator_license,
    mid360_coverage,10,recording.scan_count,recording.ui_id,true,nullptr,0,elevator_mount,
    elevator_alignment,false,{},nullptr,ExamplePreparation::LivoxBag,recording.source_point_messages};
}
constexpr DisplayAlignment xt32_mount{-178.28761f,.30224f,21.37109f};
constexpr DisplayAlignment hdl32_mount{1.99441f,.04641f,.15235f};
constexpr DisplayAlignment at128_mount{90.57078f,.71492f,-.09157f};

constexpr ExampleFile os0_zip{"OS0-128_Rev-06_fw23_Urban-Drive_Dual-Returns.zip",158506486,
  "a14a9ece4829ee7e3536133322ca2b18ece8dbe5a2e2a1025dd552b41b614da6"};
constexpr ExampleFile os0_files[]{
  {"lidar.pcap",425779826,"8d5f2f86a3a18e5dc64477dfc9b097dbdd3cb2fef91975b15a4bb1451e2fceec",nullptr,"OS0-128_Rev-06_fw23_Urban-Drive_Dual-Returns.pcap"},
  {"lidar.json",7285,"0139087681e5a109a0189d5ce61246d6f0b01d4ab887f7b0ef91b237238b095b",nullptr,"OS0-128_Rev-06_fw23_Urban-Drive_Dual-Returns.json"}
};
constexpr ExampleFile os1_zip{"OS1-128_Rev-06_fw23_Urban-Drive_Low-Bandwidth.zip",99006397,
  "ce3fbe0729f6335ad6fc405ded3de61243cb05585899e46986633c6ba90dfd76"};
constexpr ExampleFile os1_files[]{
  {"lidar.pcap",140000082,"25a5fa30e05c41ea986ce72e7d72de818f65a767fbfc4c148139459a3ea4f928",nullptr,"OS1-128_Rev-06_fw23_Urban-Drive_Low-Bandwidth.pcap"},
  {"lidar.json",7187,"3df9e8ebbd62c79aaea34981b0c838d6ada847d9f9b5d0af95770a4036057e49",nullptr,"OS1-128_Rev-06_fw23_Urban-Drive_Low-Bandwidth.json"}
};
constexpr ExampleFile os2_zip{"OS2-128_Rev-06_fw23_Urban-Drive_Dual-Returns.zip",200034559,
  "80b9bb2a045c41d7debecb0be83edf944babf5ada8e0fe2c6aab536c4102cfac"};
constexpr ExampleFile os2_files[]{
  {"lidar.pcap",425779826,"508cddfcc3c67b553161f13b55970a9d41f6c2b1cb71defc7562243926f04177",nullptr,"OS2-128_Rev-06_fw23_Urban-Drive_Dual-Returns.pcap"},
  {"lidar.json",7138,"3bc686fd6659b9a935578bf280cff361a71063c087ad18b71bc3e44d75ec3bca",nullptr,"OS2-128_Rev-06_fw23_Urban-Drive_Dual-Returns.json"}
};
constexpr ExampleFile lcas_zip{"lcas_simple_data.zip",27231471,
  "1ee5f82bcbb6dea7247c279a817fc539d5b28b26594e307546df9b6adac59b00"};
constexpr ExampleFile lcas_scans[]{
#include "example_lcas.inc"
};
// Byte range of test/162_F/lidar/locomotion.h5 in the publisher's ZIP.
constexpr ExampleFile movin_download{"movin-locomotion.deflate",29348399,
  "410fe7a124fd5bc4f26f809138574f961a23aa261964fb30a5ef29f9bb7c45ed",nullptr,nullptr,"1"};
constexpr MovinExampleClip movin_clip{947,71807504,
  "038c0f14f2ccd81dd767bed9cad798fcb2a859c444653b7bd071d92245ea3408",1915};
constexpr ExampleFile movin_scans[]{
#include "example_movin.inc"
};
constexpr ExampleFile heightfusion_intersection_zip{"heightfusion-intersection-6701.zip",1197634243,
  "9c857335b584387b9c0620058b2fdce5e3d1d942b456bcb0083e902d8966ef1e",nullptr,nullptr,"70201500"};
constexpr ExampleFile heightfusion_intersection_scans[]{
#include "example_heightfusion_intersection.inc"
};
constexpr ExampleFile heightfusion_road_zip{"heightfusion-road-6693.zip",520638109,
  "45f03ace20758a85fb2c4b2860d5d8684cea760b1a37746ee0b2e43531909387",nullptr,nullptr,"70202919"};
constexpr ExampleFile heightfusion_road_scans[]{
#include "example_heightfusion_road.inc"
};
}

std::uint64_t ExampleDefinition::TotalBytes() const {
  std::uint64_t bytes=0;for(std::size_t i=0;i<count;++i) bytes+=files[i].bytes;return bytes;
}

const std::array<ExampleDefinition,45> & DrivingExamples() {
  static const std::array<ExampleDefinition,25> base{{
    {ExampleKind::Quick,"driving-v1","Quick preview | 6 frames","Karlsruhe Institute of Technology and Toyota Technological Institute at Chicago",
      "https://raw.githubusercontent.com/url-kaist/patchwork-plusplus/3e6903a1d5537a4cc2ace897b0bbb98a92d6014c/data/",DrivingExampleFiles().data(),6,"Velodyne HDL-64E",64,"example",
      "KITTI Odometry","Quick preview","CC BY-NC-SA 3.0 (non-commercial)","360 x 26.8 deg / roof-mounted",10,6,"example_quick"},
    {ExampleKind::Mid360Driving,"mid360-aist-driving-v1","MID-360 | Road driving","Kenji Koide / AIST",
      "https://zenodo.org/records/14841855/files/",&mid360_driving,1,mid360_sensor,0,"example-mid360-aist-driving",
      "Driving SLAM Test","Road driving","CC BY 4.0",mid360_coverage,10,2772,"example_mid360_driving",
      true,nullptr,0,{},"Recorded sensor axes",false,{},nullptr,ExamplePreparation::LivoxSqlite},
    {ExampleKind::IilabsElevator,"iilabs-mid360-elevator-v1","IILABS 3D | MID-360 elevator","Ribeiro et al. / INESC TEC",
      "https://open-datasets.inesctec.pt/Aja94l1j/benchmark/livox_mid-360/",&iilabs_elevator,1,mid360_sensor,0,
      "example-iilabs-elevator","IILABS 3D","Elevator benchmark","IILABS 3D data terms",mid360_coverage,10,0,
      "example_iilabs_elevator",true,nullptr,0,{0,0,0,.4612f},"Publisher sensor axes and mount height",
      false,{},nullptr,ExamplePreparation::IilabsBag,5000},
    {ExampleKind::ElevatorVigsOffice1,"elevator-vigs-office1-v1","Elevator-VIGS | Office1","Zhou et al. / Elevator-VIGS",
      "https://huggingface.co/datasets/Rui5125/Elevator-VIGS/resolve/71352dfd13aa531e5eae192f7a2bbb1088a9d8cc/",
      vigs_office1_files,std::size(vigs_office1_files),"Manifold Odin 1",0,"example-elevator-vigs-office1",
      "Elevator-VIGS","Office1","CC BY-NC 4.0 (non-commercial)","Handheld 3D LiDAR",10,0,"example_elevator_vigs_office1",
      true,nullptr,0,{},"Publisher LiDAR and IMU calibration",false,{},nullptr,ExamplePreparation::ElevatorVigs,3000},
    {ExampleKind::ElevatorVigsOffice2,"elevator-vigs-office2-v1","Elevator-VIGS | Office2","Zhou et al. / Elevator-VIGS",
      "https://huggingface.co/datasets/Rui5125/Elevator-VIGS/resolve/71352dfd13aa531e5eae192f7a2bbb1088a9d8cc/",
      vigs_office2_files,std::size(vigs_office2_files),"Manifold Odin 1",0,"example-elevator-vigs-office2",
      "Elevator-VIGS","Office2","CC BY-NC 4.0 (non-commercial)","Handheld 3D LiDAR",10,0,"example_elevator_vigs",
      true,nullptr,0,{},"Publisher LiDAR and IMU calibration",false,{},nullptr,ExamplePreparation::ElevatorVigs,983},
    {ExampleKind::GrandTourEth,"grandtour-eth-2-v1","GrandTour ETH-2 | Main building",grandtour_source,
      grandtour_url,grandtour_eth_files,std::size(grandtour_eth_files),"Hesai XT32",32,"example-grandtour-eth-2","GrandTour","ETH Zurich main building",
      grandtour_license,grandtour_coverage,10,4306,"example_grandtour_eth",
      true,nullptr,0,grandtour_mount,grandtour_alignment,false,{},nullptr,ExamplePreparation::GrandTour},
    {ExampleKind::GrandTourAlbis,"grandtour-alb-3-v1","GrandTour ALB-3 | Forest trail",grandtour_source,
      grandtour_url,grandtour_albis_files,std::size(grandtour_albis_files),"Hesai XT32",32,"example-grandtour-alb-3","GrandTour","Albisgütli forest trail",
      grandtour_license,grandtour_coverage,10,2217,"example_grandtour_forest",
      true,nullptr,0,grandtour_mount,grandtour_alignment,false,{},nullptr,ExamplePreparation::GrandTour},
    {ExampleKind::GrandTourIndustrial,"grandtour-spx-1-v1","GrandTour SPX-1 | Industrial stairs",grandtour_source,
      grandtour_url,grandtour_industrial_files,std::size(grandtour_industrial_files),"Hesai XT32",32,"example-grandtour-spx-1","GrandTour","Industrial site and stairs",
      grandtour_license,grandtour_coverage,10,3866,"example_grandtour_industrial",
      true,nullptr,0,grandtour_mount,grandtour_alignment,false,{},nullptr,ExamplePreparation::GrandTour},
    {ExampleKind::Movin,"movin-ml-x-60s-v1","MOVIN | SOS LAB ML-X","MOVIN and KAIST / Jang et al.",
      "https://www.dropbox.com/scl/fi/ab394n5p1ovijn01bkbz2/MOVIN_dataset.zip?rlkey=zufn5t6apewrsgt5vi0f30fi7&dl=",
      &movin_download,1,"SOS LAB ML-X",0,"example-movin-ml-x","MOVIN","Indoor human motion",
      "CC BY-NC 4.0 (research and education)","120 x 35 deg / person points only",20,std::size(movin_scans),"example_movin",
      true,movin_scans,std::size(movin_scans),{},"Publisher coordinates rotated to Z-up",false,{},&movin_clip},
    {ExampleKind::BoreasTraffic,"boreas-toronto-traffic-v1","Boreas | Toronto road traffic",boreas_source,boreas_objects_url,
      boreas_traffic,std::size(boreas_traffic),"Velodyne Alpha Prime",128,"example-boreas-traffic",
      "Boreas Objects","Toronto road traffic","CC BY 4.0",boreas_coverage,9.64,std::size(boreas_traffic),"example_boreas_traffic",
      false,nullptr,0,{90.f,0.f,0.f,2.2f},"LiDAR to published Applanix heading; local road height"},
    {ExampleKind::BoreasPedestrians,"boreas-toronto-pedestrians-v1","Boreas | Toronto pedestrian crowds",boreas_source,boreas_objects_url,
      boreas_pedestrians,std::size(boreas_pedestrians),"Velodyne Alpha Prime",128,"example-boreas-pedestrians",
      "Boreas Objects","Toronto pedestrian crowds","CC BY 4.0",boreas_coverage,9.64,std::size(boreas_pedestrians),"example_boreas_pedestrians",
      false,nullptr,0,{90.f,0.f,0.f,2.2f},"LiDAR to published Applanix heading; local road height"},
    {ExampleKind::BoreasWinter,"boreas-toronto-winter-v1","Boreas | Snow-covered drive",boreas_source,
      "https://boreas.s3.us-west-2.amazonaws.com/boreas-2021-01-26-11-22/lidar/",
      boreas_winter,std::size(boreas_winter),"Velodyne Alpha Prime",128,"example-boreas-winter",
      "Boreas","Snow-covered drive","CC BY 4.0",boreas_coverage,9.64,std::size(boreas_winter),"example_boreas_winter",
      false,nullptr,0,{42.604f,0.f,0.f,2.1f},"LiDAR to published Applanix heading; local road height"},
    {ExampleKind::UrbanRoadside,"urbanv2x-roundabout-rsi2-v1","UrbanV2X | Hong Kong roundabout",urban_source,
      "https://huggingface.co/datasets/polyutaslab/UrbanV2X/resolve/71a5320fd03b42026fd2b6154ae9e84653c9de08/hkstp_l_01/roadside/rsi2/lidar/",
      urban_roadside_scans,std::size(urban_roadside_scans),"Innovusion Jaguar",300,"example-urban-roundabout",
      "UrbanV2X","Hong Kong roundabout",urban_license,"100 x 40 deg / fixed roadside",10,std::size(urban_roadside_scans),"example_urban_roundabout",
      false,nullptr,0,{0.f,-72.14f,179.67f,5.f},"Local road-plane leveling (estimated from the recorded roundabout)",false,-1.f},
    {ExampleKind::HeightFusionIntersection,"heightfusion-intersection-6701-v1","HeightFusion++ | Roadside intersection",heightfusion_source,
      figshare_url,&heightfusion_intersection_zip,1,"RoboSense solid-state LiDAR",125,"example-heightfusion-intersection",
      "HeightFusion++","Roadside intersection","CC BY 4.0","120 x 25 deg / fixed roadside",10,
      std::size(heightfusion_intersection_scans),"example_heightfusion_intersection",true,
      heightfusion_intersection_scans,std::size(heightfusion_intersection_scans),{0.f,0.f,0.f,.2f},"Publisher axes; estimated road height",true},
    {ExampleKind::HeightFusionRoad,"heightfusion-road-6693-v1","HeightFusion++ | Mid-block road",heightfusion_source,
      figshare_url,&heightfusion_road_zip,1,"RoboSense blind-spot LiDAR",32,"example-heightfusion-road",
      "HeightFusion++","Mid-block road","CC BY 4.0","360 x 90 deg / fixed roadside",10,
      std::size(heightfusion_road_scans),"example_heightfusion_road",true,
      heightfusion_road_scans,std::size(heightfusion_road_scans),{0.f,0.f,0.f,.3f},"Publisher axes; estimated road height",true},
    {ExampleKind::Urban30,"urbanv2x-xt32-30s-v1","UrbanV2X XT32 | 300 frames | 0:30",urban_source,
      xt32_url,urban_files,300,"Hesai XT32",32,"example-xt32","UrbanV2X","Hong Kong Science Park",urban_license,xt32_coverage,10,300,"example_xt32",
      false,nullptr,0,xt32_mount,"LiDAR to published IMU axes"},
    {ExampleKind::Urban60,"urbanv2x-xt32-60s-v1","UrbanV2X XT32 | 600 frames | 1:00",urban_source,
      xt32_url,urban_files,600,"Hesai XT32",32,"example-xt32","UrbanV2X","Hong Kong Science Park",urban_license,xt32_coverage,10,600,"example_xt32",
      false,nullptr,0,xt32_mount,"LiDAR to published IMU axes"},
    {ExampleKind::Velodyne30,"urbanv2x-hdl32-30s-v1","UrbanV2X HDL-32E | 300 frames | 0:30",urban_source,
      hdl32_url,hdl32_files,300,"Velodyne HDL-32E",32,"example-hdl32","UrbanV2X","Hong Kong Science Park",urban_license,hdl32_coverage,10,300,"example_hdl32",
      false,nullptr,0,hdl32_mount,"LiDAR to published IMU axes"},
    {ExampleKind::Velodyne60,"urbanv2x-hdl32-60s-v1","UrbanV2X HDL-32E | 600 frames | 1:00",urban_source,
      hdl32_url,hdl32_files,600,"Velodyne HDL-32E",32,"example-hdl32","UrbanV2X","Hong Kong Science Park",urban_license,hdl32_coverage,10,600,"example_hdl32",
      false,nullptr,0,hdl32_mount,"LiDAR to published IMU axes"},
    {ExampleKind::At12830,"urbanv2x-at128-30s-v1","UrbanV2X AT128P | 300 frames | 0:30",urban_source,
      at128_url,at128_files,300,"Hesai AT128P",128,"example-at128","UrbanV2X","Hong Kong Science Park",urban_license,at128_coverage,10,300,"example_at128",
      false,nullptr,0,at128_mount,"LiDAR to published IMU axes"},
    {ExampleKind::At12860,"urbanv2x-at128-60s-v1","UrbanV2X AT128P | 600 frames | 1:00",urban_source,
      at128_url,at128_files,600,"Hesai AT128P",128,"example-at128","UrbanV2X","Hong Kong Science Park",urban_license,at128_coverage,10,600,"example_at128",
      false,nullptr,0,at128_mount,"LiDAR to published IMU axes"},
    {ExampleKind::OusterOs0,"ouster-os0-urban-v1","Ouster OS0-128 | Urban drive | 201 frames","Ouster",
      ouster_url,&os0_zip,1,"Ouster OS0-128",128,"example-os0","Ouster SDK","Urban drive / wide view",ouster_license,"360 x ~92 deg / dual returns",10,201,"example_os0",true,os0_files,std::size(os0_files)},
    {ExampleKind::OusterOs1,"ouster-os1-urban-v1","Ouster OS1-128 | Urban drive | 258 frames","Ouster",
      ouster_url,&os1_zip,1,"Ouster OS1-128",128,"example-os1","Ouster SDK","Urban drive / low bandwidth",ouster_license,"360 x ~43 deg / low-bandwidth single return",10,258,"example_os1",true,os1_files,std::size(os1_files)},
    {ExampleKind::OusterOs2,"ouster-os2-urban-v1","Ouster OS2-128 | Urban drive | 201 frames","Ouster",
      ouster_url,&os2_zip,1,"Ouster OS2-128",128,"example-os2","Ouster SDK","Urban drive / long range",ouster_license,"360 x ~22 deg / dual returns",10,201,"example_os2",true,os2_files,std::size(os2_files)},
    {ExampleKind::LcasPeople,"lcas-pedestrians-v1","L-CAS | Indoor pedestrians","Lincoln Centre for Autonomous Systems, University of Lincoln",
      "https://raw.githubusercontent.com/yzrobot/cloud_annotation_tool/58f50a581abc8a6da2d4aecd74b21c9f495c6ca2/",
      &lcas_zip,1,"Velodyne VLP-16",16,"example-lcas-people","L-CAS People","Indoor pedestrians",
      "CC BY-NC-SA 4.0 (non-commercial)","360 x 30 deg",9.54,std::size(lcas_scans),"example_lcas_people",
      true,lcas_scans,std::size(lcas_scans),{0.f,.72f,1.55f,.95f},"Local floor-plane leveling (estimated from the recording)",true},
  }};
  static const auto examples=[] {
    std::array<ExampleDefinition,base.size()+std::size(elevator_recordings)> combined{};
    const auto after_quick_and_road=std::copy_n(base.begin(),5,combined.begin());
    const auto after_elevators=std::transform(std::begin(elevator_recordings),std::end(elevator_recordings),
      after_quick_and_road,ElevatorExample);
    std::copy(base.begin()+5,base.end(),after_elevators);
    return combined;
  }();
  return examples;
}

const ExampleDefinition & DrivingExample(ExampleKind kind) {
  for(const auto & example:DrivingExamples()) if(example.kind==kind) return example;
  throw std::invalid_argument("Unknown LiDAR example");
}

const ExampleRecordingInfo & ExampleRecordingDetails(ExampleKind kind) {
  constexpr auto urban_sensors = "https://polyu-taslab.github.io/UrbanV2X/sensors/";
  constexpr auto boreas_project = "https://www.boreas.utias.utoronto.ca/";
  constexpr auto ouster_samples = "https://docs.ouster.com/sdk-docs/0.5.1/sample-data.html";
  constexpr auto xyzi = "BIN point clouds with XYZ and intensity";
  constexpr auto timestamped_xyzi = "BIN point clouds with XYZ and intensity, with scan timestamps in filenames";
  constexpr auto dual_return_pcap = "Original dual-return LiDAR PCAP and calibration JSON";
  static constexpr ExampleRecordingInfo preview{
    "Karlsruhe, Germany", "The first six scans of KITTI Odometry sequence 00, provided by the Patchwork++ project as demo data.",
    "https://www.cvlibs.net/datasets/kitti/eval_odometry.php", xyzi};
  static constexpr ExampleRecordingInfo movin{
    "Indoor motion-capture studio (exact site not published)",
    "A fixed solid-state LiDAR recorded one person moving indoors.",
    "https://movin3d.github.io/movin_pg2023/", "XYZ-only person point clouds (BIN) after background removal"};
  static constexpr ExampleRecordingInfo boreas_road{
    "Toronto, Ontario, Canada", "Vehicle-mounted capture of city traffic with cars, cyclists, and pedestrians.",
    boreas_project, timestamped_xyzi};
  static constexpr ExampleRecordingInfo boreas_people{
    "Toronto, Ontario, Canada", "Vehicle-mounted capture of a city street with a dense group of pedestrians.",
    boreas_project, timestamped_xyzi};
  static constexpr ExampleRecordingInfo boreas_snow{
    "Toronto, Ontario, Canada", "Winter drive on snow-covered roads from the January 26, 2021 Boreas recording.",
    boreas_project, timestamped_xyzi};
  static constexpr ExampleRecordingInfo xt32{
    "Hong Kong Science Park, Hong Kong", "Small Loop 01 urban drive with a tilted front sensor capturing the road and nearby buildings.",
    urban_sensors, timestamped_xyzi};
  static constexpr ExampleRecordingInfo hdl32{
    "Hong Kong Science Park, Hong Kong", "Small Loop 01 urban drive with a panoramic sensor on the vehicle roof.",
    urban_sensors, timestamped_xyzi};
  static constexpr ExampleRecordingInfo at128{
    "Hong Kong Science Park, Hong Kong", "Small Loop 02 urban drive with a directional view of the road ahead.",
    urban_sensors, timestamped_xyzi};
  static constexpr ExampleRecordingInfo roundabout{
    "RSI2, Hong Kong Science Park, Hong Kong", "Fixed roadside capture of vehicles entering and crossing a roundabout.",
    urban_sensors, "Original PCD scans with XYZ, intensity, per-point timestamps, scan and return fields"};
  static constexpr ExampleRecordingInfo intersection{
    "Second intersection, position 7 (LiDAR 6701)", "Fixed sensor overlooking an intersection with vehicles, cyclists, and pedestrians.",
    "https://doi.org/10.6084/m9.figshare.34554918", xyzi};
  static constexpr ExampleRecordingInfo connecting_road{
    "Connecting road between intersections A and B", "Fixed blind-spot sensor observing the road between the two intersections.",
    "https://doi.org/10.6084/m9.figshare.34556145", xyzi};
  static constexpr ExampleRecordingInfo os0{
    "Location not published", "Urban drive recorded with the wide-angle OS0.",
    ouster_samples, dual_return_pcap, ExampleImuAvailability::RawPcapOnly};
  static constexpr ExampleRecordingInfo os1{
    "Location not published", "Urban drive recorded in the OS1 low-bandwidth packet format.",
    ouster_samples, "Original single-return LiDAR PCAP and calibration JSON", ExampleImuAvailability::RawPcapOnly};
  static constexpr ExampleRecordingInfo os2{
    "Location not published", "Urban drive recorded with the narrow vertical field of view of the long-range OS2.",
    ouster_samples, dual_return_pcap, ExampleImuAvailability::RawPcapOnly};
  static constexpr ExampleRecordingInfo lcas{
    "Minerva Building, University of Lincoln, UK", "Indoor pedestrian tracking sample with two pedestrians.",
    "https://lcas.lincoln.ac.uk/wp/research/data-sets-software/l-cas-3d-point-cloud-people-dataset/",
    "Original PCD scans with XYZ, intensity and ring, with scan timestamps in filenames"};
  constexpr auto grandtour_scans="Motion-compensated XYZI scans, original scan times, and ADIS16475-2 IMU";
  static constexpr ExampleRecordingInfo grandtour_indoor{
    "ETH Zurich main building, Switzerland",
    "ETH-2. ANYmal D walks through the main hall among columns and pedestrians, without GNSS.",
    "https://grand-tour.leggedrobotics.com/dataset",grandtour_scans,ExampleImuAvailability::Playback};
  static constexpr ExampleRecordingInfo grandtour_forest{
    "Albisgütli, Zurich, Switzerland",
    "ALB-3. ANYmal D records a muddy forest trail with uneven ground and dense vegetation.",
    "https://grand-tour.leggedrobotics.com/dataset",grandtour_scans,ExampleImuAvailability::Playback};
  static constexpr ExampleRecordingInfo grandtour_stairs{
    "Industrial site, Switzerland",
    "SPX-1. ANYmal D walks around an outdoor industrial site with metal stairs and people.",
    "https://grand-tour.leggedrobotics.com/dataset",grandtour_scans,ExampleImuAvailability::Playback};
  static constexpr ExampleRecordingInfo livox_driving{
    "Outdoor road", "AIST vehicle recording for LiDAR-IMU SLAM and odometry evaluation.",
    "https://zenodo.org/records/14841855","Timestamped XYZI scans, per-point timing, and synchronized MID-360 IMU",ExampleImuAvailability::Playback};
  static constexpr ExampleRecordingInfo iilabs{
    "INESC TEC, Portugal", "Wheeled robot through the laboratory corridor and elevator. Motion-capture reference covers the laboratory.",
    "https://jorgedfr.github.io/3d_lidar_slam_benchmark_at_iilab/content/dataset/sequences/benchmark_sequences/#elevator",
    "MID-360 point clouds, per-point timing, and onboard IMU",ExampleImuAvailability::Playback};
  static constexpr ExampleRecordingInfo vigs_office1{
    "Office building", "Handheld climb in an enclosed elevator. The publisher measured 14.27 m between the control points.",
    "https://huggingface.co/datasets/Rui5125/Elevator-VIGS",
    "Point clouds, per-point timing, IMU, and published control windows",ExampleImuAvailability::Playback};
  static constexpr ExampleRecordingInfo vigs{
    "Office building", "Handheld climb in a glass elevator. The publisher measured 16.78 m between the control points.",
    "https://huggingface.co/datasets/Rui5125/Elevator-VIGS",
    "Point clouds, per-point timing, IMU, and published control windows",ExampleImuAvailability::Playback};
  switch (kind) {
    case ExampleKind::IilabsElevator: return iilabs;
    case ExampleKind::ElevatorVigsOffice1: return vigs_office1;
    case ExampleKind::ElevatorVigsOffice2: return vigs;
    case ExampleKind::Quick: return preview;
    case ExampleKind::Movin: return movin;
    case ExampleKind::BoreasTraffic: return boreas_road;
    case ExampleKind::BoreasPedestrians: return boreas_people;
    case ExampleKind::BoreasWinter: return boreas_snow;
    case ExampleKind::Urban30:
    case ExampleKind::Urban60: return xt32;
    case ExampleKind::Velodyne30:
    case ExampleKind::Velodyne60: return hdl32;
    case ExampleKind::At12830:
    case ExampleKind::At12860: return at128;
    case ExampleKind::UrbanRoadside: return roundabout;
    case ExampleKind::HeightFusionIntersection: return intersection;
    case ExampleKind::HeightFusionRoad: return connecting_road;
    case ExampleKind::OusterOs0: return os0;
    case ExampleKind::OusterOs1: return os1;
    case ExampleKind::OusterOs2: return os2;
    case ExampleKind::LcasPeople: return lcas;
    case ExampleKind::GrandTourEth: return grandtour_indoor;
    case ExampleKind::GrandTourAlbis: return grandtour_forest;
    case ExampleKind::GrandTourIndustrial: return grandtour_stairs;
    case ExampleKind::Mid360Driving: return livox_driving;
    default: break;
  }
  for(const auto & recording:elevator_recordings) if(recording.kind==kind) return recording.details;
  throw std::invalid_argument("Unknown LiDAR example");
}

const ExampleDefinition * FindExampleProfile(std::string_view profile) {
  for(const auto & example:DrivingExamples()) if(profile==example.profile) return &example;
  return nullptr;
}

} // namespace lidar_viewer
