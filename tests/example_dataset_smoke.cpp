#include "lidar_viewer/example_dataset.hpp"
#include "lidar_viewer/platform.hpp"
#include "../src/datasets/examples/example_archive.hpp"
#include "../src/datasets/examples/mid360_clip.hpp"

#include <archive.h>
#include <archive_entry.h>

#include <atomic>
#include <chrono>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <thread>
#include <set>
#include <cstring>
#include <cstdlib>

using namespace lidar_viewer;
namespace fs=std::filesystem;
namespace {
void Check(bool condition,const char * message) {if(!condition) throw std::runtime_error(message);}
void Finish(ExampleDataset & dataset) {
  const auto deadline=std::chrono::steady_clock::now()+std::chrono::seconds(10);
  std::uint64_t last=0;
  while(dataset.Progress().Active()) {
    const auto status=dataset.Progress();Check(status.bytes>=last,"Progress moved backwards");last=status.bytes;
    Check(std::chrono::steady_clock::now()<deadline,"Example job did not finish");std::this_thread::sleep_for(std::chrono::milliseconds(2));
  }
}
void NoPartials(const fs::path & folder) {for(const auto & entry:fs::directory_iterator(folder)) Check(entry.path().extension()!=".part","A partial file survived");}

void WriteArchive(const fs::path & path,std::initializer_list<const char *> names) {
  const std::unique_ptr<struct archive,decltype(&archive_write_free)> zip(archive_write_new(),archive_write_free);
  Check(zip && archive_write_set_format_zip(zip.get())==ARCHIVE_OK,"Cannot configure ZIP fixture");
#ifdef _WIN32
  const auto opened=archive_write_open_filename_w(zip.get(),path.c_str());
#else
  const auto opened=archive_write_open_filename(zip.get(),path.c_str());
#endif
  Check(opened==ARCHIVE_OK,"Cannot write ZIP fixture");
  for(const auto * name:names) {
    const std::unique_ptr<struct archive_entry,decltype(&archive_entry_free)> entry(archive_entry_new(),archive_entry_free);
    Check(entry!=nullptr,"Cannot create ZIP fixture entry");
    archive_entry_set_pathname(entry.get(),name);
    archive_entry_set_filetype(entry.get(),AE_IFREG);
    archive_entry_set_perm(entry.get(),0644);
    archive_entry_set_size(entry.get(),3);
    Check(archive_write_header(zip.get(),entry.get())==ARCHIVE_OK && archive_write_data(zip.get(),"PCD",3)==3,
      "Cannot write ZIP fixture entry");
  }
  Check(archive_write_close(zip.get())==ARCHIVE_OK,"Cannot close ZIP fixture");
}

template<typename T> void Append(std::string & bytes,T value) {
  bytes.append(reinterpret_cast<const char *>(&value),sizeof(value));
}

std::string BagRecord(std::initializer_list<std::string> fields,const std::string & payload) {
  std::string header,record;
  for(const auto & field:fields) {
    Append(header,static_cast<std::uint32_t>(field.size()));
    header+=field;
  }
  Append(record,static_cast<std::uint32_t>(header.size()));
  record+=header;
  Append(record,static_cast<std::uint32_t>(payload.size()));
  return record+payload;
}

void CheckLivoxTiming(const fs::path & temporary) {
  const auto stamp=[](std::uint32_t ns) {
    std::string data;
    for(auto value:{0u,150u,ns,0u}) Append(data,value);
    return data;
  };
  const auto clouds=[&](std::uint32_t stamp_ns) {
    std::string data=stamp(stamp_ns);
    Append(data,std::uint64_t{0});
    for(auto value:{2u,0u,2u}) Append(data,value);
    for(float x:{0.f,1.f}) {
      Append(data,std::uint32_t{100});
      for(float coordinate:{x,0.f,0.f}) Append(data,coordinate);
      data.append("\x24\x10\x03",3);
    }
    return data;
  };
  const std::string conn_cloud("conn=\0\0\0\0",9),conn_imu("conn=\1\0\0\0",9);
  const auto type=[](const char * value) {
    const std::string field=std::string("type=")+value;
    std::string data;
    Append(data,static_cast<std::uint32_t>(field.size()));
    return data+field;
  };
  auto chunk=BagRecord({"op=\x07",conn_cloud,"topic=/livox/lidar"},type("livox_ros_driver/CustomMsg"))+
    BagRecord({"op=\x07",conn_imu,"topic=/livox/imu"},type("sensor_msgs/Imu"))+
    BagRecord({"op=\x02",conn_cloud},clouds(500))+
    BagRecord({"op=\x02",conn_cloud},clouds(20000500))+
    BagRecord({"op=\x02",conn_imu},stamp(800)+std::string(296,'\0'));
  std::string size="size=";
  Append(size,static_cast<std::uint32_t>(chunk.size()));
  const auto source=temporary/"livox.bag",stage=temporary/"livox-stage";
  fs::create_directory(stage);
  {std::ofstream file(source,std::ios::binary);file<<"#ROSBAG V2.0\n"<<BagRecord({"op=\x05","compression=none",size},chunk);}
  ConvertMid360Recording(source,stage,ExamplePreparation::LivoxBag,[]{return true;});
  const auto stem=stage/"0000000150000000";
  auto point_file=stem;
  auto timing_file=stem;
  point_file.replace_extension(".bin");
  timing_file.replace_extension(".livox");
  Check(fs::file_size(point_file)==32 && fs::file_size(timing_file)==20,
    "Invalid returns did not drop the corresponding timing rows");
  std::ifstream timing(timing_file,std::ios::binary);
  std::uint64_t base{};
  timing.read(reinterpret_cast<char *>(&base),sizeof(base));
  Check(base==150000000500ull,"Point timing lost sub-microsecond scan time");
  for(auto expected:{100u,20000100u}) {
    std::uint32_t offset{};
    timing.read(reinterpret_cast<char *>(&offset),sizeof(offset));
    Check(offset==expected && timing.get()==0x10 && timing.get()==3,"Livox packet offset, tag or line lost");
  }
  Check(fs::file_size(stage/kMid360ImuFile)>0,"Shot timing was saved without IMU");
}

void CheckArchiveExtraction(const fs::path & temporary) {
  const auto strict=temporary/"strict.zip", subset=temporary/"subset.zip", duplicate=temporary/"duplicate.zip";
  WriteArchive(strict,{"scan.pcd"});
  WriteArchive(subset,{"readme.txt","publisher/scan.pcd","../outside.txt"});
  WriteArchive(duplicate,{"publisher/scan.pcd","publisher/scan.pcd"});
  const ExampleFile flat{"0001.pcd",3,nullptr,nullptr,"scan.pcd"};
  const ExampleFile nested{"0001.pcd",3,nullptr,nullptr,"publisher/scan.pcd"};
  const ExampleFile traversal{"0001.pcd",3,nullptr,nullptr,"../outside.txt"};
  const auto keep_running=[] {return true;};
  const auto extract=[&](const fs::path & source,const fs::path & stage,const ExampleFile & member,bool allow_subset) {
    fs::create_directory(stage);
    UnpackExampleArchive(source,stage,&member,1,keep_running,allow_subset);
  };
  const auto stage=temporary/"strict-stage";
  extract(strict,stage,flat,false);
  Check(fs::file_size(stage/flat.name)==3,"Strict archive could not extract its flat member");
  const auto accepted=temporary/"subset-stage";
  extract(subset,accepted,nested,true);
  const auto file=accepted/nested.name;
  std::string contents;
  {std::ifstream input(file);input>>contents;}
  Check(contents=="PCD" && std::distance(fs::directory_iterator(accepted),fs::directory_iterator{})==1 &&
    !fs::exists(temporary/"outside.txt"),"Subset did not isolate its allowlisted member");
  const auto reject=[&](const fs::path & source,const char * stage_name,const ExampleFile & member,bool allow_subset) {
    try {extract(source,temporary/stage_name,member,allow_subset);}
    catch(const std::runtime_error &) {return;}
    throw std::runtime_error("ZIP fixture unexpectedly passed archive validation");
  };
  reject(subset,"strict-unlisted",flat,false);
  reject(subset,"strict-nested",nested,false);
  reject(subset,"unsafe-manifest",traversal,true);
  reject(duplicate,"duplicate-listed",nested,true);
  reject(strict,"missing-listed",nested,true);
}
}
int main(int argc,char ** argv) {
  const auto temporary=TemporaryDirectory("lidar-example-");
  try {
    const auto & short_drive=DrivingExample(ExampleKind::Urban30);
    const auto & long_drive=DrivingExample(ExampleKind::Urban60);
    Check(short_drive.count==300 && long_drive.count==600,"Wrong continuous recording lengths");
    Check(short_drive.TotalBytes()==921600000 && long_drive.TotalBytes()==1843200000,"Download sizes disagree with manifest");
    Check(short_drive.files==long_drive.files,"Recording lengths do not share a contiguous prefix");
    Check(DrivingExampleDirectory(ExampleKind::Quick)!=DrivingExampleDirectory(ExampleKind::Urban30) &&
      DrivingExampleDirectory(ExampleKind::Urban30)!=DrivingExampleDirectory(ExampleKind::Urban60),"Example caches overlap");
    std::set<std::string> elevator_bags;
    for(const auto & example:DrivingExamples()) {
      const auto & recording=ExampleRecordingDetails(example.kind);
      Check(*recording.location && *recording.description &&
        std::string_view(recording.source_url).substr(0,8)=="https://",
        "Missing example details or official source link");
      Check(recording.included_data && *recording.included_data,"Missing saved example contents");
      const std::string_view contents=recording.included_data;
      const bool ouster=example.kind==ExampleKind::OusterOs0 || example.kind==ExampleKind::OusterOs1 ||
        example.kind==ExampleKind::OusterOs2;
      const bool imu_playback=example.IsPreparedRecording();
      const auto imu=imu_playback ? ExampleImuAvailability::Playback :
        ouster ? ExampleImuAvailability::RawPcapOnly : ExampleImuAvailability::NotIncluded;
      Check(recording.imu==imu,
        "Wrong IMU availability in saved example details");
      Check((contents.find("PCAP")!=std::string_view::npos)==ouster,
        "Saved example details confuse packet captures and point cloud files");
      if(ouster) Check(contents.find("calibration JSON")!=std::string_view::npos,"Missing Ouster calibration details");
      if(example.movin_clip) Check(contents.find("XYZ-only")!=std::string_view::npos,
        "MOVIN saved example details should describe its source XYZ-only point clouds");
      if(example.kind==ExampleKind::Quick) continue;
      const bool livox_bag=example.preparation==ExamplePreparation::LivoxBag;
      const bool iilabs=example.preparation==ExamplePreparation::IilabsBag;
      const bool vigs=example.preparation==ExamplePreparation::ElevatorVigs;
      Check((example.channels>0 || example.movin_clip || example.IsPreparedRecording()) && example.frame_rate>0 &&
        (example.scan_count>0 || (example.IsPreparedRecording() && example.source_point_messages>0)),
        "Missing sensor or playback metadata");
      if(example.IsPreparedRecording()) {
        const bool grandtour=example.preparation==ExamplePreparation::GrandTour;
        const auto extension=grandtour ? ".tar" : (livox_bag || iilabs) ? ".bag" : ".zip";
        Check(example.archive && example.count==((grandtour || vigs) ? 2u : 1u) && !example.archive_members &&
          !example.movin_clip && fs::path(example.files[0].name).extension()==extension &&
          example.files[0].bytes>0 && (iilabs ? (example.files[0].etag && *example.files[0].etag) :
            (example.files[0].sha256 && std::strlen(example.files[0].sha256)==64)),
          "Prepared example needs a pinned source recording");
        if(livox_bag) Check(example.source_point_messages>=example.scan_count &&
          elevator_bags.emplace(example.files[0].name).second,"Invalid or duplicate Elevator-LIO recording");
        if(vigs)
          Check(fs::path(example.files[1].name).extension()==".zip" && example.files[1].bytes &&
            std::strlen(example.files[1].sha256)==64,"Elevator-VIGS needs the matching IMU and control archive");
        if(grandtour)
          Check(std::string_view(example.files[1].name)=="adis-imu.tar" && example.files[1].bytes &&
            std::strlen(example.files[1].sha256)==64,"GrandTour needs the matching pinned IMU stream");
        continue;
      }
      if(example.archive) {
        Check(example.count==1 && example.archive_members && example.archive_member_count>0,
          "Missing archive example files or real playback count");
        Check(fs::path(example.files[0].name).extension()==(example.movin_clip ? ".deflate" : ".zip") &&
          std::strlen(example.files[0].sha256)==64,"Invalid source archive");
        if(const auto * clip=example.movin_clip) {
          Check(clip->archive_offset>0 && clip->hdf5_bytes>0 && std::strlen(clip->hdf5_sha256)==64,
            "Invalid MOVIN source metadata");
          Check(example.frame_rate==20 && example.scan_count==1200,"Wrong MOVIN playback length");
        }
        std::set<std::string> names;
        std::size_t scan_files=0;
        for(std::size_t i=0;i<example.archive_member_count;++i) {
          const auto & member=example.archive_members[i];
          Check(fs::path(member.name).filename()==fs::path(member.name) &&
            names.insert(member.name).second && member.bytes && std::strlen(member.sha256)==64,
            "Invalid or unsafe replay archive member");
          const auto extension=fs::path(member.name).extension();
          if(extension==".bin" || extension==".pcd") ++scan_files;
          if(const auto * clip=example.movin_clip) {
            Check(extension==".bin" && member.bytes%16==0 &&
              std::stoull(fs::path(member.name).stem().string())==clip->first_frame+i,"Invalid MOVIN scan sequence");
          }
        }
        Check(scan_files==example.scan_count || (scan_files==0 && names.count("lidar.pcap") && names.count("lidar.json")),
          "Archive playback count or packet calibration disagrees with the manifest");
        continue;
      }
      Check(example.count==example.scan_count,"Unexpected sequence length");
      std::set<std::string> names;std::uint64_t prior=0;
      for(std::size_t i=0;i<example.count;++i) {
        const auto & file=example.files[i];
        Check(fs::path(file.name).filename()==fs::path(file.name) && names.insert(file.name).second,"Unsafe or duplicate scan path");
        Check(file.bytes>0 && std::strlen(file.sha256)==64,"Missing scan size or checksum");
        const auto extension=fs::path(file.name).extension();
        if(extension==".pcd") {
          Check(!file.xyzi_sha256,"PCD must retain its original bytes");
          if(i>0) Check(std::string_view(example.files[i-1].name)<file.name,"Unordered PCD scans");
          continue;
        }
        Check(extension==".bin" && file.bytes%24==0 && file.xyzi_sha256 && std::strlen(file.xyzi_sha256)==64,
          "Invalid six-column scan manifest");
        const auto stamp=std::stoull(fs::path(file.name).stem().string());
        Check(!prior || (stamp>prior && stamp-prior>90000 && stamp-prior<110000),"Manifest is not consecutive 10 Hz scans");prior=stamp;
      }
    }
    CheckArchiveExtraction(temporary);
    CheckLivoxTiming(temporary);
    Check(IsDrivingExample(DrivingExampleDirectory(ExampleKind::Urban30)/long_drive.files[0].name),"Long example not recognized");
    Check(!IsDrivingExample(temporary/long_drive.files[0].name),"Unrelated data treated as an example");
    Check(argc==2,"Pass the upstream sample directory");const fs::path source=fs::u8path(argv[1]);std::atomic<int> transfers{0};
    const auto copy=[&](const ExampleFile & file,const fs::path & path,const auto & progress) {
      ++transfers;if(!progress(0)) throw std::runtime_error("canceled");fs::copy_file(source/file.name,path);progress(file.bytes);
    };
    const auto folder=temporary/fs::u8path("sample space 한글");ExampleDataset dataset(folder,copy);
    Check(dataset.Start(),"Initial download did not start");Finish(dataset);auto status=dataset.Progress();
    Check(status.stage==ExampleStage::Ready && status.files==6 && status.cached==0 && transfers==6,"Valid downloads were not published");
    Check(status.bytes==status.total_bytes,"Completed byte count differs");NoPartials(folder);
    const auto changed=fs::last_write_time(folder/DrivingExampleFiles()[0].name);
    dataset.Start();Finish(dataset);status=dataset.Progress();
    Check(status.stage==ExampleStage::Ready && status.cached==6 && transfers==6,"Cache was downloaded twice");
    Check(fs::last_write_time(folder/DrivingExampleFiles()[0].name)==changed,"Cache hit rewrote a scan");
    {std::fstream damaged(folder/DrivingExampleFiles()[2].name,std::ios::binary|std::ios::in|std::ios::out);damaged.put('!');}
    dataset.Start();Finish(dataset);status=dataset.Progress();
    Check(status.stage==ExampleStage::Ready && status.cached==5 && transfers==7,"Same-size corruption was not repaired selectively");
    Check(fs::last_write_time(folder/DrivingExampleFiles()[0].name)==changed,"Repair touched another valid scan");
    bool corrupt=true;
    ExampleDataset retry(temporary/"retry",[&](const ExampleFile & file,const fs::path & path,const auto & progress) {
      if(corrupt) {std::ofstream output(path,std::ios::binary);output<<"not a point cloud";progress(17);}else copy(file,path,progress);
    });
    retry.Start();Finish(retry);Check(retry.Progress().stage==ExampleStage::Failed && !fs::exists(retry.Directory()/"000000.bin"),"Invalid content was exposed as a scan");NoPartials(retry.Directory());
    corrupt=false;retry.Start();Finish(retry);Check(retry.Progress().stage==ExampleStage::Ready,"Retry after checksum failure did not recover");
    std::atomic_bool waiting{false};
    ExampleDataset canceled(temporary/"cancel",[&](const ExampleFile &,const fs::path & path,const auto & progress) {
      {std::ofstream partial(path);partial<<"partial";}waiting=true;
      while(progress(0)) std::this_thread::sleep_for(std::chrono::milliseconds(2));
    });
    canceled.Start();const auto deadline=std::chrono::steady_clock::now()+std::chrono::seconds(5);
    while(!waiting) {Check(std::chrono::steady_clock::now()<deadline,"Transfer did not enter");std::this_thread::sleep_for(std::chrono::milliseconds(2));}
    Check(!canceled.Start(),"Duplicate click started another download");
    canceled.Cancel();Finish(canceled);Check(canceled.Progress().stage==ExampleStage::Canceled,"Cancellation became a download error");NoPartials(canceled.Directory());
    Check(!fs::exists(canceled.Directory()/"000000.bin"),"A canceled scan became visible");
    ExampleDataset failed(temporary/"failed",[](const auto &,const auto &,const auto &){throw std::runtime_error("network unavailable");});
    failed.Start();Finish(failed);Check(failed.Progress().stage==ExampleStage::Failed && failed.Progress().error=="network unavailable","Network error was lost");
    NoPartials(failed.Directory());
    std::atomic<int> active{0};
    ExampleDataset parallel(ExampleKind::Urban30,temporary/"parallel",[&](const auto &,const fs::path & path,const auto & progress) {
      {std::ofstream partial(path);partial<<"pending";}++active;
      while(progress(0)) std::this_thread::sleep_for(std::chrono::milliseconds(2));
    });
    parallel.Start();const auto parallel_deadline=std::chrono::steady_clock::now()+std::chrono::seconds(5);
    while(active<4) {Check(std::chrono::steady_clock::now()<parallel_deadline,"Parallel download pool did not start");std::this_thread::sleep_for(std::chrono::milliseconds(2));}
    Check(active==4 && !parallel.Start(),"Connections were not bounded or duplicate job started");
    parallel.Cancel();Finish(parallel);Check(parallel.Progress().stage==ExampleStage::Canceled,"Parallel cancellation failed");
    Check(parallel.Progress().files==0 && parallel.Progress().total_files==300,"Canceled downloads published a scan");NoPartials(parallel.Directory());
    Check(elevator_bags.size()==20 && elevator_bags.count("Campus2.bag") && elevator_bags.count("Campus4.bag"),
      "The complete set of Elevator-LIO recordings is missing");
    // Isolate the app-owned cache APIs from the real user's downloaded examples.
    {
      const char * previous=std::getenv("XDG_DATA_HOME");const std::string original=previous ? previous : "";const bool had_original=previous!=nullptr;
      struct RestoreEnvironment {
        const std::string & value;bool had;
        ~RestoreEnvironment() {
#ifdef _WIN32
          _putenv_s("XDG_DATA_HOME",had ? value.c_str() : "");
#else
          if(had) setenv("XDG_DATA_HOME",value.c_str(),1);else unsetenv("XDG_DATA_HOME");
#endif
        }
      } restore{original,had_original};
      const auto data=temporary/"isolated-cache";
#ifdef _WIN32
      _putenv_s("XDG_DATA_HOME",data.u8string().c_str());
#else
      setenv("XDG_DATA_HOME",data.u8string().c_str(),1);
#endif
      const auto & campus=DrivingExample(ExampleKind::Mid360Campus2);
      const auto campus_root=DrivingExampleDirectory(campus.kind);
      const auto campus_scans=campus_root/"scans";
      fs::create_directories(campus_scans);
      Check(!InspectExampleCache(campus.kind).scans_ready,"An empty Campus2 cache was marked ready");
      const std::string stamp="1775061214300055";
      const std::string digest(64,'a');
      {std::ofstream scan(campus_scans/(stamp+".bin"),std::ios::binary);scan<<std::string(16,'\0');}
      {std::ofstream timing(campus_scans/(stamp+kLivoxTimingExtension),std::ios::binary);timing<<std::string(14,'\0');}
      {std::ofstream imu(campus_scans/kMid360ImuFile);imu<<"1775061214300055000\t0\t0\t9.81\t0\t0\t0\n";}
      {std::ofstream imu_hash(campus_scans/"imu.sha256");imu_hash<<digest;}
      const auto write_manifest=[&](std::size_t count) {
        std::ofstream out(campus_scans/"scans.sha256");
        out<<campus.files[0].sha256<<'\n'<<count<<'\n'<<stamp<<" 16 "<<digest<<'\n';
      };
      write_manifest(2);
      Check(!InspectExampleCache(campus.kind).scans_ready,"A truncated prepared scan list was accepted");
      write_manifest(1);
      const auto campus_info=InspectExampleCache(campus.kind);
      Check(campus_info.files==1 && campus_info.prepared_scan_count==1 && campus_info.point_timing_ready &&
        PreparedExampleScans(campus,campus_root).size()==1,"Measured Campus2 scan count was lost on reopen");
      const auto short_cache=DrivingExampleDirectory(ExampleKind::Urban30),long_cache=DrivingExampleDirectory(ExampleKind::Urban60);
      fs::create_directories(short_cache);fs::create_directories(long_cache);
      const auto name=long_drive.files[0].name;{std::ofstream output(short_cache/name);output<<"shared scan";}
      fs::create_hard_link(short_cache/name,long_cache/name);
      const auto info=InspectExampleCache(ExampleKind::Urban30);Check(info.files==1 && info.bytes==11,"Saved cache info is incorrect");
      DeleteExampleCache(ExampleKind::Urban30);Check(!fs::exists(short_cache) && fs::file_size(long_cache/name)==11,"Deleting one length removed shared data in another");
      Check(InspectExampleCache(ExampleKind::Urban30).files==0,"Deleted example is still listed as saved");
      DeleteExampleCache(ExampleKind::Urban30);DeleteExampleCache(ExampleKind::Urban60);Check(!fs::exists(long_cache),"Cache deletion did not remove its directory");
      fs::create_directories(short_cache/"exports");
      {std::ofstream output(short_cache/name);output<<"downloaded";}
      {std::ofstream output(short_cache/"exports/points.npy");output<<"user export";}
      {std::ofstream output(short_cache/(std::string(name)+".123-456.part"));output<<"partial";}
      DeleteExampleCache(ExampleKind::Urban30);
      Check(fs::exists(short_cache/"exports/points.npy") && !fs::exists(short_cache/name) && !fs::exists(short_cache/(std::string(name)+".123-456.part")),"Deleting downloads removed an export or left a download fragment");
    }
    fs::remove_all(temporary);std::cout<<"Example archive, cache, repair, cancel, retry and integrity checks passed\n";
  } catch(const std::exception & error) {std::cerr<<error.what()<<'\n';fs::remove_all(temporary);return 1;}
}
