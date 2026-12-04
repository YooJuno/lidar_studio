#include "lidar_viewer/detector_setup.hpp"
#include "lidar_viewer/platform.hpp"
#include <archive.h>
#include <archive_entry.h>
#include <openssl/evp.h>
#include <array>
#include <chrono>
#include <fstream>
#include <iostream>
#include <iomanip>
#include <sstream>
#include <stdexcept>
#include <thread>

namespace {
void Check(bool value,const char * message) {if(!value) throw std::runtime_error(message);}
void Environment(const char * key,const std::string & value) {
#ifdef _WIN32
  _putenv_s(key,value.c_str());
  // Keep the UTF-8 CRT fixture and the UTF-16 environment inherited by
  // CreateProcessW consistent, including the Korean test-directory name.
  Check(SetEnvironmentVariableW(std::filesystem::u8path(key).c_str(),std::filesystem::u8path(value).c_str())!=0,
    "Cannot set the Unicode helper environment");
#else
  setenv(key,value.c_str(),1);
#endif
}
std::string Read(const std::filesystem::path & path) {std::ifstream file(path);return {std::istreambuf_iterator<char>(file),{}};}
template<class F> void Wait(F condition) {
  const auto deadline=std::chrono::steady_clock::now()+std::chrono::seconds(8);
  while(!condition()) {
    Check(std::chrono::steady_clock::now()<deadline,"Model setup did not finish without blocking");
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
}
std::string RuntimeArchive(const std::filesystem::path & target,const std::filesystem::path & executable) {
  std::ifstream input(executable,std::ios::binary);
  const std::string bytes{std::istreambuf_iterator<char>(input),{}};
  Check(!bytes.empty(),"Runtime fixture executable missing");
  std::ofstream output(target,std::ios::binary);
  auto * archive=archive_write_new();archive_write_add_filter_gzip(archive);archive_write_set_format_pax_restricted(archive);
  Check(archive_write_open(archive,&output,nullptr,[](struct archive *,void * context,const void * data,size_t count)->la_ssize_t {
    auto & file=*static_cast<std::ofstream *>(context);file.write(static_cast<const char *>(data),static_cast<std::streamsize>(count));
    return file ? static_cast<la_ssize_t>(count) : -1;
  },nullptr)==ARCHIVE_OK,"Cannot create runtime fixture archive");
  auto * entry=archive_entry_new();
#ifdef _WIN32
  archive_entry_set_pathname(entry,"python/python.exe");
#else
  archive_entry_set_pathname(entry,"python/bin/python3.12");
#endif
  archive_entry_set_filetype(entry,AE_IFREG);archive_entry_set_perm(entry,0755);archive_entry_set_size(entry,static_cast<la_int64_t>(bytes.size()));
  Check(archive_write_header(archive,entry)==ARCHIVE_OK && archive_write_data(archive,bytes.data(),bytes.size())==static_cast<la_ssize_t>(bytes.size()),"Cannot write runtime fixture");
#ifndef _WIN32
  archive_entry_clear(entry);archive_entry_set_pathname(entry,"python/bin/python3");
  archive_entry_set_filetype(entry,AE_IFLNK);archive_entry_set_perm(entry,0777);archive_entry_set_size(entry,0);
  archive_entry_set_symlink(entry,"python3.12");
  Check(archive_write_header(archive,entry)==ARCHIVE_OK,"Cannot write runtime fixture symlink");
#endif
  archive_entry_free(entry);Check(archive_write_close(archive)==ARCHIVE_OK,"Cannot close runtime fixture archive");archive_write_free(archive);output.close();
  std::ifstream file(target,std::ios::binary);const std::string payload{std::istreambuf_iterator<char>(file),{}};
  std::array<unsigned char,EVP_MAX_MD_SIZE> digest{};unsigned count=0;
  Check(EVP_Digest(payload.data(),payload.size(),digest.data(),&count,EVP_sha256(),nullptr)==1,"Cannot hash runtime fixture");
  std::ostringstream text;text<<std::hex<<std::setfill('0');for(unsigned i=0;i<count;++i) text<<std::setw(2)<<unsigned(digest[i]);return text.str();
}
}
int main(int argc,char ** argv) {
  namespace fs=std::filesystem;using namespace lidar_viewer;
  fs::path root;
  try {
    Check(argc==3,"Pass a Python interpreter and the runtime fixture executable");root=TemporaryDirectory("lidar-setup-test-")/fs::u8path("model space 한글");fs::create_directories(root);
    Environment("XDG_CONFIG_HOME",(root/"settings").u8string());Environment("XDG_DATA_HOME",(root/"data").u8string());
    const auto config=UserConfigurationDirectory();fs::create_directories(config);
    const auto script=root/"setup 'literal'.py",mode=root/"mode",entered=root/"entered";
    std::ofstream(config/"detector.cfg")<<"previous configuration";
    std::ofstream(script)<<R"(import json,os,sys,time
from pathlib import Path
root=Path(__file__).parent
mode=(root/'mode').read_text()
(root/'entered').write_text(mode)
status=Path(sys.argv[sys.argv.index('--progress-file')+1])
status.write_text(json.dumps(dict(message='fixture downloading',bytes=4,total_bytes=10)))
print('fixture helper output',flush=True)
if mode=='slow':time.sleep(60)
if mode=='fail':raise SystemExit(7)
config=Path(os.environ['XDG_CONFIG_HOME'])/'lidar_viewer'
(config/'detector.cfg').write_text('new validated configuration')
)";
    DetectorSetup setup{fs::u8path(argv[1])};std::ofstream(mode)<<"slow";
    Check(setup.Start(root,script),"Preparation did not start");Check(!setup.Start(root,script),"Duplicate preparation started");
    Wait([&]{const auto progress=setup.Progress();
      if(progress.stage==DetectorSetupStage::Failed) throw std::runtime_error(progress.error+"\n"+progress.log);
      return fs::exists(entered) && progress.bytes==4;});
    Check(setup.Progress().Active(),"Preparation ran on the calling thread");
    const auto data=DetectorSetup::DataDirectory();
    const auto tiny=data/"centerpoint-tiny-v4.1",other=data/"centerpoint-base-v4.1";
    fs::create_directory(tiny);
    fs::create_directory(other);
    std::ofstream(tiny/"pts_voxel_encoder.onnx")<<"downloaded fixture";
    std::ofstream(other/"pts_voxel_encoder.onnx")<<"unrelated model";
    bool removal_blocked=false;
    try {DetectorSetup::RemoveModel("tiny");} catch(const std::runtime_error &) {removal_blocked=true;}
    Check(removal_blocked && fs::exists(tiny),"Model removal did not honor the installation lock");
    {DetectorSetup concurrent{fs::u8path(argv[1])};concurrent.Start(root,script);
      Wait([&]{return !concurrent.Progress().Active();});
      Check(concurrent.Progress().stage==DetectorSetupStage::Failed,"Concurrent installer did not honor the model lock");}
    setup.Cancel();Wait([&]{return !setup.Progress().Active();});
    Check(setup.Progress().stage==DetectorSetupStage::Canceled,"Cancellation was reported as a model failure");
    Check(Read(config/"detector.cfg")=="previous configuration","Cancellation changed a working configuration");
    std::ofstream(mode)<<"fail";setup.Start(root,script);Wait([&]{return !setup.Progress().Active();});
    Check(setup.Progress().stage==DetectorSetupStage::Failed && setup.Progress().log.find("fixture helper output")!=std::string::npos,"Installer failure/logs were lost");
    Check(Read(config/"detector.cfg")=="previous configuration","Failure changed a working configuration");
    std::ofstream(mode)<<"ready";setup.Start(root,script);Wait([&]{return !setup.Progress().Active();});
    Check(setup.Progress().stage==DetectorSetupStage::Ready && Read(config/"detector.cfg")=="new validated configuration","Retry did not publish the successful setup");
    Check(data==root/"data/lidar_viewer/detector","Data directory ignored its override");
    DetectorSetup::RemoveModel("tiny");
    DetectorSetup::RemoveModel("tiny");
    Check(!fs::exists(tiny) && fs::exists(other/"pts_voxel_encoder.onnx") &&
      Read(config/"detector.cfg")=="new validated configuration","Removal changed files outside the selected model");
#ifndef _WIN32
    fs::create_directory_symlink(other,tiny);
    removal_blocked=false;
    try {DetectorSetup::RemoveModel("tiny");} catch(const std::runtime_error &) {removal_blocked=true;}
    Check(removal_blocked && fs::is_symlink(tiny) && fs::exists(other/"pts_voxel_encoder.onnx"),
      "Removal followed an external model link");
#endif
#if (defined(__APPLE__) && defined(__aarch64__)) || (defined(_WIN32) && (defined(_M_X64) || defined(__x86_64__))) || (defined(__linux__) && defined(__x86_64__))
    const auto digest=RuntimeArchive(data/"app-runtime.tar.gz",fs::u8path(argv[2]));
    fs::create_directories(root/"lidar_detection");
#ifdef _WIN32
    const auto key="windows_x64";
#elif defined(__linux__)
    const auto key="linux_x64";
#else
    const auto key="macos_arm64";
#endif
    std::ofstream(root/"lidar_detection/runtime.json")<<"{\""<<key<<"\":{\"url\":\"https://invalid.example.test/unused\",\"sha256\":\""<<digest<<"\"}}";
    DetectorSetup bootstrap;Check(bootstrap.Start(root,script),"Private runtime preparation did not start");
    Wait([&]{return !bootstrap.Progress().Active();});
    if(bootstrap.Progress().stage!=DetectorSetupStage::Ready) throw std::runtime_error(bootstrap.Progress().error+"\n"+bootstrap.Progress().log);
    Check(Read(config/"detector.cfg")=="private validated configuration","Bootstrap did not execute the private interpreter with isolated package arguments");
#endif
    fs::remove_all(root.parent_path());std::cout<<"Detector setup: background progress, exclusive install, cancellation, failure preservation and retry passed\n";return 0;
  } catch(const std::exception & error) {std::cerr<<error.what()<<'\n';if(!root.empty()) fs::remove_all(root.parent_path());return 1;}
}
