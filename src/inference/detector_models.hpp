#pragma once

#include "lidar_viewer/platform.hpp"
#include <array>
#include <string_view>

namespace lidar_viewer::inference {
struct DetectorModelDefinition {
  std::string_view id, config_key;
  const char * folder;
};

inline constexpr std::array<DetectorModelDefinition,6> kDetectorModels{{
  {"tiny","model_dir","centerpoint-tiny-v4.1"},
  {"short_range","short_range_model_dir","centerpoint-shortrange-v2.0.0"},
  {"base","base_model_dir","centerpoint-base-v4.1"},
  {"transfusion","transfusion_model_dir","transfusion-lidar-v2.1"},
  {"sigma","sigma_model_dir","centerpoint-sigma-v4.1"},
  {"short_range_v4","short_range_v4_model_dir","centerpoint-shortrange-v4.1"}
}};

inline std::filesystem::path DetectorDataDirectory()
{
  if (const char * data=std::getenv("XDG_DATA_HOME");data && *data && std::filesystem::u8path(data).is_absolute())
    return std::filesystem::u8path(data)/"lidar_viewer/detector";
#ifdef _WIN32
  if (const char * data=std::getenv("LOCALAPPDATA");data && *data) return std::filesystem::u8path(data)/"LiDARViewer/detector";
  return UserHome()/"AppData/Local/LiDARViewer/detector";
#elif defined(__APPLE__)
  return UserHome()/"Library/Application Support/LiDARViewer/detector";
#else
  return UserHome()/".local/share/lidar_viewer/detector";
#endif
}

inline std::filesystem::path BundledDetectorPython(const std::filesystem::path & assets)
{
#ifdef _WIN32
  return assets/"runtime/python.exe";
#else
  return assets/"runtime/bin/python3";
#endif
}

inline bool IsManagedModelDirectory(const std::filesystem::path & path,const DetectorModelDefinition & model)
{
  namespace fs=std::filesystem;
  if (path.lexically_normal()!=(DetectorDataDirectory()/model.folder).lexically_normal()) return false;
  std::error_code error;
  // A symlink or Windows junction at the model directory can refer to external weights.
  if (fs::symlink_status(path,error).type()!=fs::file_type::directory) return false;
  const auto parent=fs::canonical(path.parent_path(),error);
  if (error) return false;
  return fs::canonical(path,error)==parent/model.folder && !error;
}
} // namespace lidar_viewer::inference
