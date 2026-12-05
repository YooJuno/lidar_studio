#pragma once
#include "lidar_viewer/ui_layout.hpp"
#include <filesystem>
#include <memory>
namespace lidar_viewer
{
class TrainingWorkspace
{
public:
  TrainingWorkspace();~TrainingWorkspace();
  void Draw(bool open,const UiLayout & layout,const std::filesystem::path & dataset);
  bool Running() const;
private:
  struct Impl;std::unique_ptr<Impl> impl_;
};
}
