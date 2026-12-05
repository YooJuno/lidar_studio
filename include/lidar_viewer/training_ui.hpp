#pragma once
#include "lidar_viewer/ui_layout.hpp"
#include <filesystem>
#include <memory>
namespace lidar_viewer
{
struct DatasetAnnotations;

class TrainingWorkspace
{
public:
  TrainingWorkspace();~TrainingWorkspace();
  void Draw(bool open,const UiLayout & layout,const std::filesystem::path & dataset,
    const DatasetAnnotations * sample_annotations,bool select_dataset);
  bool Running() const;
  bool DatasetLocked() const;
private:
  struct Impl;std::unique_ptr<Impl> impl_;
};
}
