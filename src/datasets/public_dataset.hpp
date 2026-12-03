#pragma once
#include "lidar_viewer/dataset.hpp"

namespace lidar_viewer::public_dataset {
// Recognize native dataset layouts without conversion or Python dependencies.
bool PointDirectory(const fs::path & path);
void Describe(const fs::path & points, DatasetSample & sample);
void ReadAnnotations(const DatasetSample & sample, std::size_t count, DatasetAnnotations & annotations);
}  // namespace lidar_viewer::public_dataset
