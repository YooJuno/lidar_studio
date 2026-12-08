#pragma once

#include "lidar_viewer/local_driving.hpp"

#include <cstdint>

namespace lidar_viewer::local_driving_ui
{
bool DrawSettings(local_driving::Options & options);
void DrawSnapshot(const local_driving::Snapshot & snapshot, std::uintptr_t texture, float scale);
}  // namespace lidar_viewer::local_driving_ui
