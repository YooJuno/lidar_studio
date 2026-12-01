#pragma once

#include <imgui.h>

namespace lidar_viewer::rendering
{
// Viridis by Nathaniel J. Smith, Stefan van der Walt, and Eric Firing (CC0),
// with brighter near-range stops for the dark canvas.
// https://github.com/BIDS/colormap/blob/master/colormaps.py
inline constexpr ImU32 kPanoramaRangeColors[] = {
  IM_COL32(112, 64, 139, 255), IM_COL32(105, 76, 148, 255), IM_COL32(92, 88, 151, 255),
  IM_COL32(76, 96, 151, 255), IM_COL32(64, 102, 150, 255), IM_COL32(53, 112, 148, 255),
  IM_COL32(43, 122, 144, 255), IM_COL32(35, 136, 142, 255), IM_COL32(31, 152, 139, 255),
  IM_COL32(34, 168, 132, 255), IM_COL32(53, 183, 121, 255), IM_COL32(84, 197, 104, 255),
  IM_COL32(122, 209, 81, 255), IM_COL32(165, 219, 54, 255), IM_COL32(210, 226, 27, 255),
  IM_COL32(253, 231, 37, 255),
};
inline constexpr ImU32 kPanoramaGroundColor = IM_COL32(202, 123, 95, 255);
}  // namespace lidar_viewer::rendering
