// SPDX-License-Identifier: GPL-2.0-or-later
#pragma once

#include "estimator/ESEKF.h"
#include <pcl/filters/voxel_grid.h>

namespace FSM {
enum class State {Waitting, Initializing, IMUProcess, LidarProcess, ImgProcess};
enum class Event {ImgEnd, LidarEnd};
extern State current_state;
inline void dispatch(Event) {current_state = State::IMUProcess;}
}

struct LIONode {
  static void lasermap_fov_segment();
  static void map_incremental(PointCloudXYZI & cloud);
};

void init_ikd_map();
