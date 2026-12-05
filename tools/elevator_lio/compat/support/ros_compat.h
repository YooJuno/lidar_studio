// SPDX-License-Identifier: GPL-2.0-or-later
#pragma once

#include <memory>
#include <string>

namespace lio_ros {
using Time = double;
inline double time_to_seconds(Time stamp) {return stamp;}
inline Time time_from_seconds(double stamp) {return stamp;}

struct Header {Time stamp{}; std::string frame_id;};
struct Vector3 {double x{}, y{}, z{};};
struct Imu {Header header; Vector3 linear_acceleration, angular_velocity;};
using ImuConstPtr = std::shared_ptr<const Imu>;

struct Bool {bool data{};};
struct ElevatorState {
  Header header;
  bool in_elevator{};
  double displacement{}, velocity{}, acceleration{};
};

template<class Message> struct Publisher {void publish(const Message &) {}};
struct Node {
  template<class Message> Publisher<Message> advertise(const char *, int, bool) {return {};}
};
}

#define ROS_DEBUG_STREAM_THROTTLE(period, message) ((void)0)
