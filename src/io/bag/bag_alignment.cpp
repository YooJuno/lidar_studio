#include "lidar_viewer/bag_alignment.hpp"

#include <algorithm>
#include <cmath>
#include <numeric>
#include <unordered_set>

namespace lidar_viewer
{
namespace
{
ImuVector Add(const ImuVector & a, const ImuVector & b)
{
  return {a.x+b.x,a.y+b.y,a.z+b.z};
}

BagTransform Compose(const BagTransform & target_from_middle, const BagTransform & middle_from_source)
{
  return {MultiplyImuRotation(target_from_middle.rotation, middle_from_source.rotation),
    Add(target_from_middle.translation, RotateImuVector(target_from_middle.rotation, middle_from_source.translation))};
}

BagTransform Inverse(const BagTransform & transform)
{
  const auto & q = transform.rotation;
  const ImuQuaternion conjugate{-q.x,-q.y,-q.z,q.w};
  const auto & p = transform.translation;
  return {conjugate, RotateImuVector(conjugate, {-p.x,-p.y,-p.z})};
}

BagTransform Interpolate(const BagTransform & a, const BagTransform & b, double t)
{
  const auto & q = a.rotation;
  const auto & v = b.rotation;
  const double dot = q.x*v.x + q.y*v.y + q.z*v.z + q.w*v.w;
  const double sign = dot < 0 ? -1 : 1;
  double left = 1-t, right = t;
  if (std::abs(dot) < .9995) {
    const double angle = std::acos(std::abs(dot));
    left = std::sin((1-t)*angle)/std::sin(angle);
    right = std::sin(t*angle)/std::sin(angle);
  }
  right *= sign;
  const ImuQuaternion blended{left*q.x+right*v.x,left*q.y+right*v.y,left*q.z+right*v.z,left*q.w+right*v.w};
  const auto mix = [t](double x, double y) {return x+(y-x)*t;};
  return {*NormalizeImuRotation(blended), {mix(a.translation.x,b.translation.x),
    mix(a.translation.y,b.translation.y),mix(a.translation.z,b.translation.z)}};
}

std::string FrameName(const std::string & name)
{
  return !name.empty() && name.front() == '/' ? name.substr(1) : name;
}
}  // namespace

KittiPoint BagTransform::Apply(const KittiPoint & point) const
{
  const auto p = Add(RotateImuVector(rotation,{point.x, point.y, point.z}),translation);
  return {static_cast<float>(p.x),static_cast<float>(p.y),static_cast<float>(p.z),point.intensity};
}

void BagTransforms::Add(std::string parent, std::string child, BagTransform transform, std::optional<std::int64_t> timestamp_ns)
{
  parent = FrameName(parent);
  child = FrameName(child);
  const auto rotation = NormalizeImuRotation(transform.rotation);
  const auto & t = transform.translation;
  if (parent.empty() || child.empty() || parent == child || !rotation ||
      !std::isfinite(t.x) || !std::isfinite(t.y) || !std::isfinite(t.z)) return;
  auto & track = tracks_[child];
  if (!track.parent.empty() && track.parent != parent) {
    track.conflicting = true;
    return;
  }
  track.parent = std::move(parent);
  transform.rotation = *rotation;
  if (timestamp_ns) track.timed.push_back({*timestamp_ns,transform});
  else track.fixed = transform;
}

void BagTransforms::Sort()
{
  for (auto & [child,track] : tracks_) {
    std::stable_sort(track.timed.begin(), track.timed.end(), [](const Sample & a, const Sample & b) {return a.time < b.time;});
  }
}

std::optional<BagTransform> BagTransforms::Track::At(std::optional<std::int64_t> timestamp_ns) const
{
  if (conflicting) return {};
  if (timed.empty()) return fixed;
  if (!timestamp_ns) return {};
  const auto next = std::upper_bound(timed.begin(),timed.end(),*timestamp_ns,
    [](std::int64_t time, const Sample & sample) {return time < sample.time;});
  if (next == timed.begin()) return {};
  const auto previous = next-1;
  if (previous->time == *timestamp_ns) return previous->transform;
  if (next == timed.end()) return {};
  const double gap = static_cast<double>(next->time)-previous->time;
  if (gap > 1e9) return {};
  return Interpolate(previous->transform,next->transform,
    (static_cast<double>(*timestamp_ns)-previous->time)/gap);
}

std::optional<BagTransform> BagTransforms::Find(const std::string & source, const std::string & target,
  std::optional<std::int64_t> timestamp_ns) const
{
  auto node = FrameName(source);
  const auto target_frame = FrameName(target);
  if (node.empty() || target_frame.empty()) return {};
  std::unordered_map<std::string,BagTransform> ancestor;
  BagTransform accumulated;
  while (ancestor.emplace(node,accumulated).second) {
    const auto track = tracks_.find(node);
    if (track == tracks_.end()) break;
    const auto link = track->second.At(timestamp_ns);
    if (!link) break;
    accumulated = Compose(*link,accumulated);
    node = track->second.parent;
  }
  node = target_frame;
  accumulated = {};
  std::unordered_set<std::string> visited;
  while (visited.insert(node).second) {
    const auto common = ancestor.find(node);
    if (common != ancestor.end()) return Compose(Inverse(accumulated), common->second);
    const auto track = tracks_.find(node);
    if (track == tracks_.end()) break;
    const auto link = track->second.At(timestamp_ns);
    if (!link) break;
    accumulated = Compose(*link,accumulated);
    node = track->second.parent;
  }
  return {};
}

std::optional<BagTransform> BagTransforms::Match(const std::string & source, const std::string & target,
  std::optional<std::int64_t> source_stamp, std::optional<std::int64_t> target_stamp) const
{
  if (source_stamp && target_stamp && source_stamp != target_stamp) {
    // A recorded fixed frame lets the two measurements use their own poses.
    for (const auto * fixed : {"odom","map"}) {
      const auto fixed_from_source = Find(source,fixed,source_stamp);
      const auto fixed_from_target = Find(target,fixed,target_stamp);
      if (fixed_from_source && fixed_from_target) return Compose(Inverse(*fixed_from_target),*fixed_from_source);
    }
  }
  return Find(source,target,target_stamp);
}

std::vector<std::optional<std::size_t>> PairBagTimes(const std::vector<std::int64_t> & reference,
  const std::vector<std::int64_t> & extra, std::int64_t maximum_skew_ns)
{
  const auto order = [](const auto & times) {
    std::vector<std::size_t> indices(times.size());
    std::iota(indices.begin(),indices.end(),0);
    std::stable_sort(indices.begin(),indices.end(),[&](std::size_t a, std::size_t b) {return times[a]<times[b];});
    return indices;
  };
  const auto primary = order(reference), secondary = order(extra);
  std::vector<std::optional<std::size_t>> result(reference.size());
  auto start = secondary.begin();
  for (const auto index : primary) {
    if (start == secondary.end()) break;
    const auto time = reference[index];
    auto next = std::lower_bound(start,secondary.end(),time,[&](std::size_t i, std::int64_t t) {return extra[i]<t;});
    const auto distance = [&](std::size_t i) {return std::abs(static_cast<long double>(extra[i])-time);};
    if (next != start && (next == secondary.end() || distance(*(next-1)) <= distance(*next))) --next;
    if (next != secondary.end() && distance(*next) <= maximum_skew_ns) {
      result[index] = *next;
      start = next+1;
    } else {
      start = std::lower_bound(start,secondary.end(),time,[&](std::size_t i, std::int64_t t) {return extra[i]<t;});
    }
  }
  return result;
}
}  // namespace lidar_viewer
