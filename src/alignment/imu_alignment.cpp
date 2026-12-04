#include "lidar_viewer/imu_alignment.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <set>
#include <utility>

namespace lidar_viewer
{
namespace
{
constexpr double pi = 3.14159265358979323846;
constexpr std::int64_t kMaxHeaderClockOffsetDifferenceNs = 250000000;
double Norm(const ImuVector & v) { return std::hypot(v.x, v.y, v.z); }
bool Finite(const ImuVector & v) { return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z); }
ImuVector Unit(ImuVector v) { const double n = Norm(v); return {v.x / n, v.y / n, v.z / n}; }
ImuQuaternion Inverse(const ImuQuaternion & q) { return {-q.x, -q.y, -q.z, q.w}; }
ImuVector Blend(const ImuVector & prior, const ImuVector & sample, double weight)
{
  return {prior.x + weight * (sample.x - prior.x), prior.y + weight * (sample.y - prior.y),
    prior.z + weight * (sample.z - prior.z)};
}

double TiltRate(const ImuVector & angular_velocity, const ImuVector & up)
{
  return Norm({angular_velocity.y * up.z - angular_velocity.z * up.y,
    angular_velocity.z * up.x - angular_velocity.x * up.z,
    angular_velocity.x * up.y - angular_velocity.y * up.x});
}
}  // namespace

std::optional<ImuQuaternion> NormalizeImuRotation(const ImuQuaternion & q)
{
  const double n = std::hypot(std::hypot(q.x, q.y), std::hypot(q.z, q.w));
  if (!std::isfinite(n) || n < 1e-8) return std::nullopt;
  return ImuQuaternion{q.x / n, q.y / n, q.z / n, q.w / n};
}

ImuQuaternion MultiplyImuRotation(const ImuQuaternion & a, const ImuQuaternion & b)
{
  return {a.w*b.x+a.x*b.w+a.y*b.z-a.z*b.y, a.w*b.y-a.x*b.z+a.y*b.w+a.z*b.x,
    a.w*b.z+a.x*b.y-a.y*b.x+a.z*b.w, a.w*b.w-a.x*b.x-a.y*b.y-a.z*b.z};
}

ImuQuaternion ImuRotationFromRpy(double roll, double pitch, double yaw)
{
  const double cr=std::cos(roll/2), sr=std::sin(roll/2), cp=std::cos(pitch/2), sp=std::sin(pitch/2);
  const double cy=std::cos(yaw/2), sy=std::sin(yaw/2);
  return {sr*cp*cy-cr*sp*sy, cr*sp*cy+sr*cp*sy, cr*cp*sy-sr*sp*cy, cr*cp*cy+sr*sp*sy};
}

ImuVector RotateImuVector(const ImuQuaternion & q, const ImuVector & v)
{
  const auto p = MultiplyImuRotation(MultiplyImuRotation(q, {v.x, v.y, v.z, 0}), Inverse(q));
  return {p.x, p.y, p.z};
}

void NormalizeLivoxImuAcceleration(std::vector<ImuObservation> & observations)
{
  // Livox Driver2 forwards acceleration in g from the sensor. Confirm the
  // units from the recording, since some publishers already convert to SI.
  constexpr double gravity = 9.80665;
  std::size_t valid = 0, near_one_g = 0;
  for (const auto & sample : observations) {
    if (!sample.acceleration_valid) continue;
    const auto & gyro = sample.angular_velocity;
    const double turn_rate = std::hypot(gyro.x, gyro.y, gyro.z);
    // Use stationary samples to distinguish units, as in gravity estimation.
    const bool gyro_usable = sample.gyro_valid && turn_rate < 20;
    if (gyro_usable && turn_rate >= .35) continue;
    const auto & acceleration = sample.acceleration;
    const double magnitude = std::hypot(acceleration.x, acceleration.y, acceleration.z);
    if (!std::isfinite(magnitude)) continue;
    ++valid;
    if (std::abs(magnitude - 1) < 1.5 / gravity) ++near_one_g;
  }
  if (near_one_g <= valid / 2) return;
  for (auto & sample : observations) {
    auto & acceleration = sample.acceleration;
    acceleration.x *= gravity;
    acceleration.y *= gravity;
    acceleration.z *= gravity;
  }
}

std::vector<ImuGravitySample> EstimateImuGravity(const std::vector<ImuObservation> & observations)
{
  constexpr double gravity = 9.80665;
  constexpr double acceleration_filter_seconds = .12;
  constexpr std::int64_t maximum_reference_age_ns = 500000000;
  constexpr std::int64_t maximum_turn_reference_age_ns = 1200000000;
  std::vector<ImuGravitySample> result;
  result.reserve(observations.size());
  std::optional<ImuVector> up;
  std::optional<ImuVector> acceleration_mean;
  std::optional<std::int64_t> previous;
  std::int64_t last_reference = 0;
  std::int64_t last_acceleration = 0;
  ImuVector previous_gyro;
  double previous_gyro_speed = 0;
  bool previous_gyro_valid = false;
  for (const auto & sample : observations) {
    // Duplicated/reversed timestamps cannot provide an integration interval.
    if (previous && sample.timestamp_ns <= *previous) continue;
    const double dt = previous ? (sample.timestamp_ns - *previous) * 1e-9 : 0;
    if (dt > .1) up.reset();
    if (acceleration_mean && sample.timestamp_ns - last_acceleration > 100000000) {
      acceleration_mean.reset();
    }
    const double gyro_norm = Norm(sample.angular_velocity);
    const bool gyro_valid = sample.gyro_valid && Finite(sample.angular_velocity) && gyro_norm < 20;
    std::optional<ImuQuaternion> gyro_step;
    if (previous_gyro_speed > 1e-10 && dt > 0 && dt <= .1) {
      const double angle = -previous_gyro_speed * dt / 2;
      const double scale = std::sin(angle) / previous_gyro_speed;
      gyro_step = ImuQuaternion{previous_gyro.x * scale, previous_gyro.y * scale,
        previous_gyro.z * scale, std::cos(angle)};
    }
    // Keep the vector history in the current sensor axes as the sensor turns.
    if (acceleration_mean && gyro_step) {
      acceleration_mean = RotateImuVector(*gyro_step, *acceleration_mean);
    }
    const bool acceleration_valid = sample.acceleration_valid && Finite(sample.acceleration) &&
      Norm(sample.acceleration) < 3 * gravity;
    if (acceleration_valid) {
      // Gating samples individually can select just one side of a vibration cycle.
      if (acceleration_mean) {
        const double elapsed = (sample.timestamp_ns - last_acceleration) * 1e-9;
        acceleration_mean = Blend(*acceleration_mean, sample.acceleration,
          elapsed / (acceleration_filter_seconds + elapsed));
      } else acceleration_mean = sample.acceleration;
      last_acceleration = sample.timestamp_ns;
    }
    const auto orientation = sample.orientation_valid ? NormalizeImuRotation(sample.orientation) : std::nullopt;
    ImuGravitySource source = ImuGravitySource::AccelGyro;
    if (orientation) {
      up = Unit(RotateImuVector(Inverse(*orientation), {0, 0, sample.world_ned ? -1.0 : 1.0}));
      last_reference = sample.timestamp_ns;
      source = ImuGravitySource::Orientation;
    } else {
      if (up && gyro_step) up = Unit(RotateImuVector(*gyro_step, *up));
      const bool near_gravity = acceleration_valid && std::abs(Norm(*acceleration_mean) - gravity) < 1.5;
      const auto measured = near_gravity ? std::optional<ImuVector>{Unit(*acceleration_mean)} : std::nullopt;
      // Rotation around gravity changes heading but cannot change the up vector.
      if (measured && (!gyro_valid || TiltRate(sample.angular_velocity, up ? *up : *measured) < .35)) {
        if (!up) up = *measured;
        else {
          const auto blended = Blend(*up, *measured, dt / (.7 + dt));
          if (Norm(blended) > 1e-8) up = Unit(blended);
        }
        last_reference = sample.timestamp_ns;
      } else {
        // Predict briefly during motion if the acceleration stream is still present.
        const auto maximum_age = acceleration_mean ? maximum_turn_reference_age_ns : maximum_reference_age_ns;
        if (!previous_gyro_valid || !gyro_valid || sample.timestamp_ns - last_reference > maximum_age) up.reset();
      }
    }
    if (up) result.push_back({sample.timestamp_ns, *up, source});
    previous = sample.timestamp_ns;
    previous_gyro = sample.angular_velocity;
    previous_gyro_speed = gyro_valid ? gyro_norm : 0;
    previous_gyro_valid = gyro_valid;
  }
  return result;
}

std::optional<ImuQuaternion> FindImuStaticRotation(
  const std::vector<ImuStaticRotation> & transforms, const std::string & source, const std::string & target)
{
  if (source.empty() || target.empty()) return std::nullopt;
  std::map<std::string, std::pair<std::string, ImuQuaternion>> by_child;
  std::set<std::string> ambiguous;
  for (const auto & tf : transforms) {
    const auto q = NormalizeImuRotation(tf.parent_from_child);
    if (!q) { ambiguous.insert(tf.child); continue; }
    const auto inserted = by_child.emplace(tf.child, std::make_pair(tf.parent, *q));
    if (!inserted.second) {
      const auto & previous = inserted.first->second;
      const double dot = previous.second.x*q->x + previous.second.y*q->y +
        previous.second.z*q->z + previous.second.w*q->w;
      if (previous.first != tf.parent || std::abs(dot) < 1-1e-6) ambiguous.insert(tf.child);
    }
  }
  std::vector<std::pair<std::string, ImuQuaternion>> pending{{source, {}}};
  std::set<std::string> seen{source};
  for (std::size_t i = 0; i < pending.size(); ++i) {
    const auto current = pending[i];
    if (current.first == target) return current.second;
    for (const auto & tf : transforms) {
      if (ambiguous.count(tf.child)) continue;
      const auto q = NormalizeImuRotation(tf.parent_from_child);
      if (!q) continue;
      std::string next;
      ImuQuaternion rotation;
      if (tf.child == current.first) { next = tf.parent; rotation = *q; }
      else if (tf.parent == current.first) { next = tf.child; rotation = Inverse(*q); }
      else continue;
      if (seen.insert(next).second) pending.emplace_back(next, MultiplyImuRotation(rotation, current.second));
    }
  }
  return std::nullopt;
}

FrameImuData MatchFrameImu(const ImuTimeline & timeline, std::int64_t timestamp,
  const std::string & lidar_frame, std::int64_t maximum_skew_ns,
  std::optional<std::int64_t> acquisition_timestamp)
{
  FrameImuData result;
  result.topic = timeline.topic; result.imu_frame = timeline.frame_id; result.lidar_frame = lidar_frame;
  result.imu_to_lidar = FindImuStaticRotation(timeline.static_rotations, timeline.frame_id, lidar_frame);
  const auto & clock = timeline.acquisition;
  if (acquisition_timestamp && *acquisition_timestamp > 0 && clock.timestamps.size() >= 2) {
    const auto & references = clock.references_by_receipt;
    const auto right = std::lower_bound(references.begin(), references.end(), timestamp,
      [](const auto & reference, std::int64_t value) { return reference.received_ns < value; });
    // Different delivery latencies are expected. A large discrepancy between
    // the local clock offsets is evidence that the headers have different epochs.
    // Compare locally so a common simulated clock can also be used.
    const auto cloud_offset = static_cast<long double>(timestamp) - *acquisition_timestamp;
    const auto comparable = [cloud_offset](const auto & reference) {
      const auto imu_offset = static_cast<long double>(reference.received_ns) - reference.acquired_ns;
      return std::abs(cloud_offset - imu_offset) <= kMaxHeaderClockOffsetDifferenceNs;
    };
    result.acquisition_clock = (right != references.end() && comparable(*right)) ||
      (right != references.begin() && comparable(*std::prev(right)));
    if (result.acquisition_clock) timestamp = *acquisition_timestamp;
  }
  const auto & samples = result.acquisition_clock ? clock.samples : timeline.samples;
  if (samples.empty()) {
    result.status = timeline.status.empty() ? "No usable IMU samples" : timeline.status;
    return result;
  }
  auto right = std::lower_bound(samples.begin(), samples.end(), timestamp,
    [](const auto & sample, std::int64_t value) { return sample.timestamp_ns < value; });
  auto best = right == samples.end() ? std::prev(right) : right;
  if (right != samples.begin() && std::abs(std::prev(right)->timestamp_ns - timestamp) <
    std::abs(best->timestamp_ns - timestamp)) best = std::prev(right);
  result.skew_ms = std::abs(best->timestamp_ns - timestamp) * 1e-6;
  if (std::abs(best->timestamp_ns - timestamp) > maximum_skew_ns) {
    result.status = "No IMU within 50 ms of this frame";
    const auto & raw = result.acquisition_clock ? clock.timestamps : timeline.received_timestamps;
    const auto raw_right = std::lower_bound(raw.begin(), raw.end(), timestamp);
    const bool raw_nearby = (raw_right != raw.end() && std::abs(*raw_right-timestamp) <= maximum_skew_ns) ||
      (raw_right != raw.begin() && std::abs(*std::prev(raw_right)-timestamp) <= maximum_skew_ns);
    if (raw_nearby) result.status = "IMU gravity estimate is not reliable at this frame";
    return result;
  }
  result.up = best->up;
  result.source = best->source;
  if (right != samples.begin() && right != samples.end()) {
    const auto left = std::prev(right);
    if (timestamp-left->timestamp_ns <= maximum_skew_ns && right->timestamp_ns-timestamp <= maximum_skew_ns &&
      left->source == right->source) {
      const double alpha = double(timestamp-left->timestamp_ns) / double(right->timestamp_ns-left->timestamp_ns);
      ImuVector blended{(1-alpha)*left->up.x+alpha*right->up.x, (1-alpha)*left->up.y+alpha*right->up.y,
        (1-alpha)*left->up.z+alpha*right->up.z};
      if (Norm(blended) > 1e-8) result.up = Unit(blended);
    }
  }
  result.status = result.source == ImuGravitySource::Orientation ? "IMU orientation" : "Accel/gyro gravity estimate";
  return result;
}

ImuLevelingResult ComputeImuLeveling(const std::optional<FrameImuData> & data, const ImuMountSettings & mount)
{
  ImuLevelingResult result;
  if (!data) { result.status = "No IMU recorded for this input"; return result; }
  if (!data->up) { result.status = data->status; return result; }
  auto rotation = data->imu_to_lidar;
  if (!rotation && mount.confirmed && mount.imu_frame == data->imu_frame && mount.lidar_frame == data->lidar_frame) {
    rotation = NormalizeImuRotation(ImuRotationFromRpy(mount.roll_deg*pi/180, mount.pitch_deg*pi/180, mount.yaw_deg*pi/180));
  }
  if (!rotation) { result.status = "IMU to LiDAR mount rotation is missing"; return result; }
  auto up = RotateImuVector(*rotation, *data->up);
  if (!Finite(up) || Norm(up) < 1e-8) { result.status = "Invalid IMU gravity direction"; return result; }
  const bool known_upright=mount.auto_axes && !data->imu_to_lidar &&
    data->imu_frame=="vn100_link_ned" &&
    (data->lidar_frame=="pandar_xt32" || data->lidar_frame=="pandar_xt32_forward");
  if (known_upright && up.z<-.5*Norm(up)) {
    const auto converted=RotateImuVector(*rotation,
      RotateImuVector(ImuRotationFromRpy(pi,0,0),*data->up));
    if (Finite(converted) && converted.z>.5*Norm(converted)) {up=converted;result.axes_corrected=true;}
  }
  result.roll_deg = static_cast<float>(std::atan2(up.y, up.z) * 180 / pi);
  result.pitch_deg = static_cast<float>(std::atan2(-up.x, std::hypot(up.y, up.z)) * 180 / pi);
  result.applied = true;
  result.status = data->status + (data->imu_to_lidar ? " (static TF mount)" :
    result.axes_corrected ? " (profile mount, automatic NED/FLU axes)" : " (profile mount)");
  return result;
}
}  // namespace lidar_viewer
