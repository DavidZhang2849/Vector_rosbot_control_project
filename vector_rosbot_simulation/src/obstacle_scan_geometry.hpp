#pragma once

#include <algorithm>
#include <cmath>
#include <limits>

#include <ignition/math/AxisAlignedBox.hh>
#include <ignition/math/Pose3.hh>

namespace vector_rosbot_simulation
{
// Transform all eight corners: using only min/max loses rotated geometry.
inline ignition::math::AxisAlignedBox worldBounds(
  const ignition::math::AxisAlignedBox &box, const ignition::math::Pose3d &pose)
{
  ignition::math::AxisAlignedBox result;
  for (int corner = 0; corner < 8; ++corner) {
    ignition::math::Vector3d point(
      corner & 1 ? box.Max().X() : box.Min().X(),
      corner & 2 ? box.Max().Y() : box.Min().Y(),
      corner & 4 ? box.Max().Z() : box.Min().Z());
    point = pose.Pos() + pose.Rot().RotateVector(point);
    if (corner == 0) {
      result = ignition::math::AxisAlignedBox(point, point);
    } else {
      result.Merge(ignition::math::AxisAlignedBox(point, point));
    }
  }
  return result;
}

// A conservative horizontal projection through the whole collision-height
// band, not a physical single-plane lidar. This also detects low boxes.
inline double projectedHit(
  const ignition::math::AxisAlignedBox &box,
  const ignition::math::Vector3d &origin, double yaw,
  double min_height, double max_height, double max_range)
{
  const double no_hit = std::numeric_limits<double>::infinity();
  if (box.Max().Z() < origin.Z() + min_height ||
    box.Min().Z() > origin.Z() + max_height)
  {
    return no_hit;
  }
  const double direction[2] = {std::cos(yaw), std::sin(yaw)};
  double near = 0.0;
  double far = max_range;
  for (int axis = 0; axis < 2; ++axis) {
    if (std::abs(direction[axis]) < 1e-12) {
      if (origin[axis] < box.Min()[axis] || origin[axis] > box.Max()[axis]) {
        return no_hit;
      }
      continue;
    }
    const double a = (box.Min()[axis] - origin[axis]) / direction[axis];
    const double b = (box.Max()[axis] - origin[axis]) / direction[axis];
    near = std::max(near, std::min(a, b));
    far = std::min(far, std::max(a, b));
    if (near > far) {
      return no_hit;
    }
  }
  return near;
}
}  // namespace vector_rosbot_simulation
