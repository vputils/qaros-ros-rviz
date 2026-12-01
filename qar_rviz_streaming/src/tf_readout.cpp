// Copyright 2026 QuaternAR
// SPDX-License-Identifier: MIT

#include "qar_rviz_streaming/tf_readout.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace qar_rviz_streaming
{
namespace
{

constexpr double kPi = 3.14159265358979323846;
/// |m20| from here on is gimbal lock: cos(pitch) is below 1.5e-6.
constexpr double kLockLimit = 1.0 - 1e-12;

/// The number with @p decimals decimals, and no sign when it rounds to zero.
std::string fixed(double value, int decimals)
{
  char text[64];
  std::snprintf(text, sizeof(text), "%.*f", decimals, value);
  std::string out = text;
  if (!out.empty() && out[0] == '-') {
    bool zero = true;
    for (const char c : out) {
      if (c >= '1' && c <= '9') {
        zero = false;
        break;
      }
    }
    if (zero) {
      out.erase(0, 1);
    }
  }
  return out;
}

struct Quat
{
  double x, y, z, w;
};

Quat normalised(const TfPose & pose)
{
  const double n = std::sqrt(
    pose.qx * pose.qx + pose.qy * pose.qy + pose.qz * pose.qz + pose.qw * pose.qw);
  if (!(n > 1e-12)) {
    return Quat{0.0, 0.0, 0.0, 1.0};
  }
  return Quat{pose.qx / n, pose.qy / n, pose.qz / n, pose.qw / n};
}

}  // namespace

const char * to_string(TfRotation rotation)
{
  return rotation == TfRotation::Quaternion ? "quat" : "rpy";
}

TfRpy tf_quaternion_to_rpy(double qx, double qy, double qz, double qw)
{
  TfPose pose;
  pose.qx = qx;
  pose.qy = qy;
  pose.qz = qz;
  pose.qw = qw;
  const Quat q = normalised(pose);
  // The entries of the rotation matrix that the formula reads.
  const double m00 = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
  const double m01 = 2.0 * (q.x * q.y - q.w * q.z);
  const double m02 = 2.0 * (q.x * q.z + q.w * q.y);
  const double m10 = 2.0 * (q.x * q.y + q.w * q.z);
  const double m20 = 2.0 * (q.x * q.z - q.w * q.y);
  const double m21 = 2.0 * (q.y * q.z + q.w * q.x);
  const double m22 = 1.0 - 2.0 * (q.x * q.x + q.y * q.y);
  TfRpy out;
  if (std::fabs(m20) >= kLockLimit) {
    // Gimbal lock: yaw is taken as 0 and roll carries the rotation about the locked axis.
    out.yaw = 0.0;
    if (m20 < 0.0) {
      out.pitch = kPi / 2.0;
      out.roll = std::atan2(m01, m02);
    } else {
      out.pitch = -kPi / 2.0;
      out.roll = std::atan2(-m01, -m02);
    }
    return out;
  }
  out.pitch = -std::asin(m20);
  const double c = std::cos(out.pitch);
  out.roll = std::atan2(m21 / c, m22 / c);
  out.yaw = std::atan2(m10 / c, m00 / c);
  return out;
}

std::string tf_format_translation(const TfPose & pose)
{
  return "x " + fixed(pose.tx, 3) + "  y " + fixed(pose.ty, 3) + "  z " + fixed(pose.tz, 3) +
         " m";
}

std::string tf_format_rpy(const TfPose & pose)
{
  const TfRpy rpy = tf_quaternion_to_rpy(pose.qx, pose.qy, pose.qz, pose.qw);
  const double deg = 180.0 / kPi;
  return "R " + fixed(rpy.roll * deg, 1) + "  P " + fixed(rpy.pitch * deg, 1) + "  Y " +
         fixed(rpy.yaw * deg, 1) + " deg";
}

std::string tf_format_quaternion(const TfPose & pose)
{
  const Quat q = normalised(pose);
  return "x " + fixed(q.x, 4) + "  y " + fixed(q.y, 4) + "  z " + fixed(q.z, 4) + "  w " +
         fixed(q.w, 4);
}

std::string tf_format_rotation(const TfPose & pose, TfRotation rotation)
{
  return rotation == TfRotation::Quaternion ? tf_format_quaternion(pose) : tf_format_rpy(pose);
}

std::string tf_format_pose(const TfPose & pose, TfRotation rotation)
{
  return tf_format_translation(pose) + "    " + tf_format_rotation(pose, rotation);
}

double tf_distance(const TfPose & pose)
{
  return std::sqrt(pose.tx * pose.tx + pose.ty * pose.ty + pose.tz * pose.tz);
}

std::string tf_format_length(const TfPose & pose)
{
  return fixed(tf_distance(pose), 3) + " m";
}

std::string tf_format_distance(const TfPose & pose)
{
  return "Distance " + tf_format_length(pose);
}

std::string tf_format_common_time(const TfLookupResult & result)
{
  if (result.is_static || result.stamp_ns == 0) {
    return "static";
  }
  return "newest common time " + fixed(std::max(0.0, result.age_s), 1) + " s ago";
}

std::string tf_format_last_known(double age_s)
{
  return "last known, " + std::to_string(static_cast<long long>(std::floor(std::max(0.0, age_s)))) +
         " s old";
}

std::string tf_text_not_connected(const std::string & a, const std::string & b)
{
  return "No transform: " + a + " and " + b + " are not connected";
}

std::string tf_text_showing(std::size_t shown, std::size_t total)
{
  return "Showing " + std::to_string(shown) + " of " + std::to_string(total) + " frames";
}

}  // namespace qar_rviz_streaming
