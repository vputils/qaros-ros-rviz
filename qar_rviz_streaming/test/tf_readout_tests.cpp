// Copyright 2026 QuaternAR
// SPDX-License-Identifier: MIT
//
// The formats of the TF readout and its rotation convention against hand-computed values: the
// quaternions are composed here from the three axis rotations, R = Rz(yaw) * Ry(pitch) *
// Rx(roll), and the angles must come back.

#include <gtest/gtest.h>

#include <cmath>
#include <string>

#include "qar_rviz_streaming/tf_readout.hpp"

namespace
{

using qar_rviz_streaming::TfLookupResult;
using qar_rviz_streaming::TfPose;
using qar_rviz_streaming::TfRotation;
using qar_rviz_streaming::TfRpy;

constexpr double kPi = 3.14159265358979323846;
constexpr double kHalf = 0.70710678118654752440;  // sin(45 deg) = cos(45 deg)

struct Q
{
  double x, y, z, w;
};

Q about(char axis, double degrees)
{
  const double h = degrees * kPi / 360.0;
  const double s = std::sin(h);
  const double c = std::cos(h);
  return Q{axis == 'x' ? s : 0.0, axis == 'y' ? s : 0.0, axis == 'z' ? s : 0.0, c};
}

/// The Hamilton product a * b: b is applied first.
Q mul(const Q & a, const Q & b)
{
  return Q{
    a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
    a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
    a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
    a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z};
}

/// Rz(yaw) * Ry(pitch) * Rx(roll)
Q from_rpy(double roll, double pitch, double yaw)
{
  return mul(about('z', yaw), mul(about('y', pitch), about('x', roll)));
}

TfPose pose_with(const Q & q, double x = 0.0, double y = 0.0, double z = 0.0)
{
  TfPose p;
  p.tx = x;
  p.ty = y;
  p.tz = z;
  p.qx = q.x;
  p.qy = q.y;
  p.qz = q.z;
  p.qw = q.w;
  return p;
}

TfRpy degrees(const TfRpy & r)
{
  return TfRpy{r.roll * 180.0 / kPi, r.pitch * 180.0 / kPi, r.yaw * 180.0 / kPi};
}

}  // namespace

TEST(TfReadout, TheIdentityReadsZeros)
{
  const TfPose p;
  EXPECT_EQ(qar_rviz_streaming::tf_format_translation(p), "x 0.000  y 0.000  z 0.000 m");
  EXPECT_EQ(qar_rviz_streaming::tf_format_rpy(p), "R 0.0  P 0.0  Y 0.0 deg");
  EXPECT_EQ(
    qar_rviz_streaming::tf_format_quaternion(p), "x 0.0000  y 0.0000  z 0.0000  w 1.0000");
}

TEST(TfReadout, AQuarterTurnAboutEachAxisIsNinetyDegrees)
{
  EXPECT_EQ(
    qar_rviz_streaming::tf_format_rpy(pose_with(Q{0.0, 0.0, kHalf, kHalf})),
    "R 0.0  P 0.0  Y 90.0 deg");
  EXPECT_EQ(
    qar_rviz_streaming::tf_format_rpy(pose_with(Q{kHalf, 0.0, 0.0, kHalf})),
    "R 90.0  P 0.0  Y 0.0 deg");
  // Pitch +45 degrees about Y: sin(22.5), cos(22.5) hand-evaluated to 0.382683 and 0.923880.
  EXPECT_EQ(
    qar_rviz_streaming::tf_format_rpy(pose_with(Q{0.0, 0.3826834324, 0.0, 0.9238795325})),
    "R 0.0  P 45.0  Y 0.0 deg");
}

TEST(TfReadout, PitchOfPlusAndMinusNinetyDegreesIsClampedAndYawIsZero)
{
  const TfPose up = pose_with(Q{0.0, kHalf, 0.0, kHalf});
  EXPECT_EQ(qar_rviz_streaming::tf_format_rpy(up), "R 0.0  P 90.0  Y 0.0 deg");
  const TfPose down = pose_with(Q{0.0, -kHalf, 0.0, kHalf});
  EXPECT_EQ(qar_rviz_streaming::tf_format_rpy(down), "R 0.0  P -90.0  Y 0.0 deg");
  // A roll of 30 degrees on top of the locked pitch is carried by roll alone.
  EXPECT_EQ(
    qar_rviz_streaming::tf_format_rpy(pose_with(from_rpy(30.0, 90.0, 0.0))),
    "R 30.0  P 90.0  Y 0.0 deg");
  EXPECT_EQ(
    qar_rviz_streaming::tf_format_rpy(pose_with(from_rpy(30.0, -90.0, 0.0))),
    "R 30.0  P -90.0  Y 0.0 deg");
}

TEST(TfReadout, ACombinedRotationReturnsTheAnglesItWasMadeFrom)
{
  const Q q = from_rpy(30.0, 20.0, 10.0);
  const TfRpy r = degrees(qar_rviz_streaming::tf_quaternion_to_rpy(q.x, q.y, q.z, q.w));
  EXPECT_NEAR(r.roll, 30.0, 1e-9);
  EXPECT_NEAR(r.pitch, 20.0, 1e-9);
  EXPECT_NEAR(r.yaw, 10.0, 1e-9);
  EXPECT_EQ(
    qar_rviz_streaming::tf_format_rpy(pose_with(from_rpy(-120.0, -35.0, 170.0))),
    "R -120.0  P -35.0  Y 170.0 deg");
}

TEST(TfReadout, TheAxesAreFixedAndYawIsAppliedLast)
{
  // A roll of 90 degrees and then a yaw of 90 degrees, both about the FIXED axes of the target,
  // reads roll 90, yaw 90.
  const Q q = from_rpy(90.0, 0.0, 90.0);
  const TfRpy r = degrees(qar_rviz_streaming::tf_quaternion_to_rpy(q.x, q.y, q.z, q.w));
  EXPECT_NEAR(r.roll, 90.0, 1e-9);
  EXPECT_NEAR(r.pitch, 0.0, 1e-9);
  EXPECT_NEAR(r.yaw, 90.0, 1e-9);
  // The +y axis of the source lands where Rz(90) Rx(90) puts it: Rx(90) turns +y into +z, and
  // Rz(90) leaves +z alone.
  // R * (0, 1, 0) from the quaternion: v' = v + 2 w (u x v) + 2 u x (u x v), u = (x, y, z).
  const double vx = 0.0, vy = 1.0, vz = 0.0;
  const double cx = q.y * vz - q.z * vy, cy = q.z * vx - q.x * vz, cz = q.x * vy - q.y * vx;
  const double dx = q.y * cz - q.z * cy, dy = q.z * cx - q.x * cz, dz = q.x * cy - q.y * cx;
  EXPECT_NEAR(vx + 2.0 * q.w * cx + 2.0 * dx, 0.0, 1e-12);
  EXPECT_NEAR(vy + 2.0 * q.w * cy + 2.0 * dy, 0.0, 1e-12);
  EXPECT_NEAR(vz + 2.0 * q.w * cz + 2.0 * dz, 1.0, 1e-12);
}

TEST(TfReadout, AnUnnormalisedOrZeroQuaternionIsRead)
{
  EXPECT_EQ(
    qar_rviz_streaming::tf_format_rpy(pose_with(Q{0.0, 0.0, 2.0, 2.0})),
    "R 0.0  P 0.0  Y 90.0 deg");
  EXPECT_EQ(
    qar_rviz_streaming::tf_format_quaternion(pose_with(Q{0.0, 0.0, 2.0, 2.0})),
    "x 0.0000  y 0.0000  z 0.7071  w 0.7071");
  EXPECT_EQ(qar_rviz_streaming::tf_format_rpy(pose_with(Q{0.0, 0.0, 0.0, 0.0})),
    "R 0.0  P 0.0  Y 0.0 deg");
}

TEST(TfReadout, ATranslationIsInMetresWithThreeDecimalsAndNoNegativeZero)
{
  TfPose p;
  p.tx = 1.0;
  p.ty = -0.25;
  p.tz = 0.0004;
  EXPECT_EQ(qar_rviz_streaming::tf_format_translation(p), "x 1.000  y -0.250  z 0.000 m");
  p.tx = -0.0004;
  p.tz = -1.23449;
  EXPECT_EQ(qar_rviz_streaming::tf_format_translation(p), "x 0.000  y -0.250  z -1.234 m");
  // A rotation of -0.01 degrees reads as 0.0, not -0.0.
  EXPECT_EQ(
    qar_rviz_streaming::tf_format_rpy(pose_with(from_rpy(0.0, 0.0, -0.01))),
    "R 0.0  P 0.0  Y 0.0 deg");
}

TEST(TfReadout, ThePoseJoinsTranslationAndTheChosenRotationByFourSpaces)
{
  const TfPose p = pose_with(Q{0.0, 0.0, kHalf, kHalf}, 1.0, 0.0, 0.5);
  EXPECT_EQ(
    qar_rviz_streaming::tf_format_pose(p, TfRotation::Rpy),
    "x 1.000  y 0.000  z 0.500 m    R 0.0  P 0.0  Y 90.0 deg");
  EXPECT_EQ(
    qar_rviz_streaming::tf_format_pose(p, TfRotation::Quaternion),
    "x 1.000  y 0.000  z 0.500 m    x 0.0000  y 0.0000  z 0.7071  w 0.7071");
}

TEST(TfReadout, TheRotationAloneIsTheChosenForm)
{
  const TfPose p = pose_with(Q{0.0, 0.0, kHalf, kHalf}, 1.0, 0.0, 0.5);
  EXPECT_EQ(
    qar_rviz_streaming::tf_format_rotation(p, TfRotation::Rpy), "R 0.0  P 0.0  Y 90.0 deg");
  EXPECT_EQ(
    qar_rviz_streaming::tf_format_rotation(p, TfRotation::Quaternion),
    "x 0.0000  y 0.0000  z 0.7071  w 0.7071");
}

TEST(TfReadout, TheDistanceIsTheLengthOfTheTranslation)
{
  TfPose p;
  p.tx = 1.0;
  p.tz = 0.5;
  EXPECT_NEAR(qar_rviz_streaming::tf_distance(p), std::sqrt(1.25), 1e-12);
  EXPECT_EQ(qar_rviz_streaming::tf_format_length(p), "1.118 m");
  EXPECT_EQ(qar_rviz_streaming::tf_format_distance(p), "Distance 1.118 m");
  EXPECT_EQ(qar_rviz_streaming::tf_format_distance(TfPose{}), "Distance 0.000 m");
}

TEST(TfReadout, TheCommonTimeIsStaticOrAnAge)
{
  TfLookupResult fixed;
  fixed.ok = true;
  fixed.is_static = true;
  EXPECT_EQ(qar_rviz_streaming::tf_format_common_time(fixed), "static");
  TfLookupResult live;
  live.ok = true;
  live.stamp_ns = 5'000'000'000;
  live.age_s = 0.2;
  EXPECT_EQ(qar_rviz_streaming::tf_format_common_time(live), "newest common time 0.2 s ago");
  live.age_s = -0.3;
  EXPECT_EQ(qar_rviz_streaming::tf_format_common_time(live), "newest common time 0.0 s ago");
}

TEST(TfReadout, TheTextsOfTheSpecialCasesAreTheOnesOfThePage)
{
  EXPECT_EQ(qar_rviz_streaming::tf_format_last_known(12.9), "last known, 12 s old");
  EXPECT_EQ(
    qar_rviz_streaming::tf_text_not_connected("base_link", "tool0"),
    "No transform: base_link and tool0 are not connected");
  EXPECT_STREQ(qar_rviz_streaming::kTfTextSelectFrame, "Select a frame");
  EXPECT_STREQ(qar_rviz_streaming::kTfTextSelectSecond, "Select the second frame");
  EXPECT_STREQ(qar_rviz_streaming::kTfTextRoot, "none (this is a root)");
  EXPECT_STREQ(qar_rviz_streaming::kTfTextNoData, "No TF data");
  EXPECT_STREQ(
    qar_rviz_streaming::kTfTextNoDataDetail, "Nothing has been published on /tf or /tf_static yet");
  EXPECT_STREQ(qar_rviz_streaming::to_string(TfRotation::Rpy), "rpy");
  EXPECT_STREQ(qar_rviz_streaming::to_string(TfRotation::Quaternion), "quat");
}
