// Copyright 2026 QuaternAR
// SPDX-License-Identifier: MIT

#ifndef QAR_RVIZ_STREAMING__TF_READOUT_HPP_
#define QAR_RVIZ_STREAMING__TF_READOUT_HPP_

/// @file tf_readout.hpp
/// @brief What the TF page prints about a transform: the pose, the distance and the age of the
/// numbers, in the formats of the page. Pure: standard library only.
///
/// ## Meaning
///
/// A @ref TfPose is the pose of the SOURCE frame expressed in the TARGET frame, as
/// `tf2_echo <target> <source>` prints it: the translation of the source's origin in the
/// target and the rotation that carries the target's axes onto the source's.
///
/// ## Formats
///
///  * translation, metres with three decimals: `x 0.000  y 0.000  z 1.000 m`;
///  * rotation, primary, degrees with one decimal: `R 0.0  P 0.0  Y 0.0 deg`;
///  * rotation, secondary, a unit quaternion with four decimals: `x 0.0000  y 0.0000  z 0.7071
///    w 0.7071`.
/// A value that rounds to zero prints without a sign (never `-0.000`).
///
/// ## The rotation convention
///
/// Roll, pitch and yaw are rotations about the FIXED axes X, Y and Z of the target frame, in the
/// order roll about X, then pitch about Y, then yaw about Z: R = Rz(yaw) * Ry(pitch) * Rx(roll).
/// This is the convention of `tf2::Matrix3x3::getRPY` and of the roll, pitch and yaw lines of
/// `tf2_echo`. Pitch lies in -90..90 degrees. At pitch of +-90 degrees (gimbal lock) only the
/// sum or the difference of roll and yaw is defined; yaw is then reported as 0 and roll carries
/// the whole rotation.

#include <cstddef>
#include <cstdint>
#include <string>

namespace qar_rviz_streaming
{

struct TfPose
{
  double tx = 0.0, ty = 0.0, tz = 0.0;
  double qx = 0.0, qy = 0.0, qz = 0.0, qw = 1.0;
};

/// Radians.
struct TfRpy
{
  double roll = 0.0;
  double pitch = 0.0;
  double yaw = 0.0;
};

/// Roll, pitch, yaw of the (not necessarily normalised) quaternion; see the convention above.
/// A zero quaternion reads as the identity.
TfRpy tf_quaternion_to_rpy(double qx, double qy, double qz, double qw);

enum class TfRotation : std::uint8_t { Rpy = 0, Quaternion };
/// "rpy", "quat"
const char * to_string(TfRotation rotation);

/// The answer of one lookup between two frames.
struct TfLookupResult
{
  bool ok = false;
  std::string reason;        ///< why there is no transform; empty when ok
  TfPose pose;               ///< valid when ok
  std::int64_t stamp_ns = 0; ///< the newest common time of the chain; 0 when every link is static
  bool is_static = false;    ///< every link of the chain is static
  double age_s = 0.0;        ///< the clock's reading minus the stamp, at least 0; unused if static
};

/// "x 0.000  y 0.000  z 1.000 m"
std::string tf_format_translation(const TfPose & pose);
/// "R 0.0  P 0.0  Y 0.0 deg"
std::string tf_format_rpy(const TfPose & pose);
/// "x 0.0000  y 0.0000  z 0.7071  w 0.7071" (the quaternion normalised)
std::string tf_format_quaternion(const TfPose & pose);
/// The rotation in the chosen form: @ref tf_format_rpy or @ref tf_format_quaternion.
std::string tf_format_rotation(const TfPose & pose, TfRotation rotation);
/// The translation and the rotation in the chosen form, separated by four spaces.
std::string tf_format_pose(const TfPose & pose, TfRotation rotation);

/// The length of the translation, metres.
double tf_distance(const TfPose & pose);
/// "1.118 m"
std::string tf_format_length(const TfPose & pose);
/// "Distance 1.118 m"
std::string tf_format_distance(const TfPose & pose);
/// "static" for a chain of static links, otherwise "newest common time 0.2 s ago".
std::string tf_format_common_time(const TfLookupResult & result);
/// "last known, 12 s old" (whole seconds)
std::string tf_format_last_known(double age_s);

// The fixed texts of the page.
constexpr const char * kTfTextSelectFrame = "Select a frame";
constexpr const char * kTfTextSelectSecond = "Select the second frame";
constexpr const char * kTfTextRoot = "none (this is a root)";
constexpr const char * kTfTextNoData = "No TF data";
constexpr const char * kTfTextNoDataDetail = "Nothing has been published on /tf or /tf_static yet";

/// "No transform: <a> and <b> are not connected"
std::string tf_text_not_connected(const std::string & a, const std::string & b);
/// "Showing 256 of 300 frames"
std::string tf_text_showing(std::size_t shown, std::size_t total);

}  // namespace qar_rviz_streaming

#endif  // QAR_RVIZ_STREAMING__TF_READOUT_HPP_
