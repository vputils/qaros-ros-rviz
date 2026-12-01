// Copyright 2026 QuaternAR
// SPDX-License-Identifier: MIT

#ifndef QAR_RVIZ_STREAMING__AR_OUTGOING_HPP_
#define QAR_RVIZ_STREAMING__AR_OUTGOING_HPP_

/// @file ar_outgoing.hpp
/// @brief What the plugin fills in a message that an AR page sends, and the list of frames a
/// frame picker offers.
///
/// A page has no keyboard and no clock. The stamp of every header, a frame that was left empty,
/// the covariance of a pose estimate and an orientation that was never touched are set here,
/// right before the message is published, called or sent as a goal. The frame list is the
/// plugin's view of the TF tree, with the fixed frame of RViz first. Standard library,
/// `qar_ui_model` and the TF tree model only.

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "qar_rviz_streaming/tf_tree_model.hpp"

#include "qar_ui_model/type_description.hpp"
#include "qar_ui_model/ui_value.hpp"

namespace qar_rviz_streaming
{

/// What a frame picker lists at most (the list pages five rows at a time).
constexpr std::size_t kMaxOfferedFrames = 64;

/// @brief The facts the plugin knows when a message leaves.
struct OutgoingFacts
{
  std::int32_t stamp_sec = 0;       ///< the clock of the RViz node (it follows use_sim_time)
  std::uint32_t stamp_nanosec = 0;
  std::string default_frame;        ///< the frame of a header whose frame is empty
};

/// @brief Fills what a page cannot set, in place.
///
/// Every `std_msgs/msg/Header` that is not an array element (any depth the generator lays out)
/// gets the stamp of @p facts, and an empty `frame_id` takes `default_frame`; a
/// `geometry_msgs/msg/PoseWithCovariance` whose covariance is all zero gets the diagonal that
/// the 2D pose estimate tool publishes (x 0.25, y 0.25, yaw 0.0685389); a
/// `geometry_msgs/msg/Quaternion` whose four members are all zero becomes the identity.
/// Arrays are left as they are.
/// @return One short text per change, for the log ("header: stamp, frame 'map'").
std::vector<std::string> prepare_outgoing(
  qar_ui_model::UiValue & payload, const qar_ui_model::MessageDescription & message,
  const OutgoingFacts & facts);

/// @brief True when every number of @p payload outside a `header` is zero: a velocity command
/// that stops. A payload without a number is zero too.
bool is_zero_command(const qar_ui_model::UiValue & payload);

/// @brief What a velocity command says, for the log: `forward 0.30 m/s, strafe 0.00 m/s, turn
/// 0.50 rad/s`, or `zero` when every number outside the header is zero. @p prefix is the path of
/// the twist inside the payload: empty for `geometry_msgs/msg/Twist`, `twist` for
/// `geometry_msgs/msg/TwistStamped`. A value on another axis (up, roll, pitch) adds `, other axes
/// not zero`.
std::string velocity_summary(const qar_ui_model::UiValue & payload, const std::string & prefix);

/// @brief The magnitudes of a jog, one per kind of motion (all >= 0).
struct JogSpeeds
{
  double forward = 0.0;  ///< m/s, for `forward` and `back`
  double strafe = 0.0;   ///< m/s, for `strafe_left` and `strafe_right`
  double turn = 0.0;     ///< rad/s, for `turn_left` and `turn_right`
};

/// @brief The velocity command of one tap on the pad: the default message of @p message, the
/// header of @p draft copied into it when the draft has one (the frame of a TwistStamped), and
/// the ONE axis of @p direction set to its speed (`forward`, `back`, `turn_left`, `turn_right`,
/// `strafe_left`, `strafe_right`; left is positive). `curve_left` and `curve_right` set two axes:
/// forward at the forward speed and half the turn speed (left positive). The result is checked
/// with `validate_value`.
/// @param prefix as for velocity_summary().
/// @param error filled when the direction is unknown, the message has no such axis or the check
/// fails.
/// @return Whether @p out holds the message.
bool jog_command(
  const qar_ui_model::MessageDescription & message, const std::string & prefix,
  const std::string & direction, const JogSpeeds & speeds, const qar_ui_model::UiValue * draft,
  qar_ui_model::UiValue & out, std::string & error);

/// @brief The frames a picker offers: @p fixed_frame first (when not empty), then the other
/// frames of its tree in name order, then the frames of the other trees; at most @p max_entries.
std::vector<std::string> offered_frames(
  const TfTreeModel & model, const std::string & fixed_frame,
  std::size_t max_entries = kMaxOfferedFrames);

/// @brief The frame a new draft starts with: `base_link` for a velocity command when the TF tree
/// has it, otherwise the fixed frame of RViz.
std::string default_draft_frame(
  bool velocity_command, const TfTreeModel & model, const std::string & fixed_frame);

}  // namespace qar_rviz_streaming

#endif  // QAR_RVIZ_STREAMING__AR_OUTGOING_HPP_
