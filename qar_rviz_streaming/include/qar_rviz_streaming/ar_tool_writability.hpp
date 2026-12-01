// Copyright 2026 QuaternAR
// SPDX-License-Identifier: MIT

#ifndef QAR_RVIZ_STREAMING__AR_TOOL_WRITABILITY_HPP_
#define QAR_RVIZ_STREAMING__AR_TOOL_WRITABILITY_HPP_

/// @file ar_tool_writability.hpp
/// @brief Which AR tools may publish, call or send a goal: the ones a person can set without a
/// keyboard.
///
/// An AR page has no keyboard. A topic, a service or an action may be writable from AR only
/// when every field of its message is set by a switch, a slider with plus and minus buttons, a
/// choice, a list picker or a button, or is filled by the plugin (a stamp, a covariance, a
/// placeholder member). The decision is one pure function, @ref write_rule_for; the dialog of
/// the desktop panel, the desktop button, the AR topic chooser, the AR topic switch, a restored
/// configuration and the final gate of the exposure all ask it. A type that the table names
/// follows its row. A type that it does not name follows the field check of its message (a
/// topic), request (a service) or goal (an action): it may write when every field passes, and a
/// topic of such a type starts read-only. Standard library and `qar_ui_model` only.

#include <cstdint>
#include <string>
#include <vector>

#include "qar_rviz_streaming/ar_ros_entity.hpp"

#include "qar_ui_model/type_description.hpp"

namespace qar_rviz_streaming
{

/// @brief How the writable page of a type is set without a keyboard: what the table says of it.
/// The page itself is laid out by the generator and the semantic templates; the tests check that
/// the page of every row has the controls its profile names.
enum class KeyboardFreeProfile : std::uint8_t
{
  None,         ///< no writable page
  Switch,       ///< one bool (std_msgs/Bool, SetBool)
  Button,       ///< nothing to set: the submit button only (Empty, Trigger, GetState)
  Number,       ///< one number: a slider with plus and minus buttons
  Velocity,     ///< Twist family: stop button first, three sliders, frame list when stamped
  Position,     ///< Point / Vector3 family: three sliders, frame list when stamped
  Orientation,  ///< Quaternion family: roll, pitch and yaw sliders, frame list when stamped
  Pose,         ///< Pose family: position and orientation sliders; the covariance is fixed
  Pose2D,       ///< x, y and theta sliders
  Color,        ///< ColorRGBA: four sliders from 0 to 1
  JoyFeedback,  ///< kind chips, an id slider and an intensity slider
  Form          ///< a request or goal that passed the field check: the generic form
};

/// @brief The verdict for one type of one entity kind.
struct WriteRule
{
  /// A writable page may exist: the dialog box is enabled, the desktop button is enabled, the AR
  /// chooser offers `Writable`, a restored writable flag is kept.
  bool may_write = false;
  /// A newly added TOPIC starts writable. For a service or an action it equals `may_write`.
  bool default_on = false;
  KeyboardFreeProfile profile = KeyboardFreeProfile::None;
  /// One line for the dialog, the AR refusal and the log.
  std::string reason;
  /// A type that no table row names, asked without its message, request or goal: the verdict
  /// cannot be made yet. For a service or an action `may_write` is false; for a topic it is true
  /// and `default_on` false (the type is offered, off by default). A caller that must not block on
  /// this asks again with the description; the gate of the exposure always does.
  bool needs_description = false;
};

/// @brief One row of the exact-type table: every writable type, and the never-writable types
/// whose reason is more useful than the default one.
struct KeyboardFreeTypeRow
{
  /// Exact, canonical: `pkg/msg/Name`, `pkg/srv/Name`, `pkg/action/Name`.
  const char * type_name;
  bool may_write;
  bool default_on;
  KeyboardFreeProfile profile;
  const char * reason;
  /// Comma-separated string fields of the request or goal that are sent empty and not shown:
  /// a plain name (`behavior_tree`) or a dotted path (`transition.label`).
  const char * hidden_empty;
  /// A hint for the page: a value list for one number field, written
  /// `path=Label:value,Label:value` (empty = none). The generated page shows it as a choice.
  const char * choices;
  /// A hint for the page: the range of number fields, written `path=min:max:step,path=...`
  /// (empty = none). The generated page uses it instead of the range of the field kind.
  const char * ranges = "";
};

/// @brief The whole table, in the order of its families.
const std::vector<KeyboardFreeTypeRow> & keyboard_free_type_table();

/// @brief The row of a type, whose name is read in its canonical spelling (`pkg/Name` finds
/// `pkg/msg/Name`); nullptr when the table does not name it.
const KeyboardFreeTypeRow * find_keyboard_free_row(const std::string & type_name);

/// @brief The result of the field check of a request or goal.
struct FieldCheck
{
  bool ok = false;
  /// The first blocker, e.g. `name: text needs a keyboard` or `poses: a list needs a keyboard`.
  /// Empty when `ok`.
  std::string blocker;
};

/// @brief Whether every field of @p message can be set without a keyboard.
///
/// A bool and every number passes; a nested message is checked in turn (a `std_msgs/msg/Header`
/// passes: its frame is a list, its stamp is filled by the plugin); a string passes only when it
/// is a frame (`frame_id`, `child_frame_id`, `*_frame_id`) or is named in @p hidden_empty; an
/// array of any kind and any other string fail. A message nested deeper than four levels or
/// with more than 48 fields fails (the generated page would show the rest as a read-only
/// inspector).
FieldCheck check_keyboard_free_fields(
  const qar_ui_model::MessageDescription & message, const std::string & hidden_empty = {});

/// @brief THE rule.
///
/// @param request_or_goal the introspected message (topic), request (service) or goal (action).
/// It decides a type that no table row names and confirms the row of a service or an action
/// against the real fields; null = not introspected yet.
///
/// 1. An empty type is read-only (`the type is unknown`).
/// 2. A table row of the normalised name decides.
/// 3. A topic, a service or an action without a row: the field check of its message, request or
///    goal passes it as a generated form (a topic starts read-only); without a description the
///    verdict is open (`needs_description`).
WriteRule write_rule_for(
  RosEntityKind kind, const std::string & type_name,
  const qar_ui_model::MessageDescription * request_or_goal = nullptr);

/// @brief What the callers that need a single flag ask for: a topic gives `default_on`, a
/// service or an action gives `may_write` (and, while its verdict is open, `its request form` /
/// `its goal form` as a writable default).
struct ArToolWriteDefault
{
  bool writable = false;
  std::string reason;
};
ArToolWriteDefault default_write_for(RosEntityKind kind, const std::string & type_name);

/// @brief The reason a topic type is read-only, chosen by its row or else the default one.
std::string read_only_reason(const std::string & type_name);

}  // namespace qar_rviz_streaming

#endif  // QAR_RVIZ_STREAMING__AR_TOOL_WRITABILITY_HPP_
