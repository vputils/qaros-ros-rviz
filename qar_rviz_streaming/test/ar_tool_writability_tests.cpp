// Copyright 2026 QuaternAR
// SPDX-License-Identifier: MIT
//
// Which AR tools may write: the table of exact types, the reasons, the field check of a request
// or goal, and the cross-check that the writable rows are claimed by the templates the table
// names.

#include "qar_rviz_streaming/ar_tool_writability.hpp"

#include <set>
#include <string>

#include <gtest/gtest.h>

#include "qar_rviz_streaming/ar_semantic_templates.hpp"

namespace
{

using qar_rviz_streaming::ArToolWriteDefault;
using qar_rviz_streaming::check_keyboard_free_fields;
using qar_rviz_streaming::default_write_for;
using qar_rviz_streaming::FieldCheck;
using qar_rviz_streaming::find_keyboard_free_row;
using qar_rviz_streaming::keyboard_free_type_table;
using qar_rviz_streaming::KeyboardFreeProfile;
using qar_rviz_streaming::read_only_reason;
using qar_rviz_streaming::RosEntityKind;
using qar_rviz_streaming::semantic_template_for_type;
using qar_rviz_streaming::WriteRule;
using qar_rviz_streaming::write_rule_for;
using qar_ui_model::FieldDescription;
using qar_ui_model::FieldKind;
using qar_ui_model::MessageDescriptionBuilder;
using qar_ui_model::MessageDescriptionPtr;

WriteRule topic_rule(const std::string & type_name)
{
  return write_rule_for(RosEntityKind::Topic, type_name);
}

ArToolWriteDefault topic(const std::string & type_name)
{
  return default_write_for(RosEntityKind::Topic, type_name);
}

MessageDescriptionPtr header_type()
{
  auto stamp = MessageDescriptionBuilder("builtin_interfaces/msg/Time")
    .field(FieldDescription::primitive("sec", FieldKind::Int32))
    .field(FieldDescription::primitive("nanosec", FieldKind::UInt32))
    .build();
  return MessageDescriptionBuilder("std_msgs/msg/Header")
         .field(FieldDescription::nested("stamp", stamp))
         .field(FieldDescription::primitive("frame_id", FieldKind::String))
         .build();
}

const char * const kWritableMessages[] = {
  "std_msgs/msg/Bool", "std_msgs/msg/Empty", "std_msgs/msg/Byte", "std_msgs/msg/UInt8",
  "std_msgs/msg/Int8", "std_msgs/msg/Int16", "std_msgs/msg/UInt16", "std_msgs/msg/Int32",
  "std_msgs/msg/UInt32", "std_msgs/msg/Int64", "std_msgs/msg/UInt64", "std_msgs/msg/Float32",
  "std_msgs/msg/Float64", "std_msgs/msg/ColorRGBA", "geometry_msgs/msg/Twist",
  "geometry_msgs/msg/TwistStamped", "geometry_msgs/msg/Point", "geometry_msgs/msg/Point32",
  "geometry_msgs/msg/PointStamped", "geometry_msgs/msg/Vector3",
  "geometry_msgs/msg/Vector3Stamped", "geometry_msgs/msg/Quaternion",
  "geometry_msgs/msg/QuaternionStamped", "geometry_msgs/msg/Pose", "geometry_msgs/msg/PoseStamped",
  "geometry_msgs/msg/PoseWithCovariance", "geometry_msgs/msg/PoseWithCovarianceStamped",
  "geometry_msgs/msg/Pose2D", "sensor_msgs/msg/JoyFeedback", "example_interfaces/msg/Bool",
  "example_interfaces/msg/Empty", "example_interfaces/msg/Byte",
  "example_interfaces/msg/UInt8", "example_interfaces/msg/Int8", "example_interfaces/msg/Int16",
  "example_interfaces/msg/UInt16", "example_interfaces/msg/Int32", "example_interfaces/msg/UInt32",
  "example_interfaces/msg/Int64", "example_interfaces/msg/UInt64",
  "example_interfaces/msg/Float32", "example_interfaces/msg/Float64"};

const char * const kWritableServices[] = {
  "std_srvs/srv/Trigger", "std_srvs/srv/SetBool", "example_interfaces/srv/SetBool",
  "std_srvs/srv/Empty", "example_interfaces/srv/Trigger", "example_interfaces/srv/AddTwoInts",
  "lifecycle_msgs/srv/GetState", "lifecycle_msgs/srv/GetAvailableStates",
  "lifecycle_msgs/srv/GetAvailableTransitions", "lifecycle_msgs/srv/ChangeState",
  "turtlesim/srv/TeleportAbsolute", "turtlesim/srv/TeleportRelative", "turtlesim/srv/SetPen",
  "turtlesim/srv/Spawn"};

const char * const kWritableActions[] = {
  "turtlesim/action/RotateAbsolute", "example_interfaces/action/Fibonacci",
  "nav2_msgs/action/NavigateToPose", "nav2_msgs/action/ComputePathToPose"};

}  // namespace

TEST(WriteRule, EveryWritableTypeOfTheDesignMayWrite)
{
  EXPECT_EQ(sizeof(kWritableMessages) / sizeof(kWritableMessages[0]), 42u);
  for (const char * type : kWritableMessages) {
    const WriteRule rule = topic_rule(type);
    EXPECT_TRUE(rule.may_write) << type;
    EXPECT_NE(rule.profile, KeyboardFreeProfile::None) << type;
    EXPECT_FALSE(rule.reason.empty()) << type;
    EXPECT_FALSE(rule.needs_description) << type;
  }
  for (const char * type : kWritableServices) {
    const WriteRule rule = write_rule_for(RosEntityKind::Service, type);
    EXPECT_TRUE(rule.may_write) << type;
    EXPECT_TRUE(rule.default_on) << type;
    EXPECT_NE(rule.profile, KeyboardFreeProfile::None) << type;
  }
  for (const char * type : kWritableActions) {
    const WriteRule rule = write_rule_for(RosEntityKind::Action, type);
    EXPECT_TRUE(rule.may_write) << type;
    EXPECT_TRUE(rule.default_on) << type;
    EXPECT_NE(rule.profile, KeyboardFreeProfile::None) << type;
  }
}

TEST(WriteRule, TheDefaultOnSetIsBoolEmptyTwistAndTwistStamped)
{
  const std::set<std::string> expected = {
    "std_msgs/msg/Bool", "std_msgs/msg/Empty", "geometry_msgs/msg/Twist",
    "geometry_msgs/msg/TwistStamped", "example_interfaces/msg/Bool",
    "example_interfaces/msg/Empty"};
  std::set<std::string> found;
  for (const auto & row : keyboard_free_type_table()) {
    const std::string type = row.type_name;
    if (type.find("/msg/") == std::string::npos) {
      continue;
    }
    if (row.default_on) {
      found.insert(type);
    }
    const WriteRule rule = topic_rule(type);
    EXPECT_EQ(rule.default_on, expected.count(type) == 1) << type;
    EXPECT_FALSE(rule.default_on && !rule.may_write) << type;
  }
  EXPECT_EQ(found, expected);
  // A pose, a number and a colour may write but start read-only.
  for (const char * type :
    {"geometry_msgs/msg/PoseStamped", "geometry_msgs/msg/PoseWithCovarianceStamped",
      "std_msgs/msg/Float64", "std_msgs/msg/ColorRGBA"})
  {
    EXPECT_TRUE(topic_rule(type).may_write) << type;
    EXPECT_FALSE(topic_rule(type).default_on) << type;
  }
}

TEST(WriteRule, TfRosoutMarkersSensorsAndTextNeverWrite)
{
  const struct
  {
    const char * type;
    const char * reason;
  } kNever[] = {
    {"tf2_msgs/msg/TFMessage", "TF data: read-only"},
    {"geometry_msgs/msg/TransformStamped", "TF data: read-only"},
    {"rcl_interfaces/msg/Log", "a log or a status: read-only"},
    {"visualization_msgs/msg/Marker", "display data for RViz: read-only"},
    {"visualization_msgs/msg/MarkerArray", "display data for RViz: read-only"},
    {"sensor_msgs/msg/LaserScan", "a sensor reading: read-only"},
    {"sensor_msgs/msg/Image", "a sensor reading: read-only"},
    {"sensor_msgs/msg/BatteryState", "a sensor reading: read-only"},
    {"sensor_msgs/msg/JointState", "a sensor reading: read-only"},
    {"nav_msgs/msg/Odometry", "an estimate or a map: read-only"},
    {"nav_msgs/msg/OccupancyGrid", "an estimate or a map: read-only"},
    {"std_msgs/msg/String", "text needs a keyboard"},
    {"std_msgs/msg/Char", "text needs a keyboard"},
    {"std_msgs/msg/Float64MultiArray", "a list needs a keyboard"},
    {"rosgraph_msgs/msg/Clock", "the clock: read-only"},
    {"diagnostic_msgs/msg/DiagnosticArray", "a log or a status: read-only"},
    {"geometry_msgs/msg/WrenchStamped", "a force needs the robot's limits: read-only"},
    {"geometry_msgs/msg/TwistWithCovarianceStamped", "an estimate or a map: read-only"},
    // A velocity of three frames has no page with limits and a stop button yet.
    {"geometry_msgs/msg/VelocityStamped",
      "a velocity editor with limits for this type comes later"}};
  for (const auto & never : kNever) {
    const WriteRule rule = topic_rule(never.type);
    EXPECT_FALSE(rule.may_write) << never.type;
    EXPECT_FALSE(rule.default_on) << never.type;
    EXPECT_EQ(rule.profile, KeyboardFreeProfile::None) << never.type;
    EXPECT_EQ(rule.reason, never.reason) << never.type;
    EXPECT_EQ(read_only_reason(never.type), never.reason) << never.type;
    EXPECT_FALSE(topic(never.type).writable) << never.type;
  }
}

TEST(WriteRule, ATopicTypeWithoutARowIsOfferedButNeverStartsWritable)
{
  // Without its message the verdict is open: the type is offered and the gate decides.
  const WriteRule rule = topic_rule("my_robot/msg/LedCommand");
  EXPECT_TRUE(rule.may_write);
  EXPECT_TRUE(rule.needs_description);
  EXPECT_FALSE(rule.default_on);
  EXPECT_EQ(rule.profile, KeyboardFreeProfile::Form);
  EXPECT_FALSE(topic("my_robot/msg/LedCommand").writable);
  // The name has to match: nothing is guessed from a similar spelling, so none of these is the
  // Bool or the Twist of the table (they would start writable).
  for (const char * type :
    {"std_msgs/msg/bool", "my_pkg/msg/Twist", "geometry_msgs/msg/Twist ", "my_pkg/msg/Bool"})
  {
    EXPECT_EQ(find_keyboard_free_row(type), nullptr) << type;
    EXPECT_FALSE(topic_rule(type).default_on) << type;
    EXPECT_EQ(topic_rule(type).profile, KeyboardFreeProfile::Form) << type;
  }
  // The two-part spelling is read as `msg`.
  EXPECT_TRUE(topic_rule("std_msgs/Bool").may_write);
  // An empty type is unknown, for every kind.
  for (const auto kind : {RosEntityKind::Topic, RosEntityKind::Service, RosEntityKind::Action}) {
    const WriteRule none = write_rule_for(kind, "");
    EXPECT_FALSE(none.may_write);
    EXPECT_FALSE(none.reason.empty());
  }
}

TEST(WriteRule, TheTableIsConsistent)
{
  std::set<std::string> seen;
  for (const auto & row : keyboard_free_type_table()) {
    const std::string type = row.type_name;
    EXPECT_TRUE(seen.insert(type).second) << "listed twice: " << type;
    EXPECT_TRUE(
      type.find("/msg/") != std::string::npos || type.find("/srv/") != std::string::npos ||
      type.find("/action/") != std::string::npos) << type;
    EXPECT_FALSE(std::string(row.reason).empty()) << type;
    if (row.may_write) {
      EXPECT_NE(row.profile, KeyboardFreeProfile::None) << type;
      if (type.find("/msg/") == std::string::npos) {
        EXPECT_TRUE(row.default_on) << type;
      }
    } else {
      EXPECT_EQ(row.profile, KeyboardFreeProfile::None) << type;
      EXPECT_FALSE(row.default_on) << type;
      EXPECT_STREQ(row.hidden_empty, "") << type;
    }
    EXPECT_EQ(find_keyboard_free_row(type), &row) << type;
  }
  EXPECT_EQ(find_keyboard_free_row("no_such/msg/Type"), nullptr);
}

TEST(WriteRule, ServicesAndActionsOfTheTableAndTheNeverOnes)
{
  for (const char * type :
    {"turtlesim/srv/Kill", "rcl_interfaces/srv/GetParameters", "rcl_interfaces/srv/SetParameters"})
  {
    const WriteRule rule = write_rule_for(RosEntityKind::Service, type);
    EXPECT_FALSE(rule.may_write) << type;
    EXPECT_FALSE(rule.needs_description) << type;
    EXPECT_EQ(rule.reason, "text needs a keyboard") << type;
  }
  for (const char * type :
    {"nav2_msgs/action/NavigateThroughPoses", "nav2_msgs/action/FollowWaypoints",
      "nav2_msgs/action/FollowPath"})
  {
    const WriteRule rule = write_rule_for(RosEntityKind::Action, type);
    EXPECT_FALSE(rule.may_write) << type;
    EXPECT_EQ(rule.reason, "a list needs a keyboard") << type;
  }
  EXPECT_EQ(
    write_rule_for(RosEntityKind::Service, "std_srvs/srv/SetBool").profile,
    KeyboardFreeProfile::Switch);
  EXPECT_EQ(
    write_rule_for(RosEntityKind::Service, "std_srvs/srv/Empty").profile,
    KeyboardFreeProfile::Button);
}

TEST(WriteRule, TheFieldCheckPassesBoolsNumbersHeadersAndThePlaceholder)
{
  const auto add_two_ints = MessageDescriptionBuilder("example_interfaces/srv/AddTwoInts_Request")
    .field(FieldDescription::primitive("a", FieldKind::Int64))
    .field(FieldDescription::primitive("b", FieldKind::Int64))
    .build();
  EXPECT_TRUE(check_keyboard_free_fields(*add_two_ints).ok);

  const auto placeholder = MessageDescriptionBuilder("std_srvs/srv/Empty_Request")
    .field(FieldDescription::primitive("structure_needs_at_least_one_member", FieldKind::UInt8))
    .build();
  EXPECT_TRUE(check_keyboard_free_fields(*placeholder).ok);

  const auto stamped = MessageDescriptionBuilder("test/msg/Stamped")
    .field(FieldDescription::nested("header", header_type()))
    .field(FieldDescription::primitive("on", FieldKind::Bool))
    .field(FieldDescription::primitive("child_frame_id", FieldKind::String))
    .field(FieldDescription::primitive("tool_frame_id", FieldKind::String))
    .build();
  const FieldCheck check = check_keyboard_free_fields(*stamped);
  EXPECT_TRUE(check.ok) << check.blocker;
  EXPECT_TRUE(check.blocker.empty());
}

TEST(WriteRule, TheFieldCheckFailsAtTheFirstStringOrList)
{
  const auto spawn_like = MessageDescriptionBuilder("test/srv/Spawn_Request")
    .field(FieldDescription::primitive("x", FieldKind::Float32))
    .field(FieldDescription::primitive("name", FieldKind::String))
    .field(FieldDescription::primitive("label", FieldKind::String))
    .build();
  FieldCheck check = check_keyboard_free_fields(*spawn_like);
  EXPECT_FALSE(check.ok);
  EXPECT_EQ(check.blocker, "name: text needs a keyboard");

  const auto list = MessageDescriptionBuilder("test/msg/Many")
    .field(FieldDescription::primitive("on", FieldKind::Bool))
    .field(FieldDescription::primitive("poses", FieldKind::Float64).unbounded_array())
    .build();
  check = check_keyboard_free_fields(*list);
  EXPECT_FALSE(check.ok);
  EXPECT_EQ(check.blocker, "poses: a list needs a keyboard");

  // A fixed array is a list as well, and a text nested in a message is found with its path.
  const auto fixed = MessageDescriptionBuilder("test/msg/Fixed")
    .field(FieldDescription::primitive("matrix", FieldKind::Float64).fixed_array(9))
    .build();
  EXPECT_FALSE(check_keyboard_free_fields(*fixed).ok);

  const auto inner = MessageDescriptionBuilder("test/msg/Inner")
    .field(FieldDescription::primitive("label", FieldKind::String))
    .build();
  const auto outer = MessageDescriptionBuilder("test/msg/Outer")
    .field(FieldDescription::nested("transition", inner))
    .build();
  check = check_keyboard_free_fields(*outer);
  EXPECT_FALSE(check.ok);
  EXPECT_EQ(check.blocker, "transition.label: text needs a keyboard");
}

TEST(WriteRule, HiddenEmptyStringsPassOnlyWhereTheTableNamesThem)
{
  const auto goal = MessageDescriptionBuilder("nav2_msgs/action/NavigateToPose_Goal")
    .field(FieldDescription::primitive("behavior_tree", FieldKind::String))
    .build();
  EXPECT_FALSE(check_keyboard_free_fields(*goal).ok);
  EXPECT_TRUE(check_keyboard_free_fields(*goal, "behavior_tree").ok);
  EXPECT_TRUE(check_keyboard_free_fields(*goal, "planner_id,behavior_tree").ok);
  EXPECT_FALSE(check_keyboard_free_fields(*goal, "planner_id").ok);
  EXPECT_FALSE(check_keyboard_free_fields(*goal, "behavior_tree_extra").ok);

  // A plain name names a field of the top level only: the same name in a nested message needs
  // its dotted path.
  const auto inner = MessageDescriptionBuilder("test/msg/Inner")
    .field(FieldDescription::primitive("behavior_tree", FieldKind::String))
    .build();
  const auto nested = MessageDescriptionBuilder("test/action/Nested_Goal")
    .field(FieldDescription::nested("plan", inner))
    .build();
  EXPECT_FALSE(check_keyboard_free_fields(*nested, "behavior_tree").ok);
  EXPECT_TRUE(check_keyboard_free_fields(*nested, "plan.behavior_tree").ok);

  // The table row confirms its own request against the real fields.
  const WriteRule open = write_rule_for(RosEntityKind::Action, "nav2_msgs/action/NavigateToPose");
  EXPECT_TRUE(open.may_write);
  const WriteRule confirmed =
    write_rule_for(RosEntityKind::Action, "nav2_msgs/action/NavigateToPose", goal.get());
  EXPECT_TRUE(confirmed.may_write);

  // A version of a row type that carries a text the row does not hide is not keyboard-free.
  const auto changed = MessageDescriptionBuilder("nav2_msgs/action/NavigateToPose_Goal")
    .field(FieldDescription::primitive("behavior_tree", FieldKind::String))
    .field(FieldDescription::primitive("comment", FieldKind::String))
    .build();
  const WriteRule denied =
    write_rule_for(RosEntityKind::Action, "nav2_msgs/action/NavigateToPose", changed.get());
  EXPECT_FALSE(denied.may_write);
  EXPECT_NE(denied.reason.find("comment: text needs a keyboard"), std::string::npos)
    << denied.reason;

  // A dotted path names a field of a nested message.
  const auto transition = MessageDescriptionBuilder("lifecycle_msgs/msg/Transition")
    .field(FieldDescription::primitive("id", FieldKind::UInt8))
    .field(FieldDescription::primitive("label", FieldKind::String))
    .build();
  const auto change_state = MessageDescriptionBuilder("lifecycle_msgs/srv/ChangeState_Request")
    .field(FieldDescription::nested("transition", transition))
    .build();
  EXPECT_TRUE(
    write_rule_for(RosEntityKind::Service, "lifecycle_msgs/srv/ChangeState", change_state.get())
    .may_write);
}

TEST(WriteRule, AServiceOrActionWithoutARowFollowsTheFieldCheck)
{
  const auto request = MessageDescriptionBuilder("my_robot/srv/Dim_Request")
    .field(FieldDescription::primitive("level", FieldKind::UInt8))
    .field(FieldDescription::primitive("on", FieldKind::Bool))
    .build();
  WriteRule rule = write_rule_for(RosEntityKind::Service, "my_robot/srv/Dim", request.get());
  EXPECT_TRUE(rule.may_write);
  EXPECT_TRUE(rule.default_on);
  EXPECT_EQ(rule.profile, KeyboardFreeProfile::Form);
  EXPECT_EQ(rule.reason, "its request form");
  rule = write_rule_for(RosEntityKind::Action, "my_robot/action/Dim", request.get());
  EXPECT_TRUE(rule.may_write);
  EXPECT_EQ(rule.reason, "its goal form");

  const auto text = MessageDescriptionBuilder("my_robot/srv/Say_Request")
    .field(FieldDescription::primitive("words", FieldKind::String))
    .build();
  rule = write_rule_for(RosEntityKind::Service, "my_robot/srv/Say", text.get());
  EXPECT_FALSE(rule.may_write);
  EXPECT_FALSE(rule.needs_description);
  EXPECT_EQ(rule.reason, "call it from the desktop: words: text needs a keyboard");

  // A topic without a row follows the field check of its message too.
  rule = write_rule_for(RosEntityKind::Topic, "my_robot/msg/Dim", request.get());
  EXPECT_TRUE(rule.may_write);
  EXPECT_FALSE(rule.needs_description);
  EXPECT_FALSE(rule.default_on) << "a custom topic starts read-only";
  EXPECT_EQ(rule.profile, KeyboardFreeProfile::Form);
  EXPECT_EQ(rule.reason, "its form");
  rule = write_rule_for(RosEntityKind::Topic, "my_robot/msg/Say", text.get());
  EXPECT_FALSE(rule.may_write);
  EXPECT_FALSE(rule.needs_description);
  EXPECT_EQ(rule.reason, "not a keyboard-free command type: words: text needs a keyboard");
  const auto list = MessageDescriptionBuilder("my_robot/msg/Scan")
    .field(FieldDescription::primitive("ranges", FieldKind::Float32).unbounded_array())
    .build();
  rule = write_rule_for(RosEntityKind::Topic, "my_robot/msg/Scan", list.get());
  EXPECT_FALSE(rule.may_write);
  EXPECT_EQ(rule.reason, "not a keyboard-free command type: ranges: a list needs a keyboard");
  // A table row decides before any description: a denied type is never offered, whatever its
  // fields say.
  EXPECT_FALSE(
    write_rule_for(RosEntityKind::Topic, "geometry_msgs/msg/VelocityStamped", request.get())
    .may_write);
  EXPECT_FALSE(
    write_rule_for(RosEntityKind::Topic, "sensor_msgs/msg/Temperature", request.get()).may_write);
}

TEST(WriteRule, ATopicWithoutARowIsOfferedOffByDefaultAndTheDialogAsksWithoutItsMessage)
{
  // The callers that do not hold the message (the dialog, the chooser, a restored flag) get an
  // offer that starts off; the gate with the message refuses a type that fails the check.
  const ArToolWriteDefault open = topic("my_robot/msg/Dim");
  EXPECT_FALSE(open.writable);
  EXPECT_EQ(open.reason, "its form");
  EXPECT_EQ(read_only_reason("my_robot/msg/Dim"), "its form");
  // A table row that denies keeps its own reason.
  EXPECT_EQ(read_only_reason("geometry_msgs/msg/VelocityStamped"),
    "a velocity editor with limits for this type comes later");
}

TEST(WriteRule, AServiceWithoutADescriptionIsNotCallableYet)
{
  const WriteRule rule = write_rule_for(RosEntityKind::Service, "my_robot/srv/Dim");
  EXPECT_FALSE(rule.may_write);
  EXPECT_TRUE(rule.needs_description);
  EXPECT_EQ(rule.reason, "the request is not known yet");
  const WriteRule goal = write_rule_for(RosEntityKind::Action, "my_robot/action/Dim");
  EXPECT_FALSE(goal.may_write);
  EXPECT_TRUE(goal.needs_description);
  // A row needs no description.
  EXPECT_FALSE(write_rule_for(RosEntityKind::Service, "std_srvs/srv/Trigger").needs_description);
}

TEST(WriteRule, DefaultWriteForKeepsItsMeaning)
{
  // Topics: the flag is the default of the box.
  ArToolWriteDefault bool_row = topic("std_msgs/msg/Bool");
  EXPECT_TRUE(bool_row.writable);
  EXPECT_EQ(bool_row.reason, "one switch");
  for (const char * type : {"geometry_msgs/msg/Twist", "geometry_msgs/msg/TwistStamped"}) {
    EXPECT_TRUE(topic(type).writable) << type;
    EXPECT_EQ(topic(type).reason, "sliders and a stop button") << type;
  }
  EXPECT_TRUE(topic("std_msgs/msg/Empty").writable);
  EXPECT_EQ(topic("std_msgs/msg/Empty").reason, "a button only");
  // May write, but starts read-only.
  EXPECT_FALSE(topic("geometry_msgs/msg/PoseStamped").writable);
  EXPECT_FALSE(topic("std_msgs/msg/String").writable);
  EXPECT_EQ(topic("std_msgs/msg/String").reason, "text needs a keyboard");
  EXPECT_FALSE(topic("").writable);

  // Services and actions: the flag is "may write"; an open verdict reads as the form.
  ArToolWriteDefault service = default_write_for(RosEntityKind::Service, "std_srvs/srv/Trigger");
  EXPECT_TRUE(service.writable);
  EXPECT_EQ(service.reason, "a button only");
  service = default_write_for(RosEntityKind::Service, "my_robot/srv/Dim");
  EXPECT_TRUE(service.writable);
  EXPECT_EQ(service.reason, "its request form");
  const ArToolWriteDefault action =
    default_write_for(RosEntityKind::Action, "my_robot/action/Dim");
  EXPECT_TRUE(action.writable);
  EXPECT_EQ(action.reason, "its goal form");
  EXPECT_FALSE(default_write_for(RosEntityKind::Service, "turtlesim/srv/Kill").writable);
  EXPECT_FALSE(default_write_for(RosEntityKind::Action, "nav2_msgs/action/FollowPath").writable);
}

TEST(WriteRule, EveryWritableTopicOfTheTemplatesIsClaimedByItsTemplate)
{
  // Bool is a switch of the scalar-status template, the Twists are sliders and a stop button
  // of the velocity-command template, the poses are sliders of the pose template.
  EXPECT_EQ(semantic_template_for_type("std_msgs/msg/Bool"), "scalar-status");
  EXPECT_EQ(semantic_template_for_type("geometry_msgs/msg/Twist"), "velocity-command");
  EXPECT_EQ(semantic_template_for_type("geometry_msgs/msg/TwistStamped"), "velocity-command");
  EXPECT_EQ(semantic_template_for_type("geometry_msgs/msg/PoseStamped"), "pose");
  // The covariance twists share the velocity template but never write.
  EXPECT_EQ(semantic_template_for_type("geometry_msgs/msg/TwistWithCovariance"),
    "velocity-command");
  EXPECT_FALSE(topic_rule("geometry_msgs/msg/TwistWithCovariance").may_write);
}
