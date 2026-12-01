// Copyright 2026 QuaternAR
// SPDX-License-Identifier: MIT

#include "qar_rviz_streaming/ar_tool_writability.hpp"

#include <initializer_list>
#include <map>
#include <string_view>

#include "qar_rviz_streaming/ar_panel_generator.hpp"

namespace qar_rviz_streaming
{
namespace
{

using Profile = KeyboardFreeProfile;

constexpr const char * kReasonUnknown = "the type is unknown";
constexpr const char * kReasonDefault = "not a keyboard-free command type";
constexpr const char * kReasonText = "text needs a keyboard";
constexpr const char * kReasonList = "a list needs a keyboard";
constexpr const char * kReasonSensor = "a sensor reading: read-only";
constexpr const char * kReasonEstimate = "an estimate or a map: read-only";
constexpr const char * kReasonTf = "TF data: read-only";
constexpr const char * kReasonStatus = "a log or a status: read-only";
constexpr const char * kReasonDisplay = "display data for RViz: read-only";
constexpr const char * kReasonClock = "the clock: read-only";
constexpr const char * kReasonForce = "a force needs the robot's limits: read-only";
constexpr const char * kReasonModel = "a model parameter: read-only";
constexpr const char * kReasonGeometry = "geometry data: read-only";
constexpr const char * kReasonVelocity =
  "a velocity editor with limits for this type comes later";
constexpr const char * kReasonMessageForm = "its form";
constexpr const char * kReasonRequestForm = "its request form";
constexpr const char * kReasonGoalForm = "its goal form";

constexpr std::size_t kMaxDepth = 4;
constexpr std::size_t kMaxFields = 48;

/// A writable row: @p default_on only for the topics that start writable.
void add_writable(
  std::vector<KeyboardFreeTypeRow> & rows, std::initializer_list<const char *> names,
  bool default_on, Profile profile, const char * reason, const char * hidden_empty = "",
  const char * choices = "", const char * ranges = "")
{
  for (const char * name : names) {
    rows.push_back({name, true, default_on, profile, reason, hidden_empty, choices, ranges});
  }
}

/// A never-writable row with the reason of its family.
void add_never(
  std::vector<KeyboardFreeTypeRow> & rows, const char * reason,
  std::initializer_list<const char *> names)
{
  for (const char * name : names) {
    rows.push_back({name, false, false, Profile::None, reason, "", "", ""});
  }
}

std::vector<KeyboardFreeTypeRow> make_table()
{
  std::vector<KeyboardFreeTypeRow> rows;
  rows.reserve(256);

  // --- Topics that may write -----------------------------------------------------------------
  add_writable(rows, {"std_msgs/msg/Bool", "example_interfaces/msg/Bool"}, true, Profile::Switch,
    "one switch");
  add_writable(rows, {"std_msgs/msg/Empty", "example_interfaces/msg/Empty"}, true, Profile::Button,
    "a button only");
  add_writable(rows, {"geometry_msgs/msg/Twist", "geometry_msgs/msg/TwistStamped"}, true,
    Profile::Velocity, "sliders and a stop button");
  add_writable(rows,
    {"std_msgs/msg/Byte", "std_msgs/msg/UInt8", "std_msgs/msg/Int8", "std_msgs/msg/Int16",
      "std_msgs/msg/UInt16", "std_msgs/msg/Int32", "std_msgs/msg/UInt32", "std_msgs/msg/Int64",
      "std_msgs/msg/UInt64", "std_msgs/msg/Float32", "std_msgs/msg/Float64",
      "example_interfaces/msg/Byte", "example_interfaces/msg/UInt8", "example_interfaces/msg/Int8",
      "example_interfaces/msg/Int16", "example_interfaces/msg/UInt16",
      "example_interfaces/msg/Int32", "example_interfaces/msg/UInt32",
      "example_interfaces/msg/Int64", "example_interfaces/msg/UInt64",
      "example_interfaces/msg/Float32", "example_interfaces/msg/Float64"},
    false, Profile::Number, "a slider");
  add_writable(rows, {"std_msgs/msg/ColorRGBA"}, false, Profile::Color, "colour sliders");
  add_writable(rows, {"geometry_msgs/msg/Point", "geometry_msgs/msg/Point32",
      "geometry_msgs/msg/Vector3"},
    false, Profile::Position, "sliders");
  add_writable(rows, {"geometry_msgs/msg/PointStamped", "geometry_msgs/msg/Vector3Stamped"},
    false, Profile::Position, "sliders and a frame list");
  add_writable(rows, {"geometry_msgs/msg/Quaternion"}, false, Profile::Orientation,
    "angle sliders");
  add_writable(rows, {"geometry_msgs/msg/QuaternionStamped"}, false, Profile::Orientation,
    "sliders and a frame list");
  add_writable(rows, {"geometry_msgs/msg/Pose", "geometry_msgs/msg/PoseWithCovariance"}, false,
    Profile::Pose, "position and angle sliders");
  // `PoseWithCovarianceStamped` is `/initialpose` and also `/amcl_pose`: it starts read-only
  // like every other pose.
  add_writable(rows,
    {"geometry_msgs/msg/PoseStamped", "geometry_msgs/msg/PoseWithCovarianceStamped"},
    false, Profile::Pose, "sliders and a frame list");
  add_writable(rows, {"geometry_msgs/msg/Pose2D"}, false, Profile::Pose2D, "sliders");
  // The three kinds of feedback are chips; the intensity is a fraction of one.
  add_writable(rows, {"sensor_msgs/msg/JoyFeedback"}, false, Profile::JoyFeedback,
    "chips and sliders", "", "type=LED:0,Rumble:1,Buzzer:2", "id=0:15:1,intensity=0:1:0.05");

  // --- Topics that never write ---------------------------------------------------------------
  add_never(rows, kReasonVelocity, {"geometry_msgs/msg/VelocityStamped"});
  add_never(rows, kReasonText,
    {"std_msgs/msg/Char", "std_msgs/msg/String", "example_interfaces/msg/Char",
      "example_interfaces/msg/String", "example_interfaces/msg/WString"});
  add_never(rows, kReasonList,
    {"std_msgs/msg/MultiArrayDimension", "std_msgs/msg/MultiArrayLayout",
      "std_msgs/msg/ByteMultiArray", "std_msgs/msg/Int8MultiArray", "std_msgs/msg/Int16MultiArray",
      "std_msgs/msg/Int32MultiArray", "std_msgs/msg/Int64MultiArray",
      "std_msgs/msg/UInt8MultiArray", "std_msgs/msg/UInt16MultiArray",
      "std_msgs/msg/UInt32MultiArray", "std_msgs/msg/UInt64MultiArray",
      "std_msgs/msg/Float32MultiArray", "std_msgs/msg/Float64MultiArray",
      "example_interfaces/msg/MultiArrayDimension", "example_interfaces/msg/MultiArrayLayout",
      "example_interfaces/msg/ByteMultiArray", "example_interfaces/msg/Int8MultiArray",
      "example_interfaces/msg/Int16MultiArray", "example_interfaces/msg/Int32MultiArray",
      "example_interfaces/msg/Int64MultiArray", "example_interfaces/msg/UInt8MultiArray",
      "example_interfaces/msg/UInt16MultiArray", "example_interfaces/msg/UInt32MultiArray",
      "example_interfaces/msg/UInt64MultiArray", "example_interfaces/msg/Float32MultiArray",
      "example_interfaces/msg/Float64MultiArray", "geometry_msgs/msg/PoseArray",
      "geometry_msgs/msg/Polygon", "geometry_msgs/msg/PolygonStamped",
      "geometry_msgs/msg/PolygonInstance", "geometry_msgs/msg/PolygonInstanceStamped",
      "sensor_msgs/msg/Joy", "sensor_msgs/msg/JoyFeedbackArray", "nav_msgs/msg/Path",
      "nav_msgs/msg/Goals", "trajectory_msgs/msg/JointTrajectory",
      "trajectory_msgs/msg/JointTrajectoryPoint", "trajectory_msgs/msg/MultiDOFJointTrajectory",
      "trajectory_msgs/msg/MultiDOFJointTrajectoryPoint"});
  add_never(rows, kReasonEstimate,
    {"geometry_msgs/msg/TwistWithCovariance", "geometry_msgs/msg/TwistWithCovarianceStamped",
      "geometry_msgs/msg/Accel", "geometry_msgs/msg/AccelStamped",
      "geometry_msgs/msg/AccelWithCovariance", "geometry_msgs/msg/AccelWithCovarianceStamped",
      "nav_msgs/msg/GridCells", "nav_msgs/msg/MapMetaData", "nav_msgs/msg/OccupancyGrid",
      "nav_msgs/msg/Odometry"});
  add_never(rows, kReasonForce, {"geometry_msgs/msg/Wrench", "geometry_msgs/msg/WrenchStamped"});
  add_never(rows, kReasonModel, {"geometry_msgs/msg/Inertia", "geometry_msgs/msg/InertiaStamped"});
  add_never(rows, kReasonTf,
    {"geometry_msgs/msg/Transform", "geometry_msgs/msg/TransformStamped",
      "tf2_msgs/msg/TFMessage"});
  add_never(rows, kReasonSensor,
    {"sensor_msgs/msg/BatteryState", "sensor_msgs/msg/CameraInfo", "sensor_msgs/msg/ChannelFloat32",
      "sensor_msgs/msg/CompressedImage", "sensor_msgs/msg/FluidPressure",
      "sensor_msgs/msg/Illuminance", "sensor_msgs/msg/Image", "sensor_msgs/msg/Imu",
      "sensor_msgs/msg/JointState", "sensor_msgs/msg/LaserEcho", "sensor_msgs/msg/LaserScan",
      "sensor_msgs/msg/MagneticField", "sensor_msgs/msg/MultiDOFJointState",
      "sensor_msgs/msg/MultiEchoLaserScan", "sensor_msgs/msg/NavSatFix",
      "sensor_msgs/msg/NavSatStatus", "sensor_msgs/msg/PointCloud",
      "sensor_msgs/msg/PointCloud2", "sensor_msgs/msg/PointField", "sensor_msgs/msg/Range",
      "sensor_msgs/msg/RegionOfInterest", "sensor_msgs/msg/RelativeHumidity",
      "sensor_msgs/msg/Temperature", "sensor_msgs/msg/TimeReference"});
  add_never(rows, kReasonDisplay,
    {"visualization_msgs/msg/ImageMarker", "visualization_msgs/msg/InteractiveMarker",
      "visualization_msgs/msg/InteractiveMarkerControl",
      "visualization_msgs/msg/InteractiveMarkerFeedback",
      "visualization_msgs/msg/InteractiveMarkerInit",
      "visualization_msgs/msg/InteractiveMarkerPose",
      "visualization_msgs/msg/InteractiveMarkerUpdate", "visualization_msgs/msg/Marker",
      "visualization_msgs/msg/MarkerArray", "visualization_msgs/msg/MenuEntry",
      "visualization_msgs/msg/MeshFile", "visualization_msgs/msg/UVCoordinate"});
  add_never(rows, kReasonStatus,
    {"tf2_msgs/msg/TF2Error", "rcl_interfaces/msg/Log", "rcl_interfaces/msg/ParameterEvent",
      "rcl_interfaces/msg/Parameter", "rcl_interfaces/msg/ParameterValue",
      "rcl_interfaces/msg/ParameterType", "rcl_interfaces/msg/ParameterDescriptor",
      "rcl_interfaces/msg/ParameterEventDescriptors", "rcl_interfaces/msg/FloatingPointRange",
      "rcl_interfaces/msg/IntegerRange", "rcl_interfaces/msg/ListParametersResult",
      "rcl_interfaces/msg/SetParametersResult", "diagnostic_msgs/msg/DiagnosticArray",
      "diagnostic_msgs/msg/DiagnosticStatus", "diagnostic_msgs/msg/KeyValue",
      "action_msgs/msg/GoalInfo", "action_msgs/msg/GoalStatus", "action_msgs/msg/GoalStatusArray",
      "actionlib_msgs/msg/GoalID", "actionlib_msgs/msg/GoalStatus",
      "actionlib_msgs/msg/GoalStatusArray", "lifecycle_msgs/msg/State",
      "lifecycle_msgs/msg/Transition", "lifecycle_msgs/msg/TransitionDescription",
      "lifecycle_msgs/msg/TransitionEvent", "turtlesim/msg/Pose", "turtlesim/msg/Color"});
  add_never(rows, kReasonClock, {"rosgraph_msgs/msg/Clock"});
  add_never(rows, kReasonGeometry,
    {"shape_msgs/msg/Mesh", "shape_msgs/msg/MeshTriangle", "shape_msgs/msg/Plane",
      "shape_msgs/msg/SolidPrimitive"});

  // --- Services and actions that may call ----------------------------------------------------
  add_writable(rows,
    {"std_srvs/srv/Trigger", "std_srvs/srv/Empty", "example_interfaces/srv/Trigger",
      "lifecycle_msgs/srv/GetState", "lifecycle_msgs/srv/GetAvailableStates",
      "lifecycle_msgs/srv/GetAvailableTransitions"},
    true, Profile::Button, "a button only");
  add_writable(rows, {"std_srvs/srv/SetBool", "example_interfaces/srv/SetBool"}, true,
    Profile::Switch, "one switch");
  add_writable(rows,
    {"example_interfaces/srv/AddTwoInts", "turtlesim/srv/TeleportAbsolute",
      "turtlesim/srv/TeleportRelative", "turtlesim/srv/SetPen"},
    true, Profile::Form, kReasonRequestForm);
  // The name of a new turtle may stay empty: turtlesim then names it.
  add_writable(rows, {"turtlesim/srv/Spawn"}, true, Profile::Form, kReasonRequestForm, "name");
  // The transition label is not needed: the id selects the transition. The hint turns the id
  // into a choice on the page.
  add_writable(rows, {"lifecycle_msgs/srv/ChangeState"}, true, Profile::Form, kReasonRequestForm,
    "transition.label",
    "transition.id=Configure:1,Clean up:2,Activate:3,Deactivate:4,Shut down:5");
  add_writable(rows, {"turtlesim/action/RotateAbsolute", "example_interfaces/action/Fibonacci"},
    true, Profile::Form, kReasonGoalForm);
  // The behaviour tree and the planner may stay empty: the navigation server takes its default.
  add_writable(rows, {"nav2_msgs/action/NavigateToPose"}, true, Profile::Pose, kReasonGoalForm,
    "behavior_tree");
  add_writable(rows, {"nav2_msgs/action/ComputePathToPose"}, true, Profile::Pose, kReasonGoalForm,
    "planner_id");

  // --- Services and actions that never call --------------------------------------------------
  add_never(rows, kReasonText,
    {"turtlesim/srv/Kill", "rcl_interfaces/srv/DescribeParameters",
      "rcl_interfaces/srv/GetParameterTypes", "rcl_interfaces/srv/GetParameters",
      "rcl_interfaces/srv/ListParameters", "rcl_interfaces/srv/SetParameters",
      "rcl_interfaces/srv/SetParametersAtomically"});
  add_never(rows, kReasonList,
    {"nav2_msgs/action/NavigateThroughPoses", "nav2_msgs/action/FollowWaypoints",
      "nav2_msgs/action/FollowPath"});
  return rows;
}

/// True when @p list (comma separated) names the field by its dotted path, as `transition.label`.
/// A field of the top level is its own path, so `name` names only the top-level `name`.
bool names_field(const std::string & list, const std::string & path)
{
  std::size_t begin = 0;
  while (begin <= list.size()) {
    std::size_t end = list.find(',', begin);
    if (end == std::string::npos) {
      end = list.size();
    }
    const std::string item = list.substr(begin, end - begin);
    if (!item.empty() && item == path) {
      return true;
    }
    begin = end + 1;
  }
  return false;
}

/// The walk of @ref check_keyboard_free_fields; @p blocker is set at the first failure.
bool fields_are_keyboard_free(
  const qar_ui_model::MessageDescription & message, const std::string & prefix,
  const std::string & hidden_empty, std::size_t depth, std::size_t & count, std::string & blocker)
{
  for (const qar_ui_model::FieldDescription & field : message.fields) {
    const std::string path = prefix.empty() ? field.name : prefix + "." + field.name;
    if (++count > kMaxFields) {
      blocker = path + ": too many fields";
      return false;
    }
    if (field.is_array()) {
      blocker = path + ": " + kReasonList;
      return false;
    }
    if (field.is_message()) {
      if (!field.message) {
        blocker = path + ": its type is not known";
        return false;
      }
      if (depth + 1 > kMaxDepth) {
        blocker = path + ": nested too deeply";
        return false;
      }
      if (!fields_are_keyboard_free(
          *field.message, path, hidden_empty, depth + 1, count, blocker))
      {
        return false;
      }
      continue;
    }
    if (qar_ui_model::is_string(field.kind)) {
      if (!is_frame_field_name(field.name) && !names_field(hidden_empty, path)) {
        blocker = path + ": " + kReasonText;
        return false;
      }
    }
  }
  return true;
}

WriteRule rule_from_row(const KeyboardFreeTypeRow & row)
{
  WriteRule rule;
  rule.may_write = row.may_write;
  rule.default_on = row.may_write && row.default_on;
  rule.profile = row.may_write ? row.profile : Profile::None;
  rule.reason = row.reason;
  return rule;
}

}  // namespace

const std::vector<KeyboardFreeTypeRow> & keyboard_free_type_table()
{
  static const std::vector<KeyboardFreeTypeRow> kTable = make_table();
  return kTable;
}

const KeyboardFreeTypeRow * find_keyboard_free_row(const std::string & type_name)
{
  static const std::map<std::string, const KeyboardFreeTypeRow *> kIndex = [] {
      std::map<std::string, const KeyboardFreeTypeRow *> index;
      for (const KeyboardFreeTypeRow & row : keyboard_free_type_table()) {
        index.emplace(row.type_name, &row);
      }
      return index;
    }();
  const auto found = kIndex.find(qar_ui_model::normalize_type_name(type_name));
  return found == kIndex.end() ? nullptr : found->second;
}

FieldCheck check_keyboard_free_fields(
  const qar_ui_model::MessageDescription & message, const std::string & hidden_empty)
{
  FieldCheck check;
  std::size_t count = 0;
  check.ok = fields_are_keyboard_free(message, std::string(), hidden_empty, 0, count,
      check.blocker);
  if (check.ok) {
    check.blocker.clear();
  }
  return check;
}

WriteRule write_rule_for(
  RosEntityKind kind, const std::string & type_name,
  const qar_ui_model::MessageDescription * request_or_goal)
{
  WriteRule rule;
  if (type_name.empty()) {
    rule.reason = kReasonUnknown;
    return rule;
  }
  const KeyboardFreeTypeRow * row = find_keyboard_free_row(type_name);
  const bool is_topic = kind == RosEntityKind::Topic;
  if (row != nullptr) {
    rule = rule_from_row(*row);
    if (!is_topic && rule.may_write && request_or_goal != nullptr) {
      // The row is confirmed against the real fields: a version of the type that carries a
      // text or a list the row does not know is not keyboard-free.
      const FieldCheck check = check_keyboard_free_fields(*request_or_goal, row->hidden_empty);
      if (!check.ok) {
        rule = WriteRule{};
        rule.reason = "call it from the desktop: " + check.blocker;
      }
    }
    if (!is_topic) {
      rule.default_on = rule.may_write;
    }
    return rule;
  }
  if (is_topic) {
    // A topic type that the table does not name (a custom one): offered when every field of its
    // message can be set without a keyboard, and always off by default, because nothing says
    // that it is a command and not a reading. Without the message the type is offered and the
    // gate of the exposure decides.
    if (request_or_goal == nullptr) {
      rule.may_write = true;
      rule.profile = Profile::Form;
      rule.reason = kReasonMessageForm;
      rule.needs_description = true;
      return rule;
    }
    const FieldCheck check = check_keyboard_free_fields(*request_or_goal);
    if (!check.ok) {
      rule.reason = std::string(kReasonDefault) + ": " + check.blocker;
      return rule;
    }
    rule.may_write = true;
    rule.profile = Profile::Form;
    rule.reason = kReasonMessageForm;
    return rule;
  }
  if (request_or_goal == nullptr) {
    rule.reason = "the request is not known yet";
    rule.needs_description = true;
    return rule;
  }
  const FieldCheck check = check_keyboard_free_fields(*request_or_goal);
  if (!check.ok) {
    rule.reason = "call it from the desktop: " + check.blocker;
    return rule;
  }
  rule.may_write = true;
  rule.default_on = true;
  rule.profile = Profile::Form;
  rule.reason = kind == RosEntityKind::Service ? kReasonRequestForm : kReasonGoalForm;
  return rule;
}

ArToolWriteDefault default_write_for(RosEntityKind kind, const std::string & type_name)
{
  const WriteRule rule = write_rule_for(kind, type_name);
  ArToolWriteDefault result;
  if (kind == RosEntityKind::Topic) {
    result.writable = rule.default_on;
    result.reason = rule.reason;
    return result;
  }
  if (rule.needs_description) {
    // Not known before the request or goal is introspected: callable, as before the rule.
    result.writable = true;
    result.reason = kind == RosEntityKind::Service ? kReasonRequestForm : kReasonGoalForm;
    return result;
  }
  result.writable = rule.may_write;
  result.reason = rule.reason;
  return result;
}

std::string read_only_reason(const std::string & type_name)
{
  return write_rule_for(RosEntityKind::Topic, type_name).reason;
}

}  // namespace qar_rviz_streaming
