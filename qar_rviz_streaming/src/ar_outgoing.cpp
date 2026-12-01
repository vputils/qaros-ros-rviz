// Copyright 2026 QuaternAR
// SPDX-License-Identifier: MIT

#include "qar_rviz_streaming/ar_outgoing.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <set>
#include <utility>

namespace qar_rviz_streaming
{
namespace
{

using qar_ui_model::FieldDescription;
using qar_ui_model::MessageDescription;
using qar_ui_model::UiValue;

constexpr int kMaxDepth = 4;
constexpr std::size_t kCovarianceSize = 36;
constexpr double kPositionVariance = 0.25;
constexpr double kYawVariance = 0.06853891945200942;

bool is_type(const FieldDescription & field, const char * name)
{
  return qar_ui_model::normalize_type_name(field.type_name) == name;
}

std::string join(const std::string & prefix, const std::string & name)
{
  return prefix.empty() ? name : prefix + "." + name;
}

void stamp_header(
  UiValue & header, const std::string & path, const OutgoingFacts & facts,
  std::vector<std::string> & changes)
{
  UiValue stamp = UiValue::object();
  stamp.set("sec", UiValue(static_cast<std::int64_t>(facts.stamp_sec)));
  stamp.set("nanosec", UiValue(static_cast<std::int64_t>(facts.stamp_nanosec)));
  header.set("stamp", std::move(stamp));
  std::string change = path + ": stamp";
  const UiValue * frame = header.find("frame_id");
  if ((frame == nullptr || (frame->is_string() && frame->as_string().empty())) &&
    !facts.default_frame.empty())
  {
    header.set("frame_id", UiValue(facts.default_frame));
    change += ", frame '" + facts.default_frame + "'";
  }
  changes.push_back(std::move(change));
}

void fill_covariance(
  UiValue & message, const std::string & path, std::vector<std::string> & changes)
{
  UiValue * covariance = message.find("covariance");
  if (covariance == nullptr || !covariance->is_array() || covariance->size() != kCovarianceSize) {
    return;
  }
  for (std::size_t i = 0; i < kCovarianceSize; ++i) {
    const UiValue * element = covariance->at(i);
    if (element == nullptr || !element->is_number() || element->as_double() != 0.0) {
      return;  // a covariance somebody set stays
    }
  }
  *covariance->at(0) = UiValue(kPositionVariance);
  *covariance->at(7) = UiValue(kPositionVariance);
  *covariance->at(35) = UiValue(kYawVariance);
  changes.push_back(join(path, "covariance") + ": diagonal of the pose estimate");
}

void fill_orientation(
  UiValue & quaternion, const std::string & path, std::vector<std::string> & changes)
{
  for (const char * name : {"x", "y", "z", "w"}) {
    const UiValue * component = quaternion.find(name);
    if (component == nullptr || !component->is_number() || component->as_double() != 0.0) {
      return;
    }
  }
  quaternion.set("w", UiValue(1.0));
  changes.push_back(path + ": identity orientation");
}

void visit(
  UiValue & value, const MessageDescription & message, int depth, const std::string & path,
  const OutgoingFacts & facts, std::vector<std::string> & changes)
{
  if (!value.is_object() || depth > kMaxDepth) {
    return;
  }
  const std::string type = qar_ui_model::normalize_type_name(message.type_name);
  if (type == "geometry_msgs/msg/PoseWithCovariance") {
    fill_covariance(value, path, changes);
  } else if (type == "geometry_msgs/msg/Quaternion") {
    // A draft that nobody touched holds (0, 0, 0, 0): the message itself is the orientation.
    fill_orientation(value, path.empty() ? std::string("orientation") : path, changes);
  }
  for (const FieldDescription & field : message.fields) {
    if (!field.is_message() || field.is_array() || !field.message) {
      continue;
    }
    UiValue * child = value.find(field.name);
    if (child == nullptr || !child->is_object()) {
      continue;
    }
    const std::string child_path = join(path, field.name);
    if (is_type(field, "std_msgs/msg/Header")) {
      stamp_header(*child, child_path, facts, changes);
    } else if (is_type(field, "geometry_msgs/msg/Quaternion")) {
      fill_orientation(*child, child_path, changes);
    } else {
      visit(*child, *field.message, depth + 1, child_path, facts, changes);
    }
  }
}

}  // namespace

std::vector<std::string> prepare_outgoing(
  UiValue & payload, const MessageDescription & message, const OutgoingFacts & facts)
{
  std::vector<std::string> changes;
  visit(payload, message, 0, std::string(), facts, changes);
  return changes;
}

bool is_zero_command(const UiValue & payload)
{
  if (payload.is_number()) {
    return payload.as_double() == 0.0;
  }
  if (payload.is_array()) {
    for (const UiValue & element : payload.elements()) {
      if (!is_zero_command(element)) {
        return false;
      }
    }
    return true;
  }
  if (payload.is_object()) {
    for (const qar_ui_model::UiObjectEntry & entry : payload.entries()) {
      if (entry.key != "header" && !is_zero_command(entry.value)) {
        return false;
      }
    }
  }
  return true;
}

namespace
{

const UiValue * twist_of(const UiValue & payload, const std::string & prefix)
{
  return prefix.empty() ? &payload : payload.find(prefix);
}

double axis_of(const UiValue * twist, const char * group, const char * axis)
{
  const UiValue * vector = twist != nullptr ? twist->find(group) : nullptr;
  const UiValue * value = vector != nullptr ? vector->find(axis) : nullptr;
  return value != nullptr && value->is_number() ? value->as_double() : 0.0;
}

std::string number_text(double value, const char * unit)
{
  char text[48];
  if (std::fabs(value) < 0.005) {
    value = 0.0;  // never "-0.00"
  }
  std::snprintf(text, sizeof(text), "%.2f %s", value, unit);
  return text;
}

}  // namespace

std::string velocity_summary(const UiValue & payload, const std::string & prefix)
{
  if (is_zero_command(payload)) {
    return "zero";
  }
  const UiValue * twist = twist_of(payload, prefix);
  std::string text = "forward " + number_text(axis_of(twist, "linear", "x"), "m/s") +
    ", strafe " + number_text(axis_of(twist, "linear", "y"), "m/s") +
    ", turn " + number_text(axis_of(twist, "angular", "z"), "rad/s");
  if (axis_of(twist, "linear", "z") != 0.0 || axis_of(twist, "angular", "x") != 0.0 ||
    axis_of(twist, "angular", "y") != 0.0)
  {
    text += ", other axes not zero";
  }
  return text;
}

bool jog_command(
  const MessageDescription & message, const std::string & prefix, const std::string & direction,
  const JogSpeeds & speeds, const UiValue * draft, UiValue & out, std::string & error)
{
  const char * group = nullptr;
  const char * axis = nullptr;
  double value = 0.0;
  double curve = 0.0;  // angular.z next to the forward speed (a curve only)
  if (direction == "forward") {
    group = "linear"; axis = "x"; value = speeds.forward;
  } else if (direction == "back") {
    group = "linear"; axis = "x"; value = -speeds.forward;
  } else if (direction == "strafe_left") {
    group = "linear"; axis = "y"; value = speeds.strafe;
  } else if (direction == "strafe_right") {
    group = "linear"; axis = "y"; value = -speeds.strafe;
  } else if (direction == "turn_left") {
    group = "angular"; axis = "z"; value = speeds.turn;
  } else if (direction == "turn_right") {
    group = "angular"; axis = "z"; value = -speeds.turn;
  } else if (direction == "curve_left" || direction == "curve_right") {
    group = "linear"; axis = "x"; value = speeds.forward;
    curve = (direction == "curve_left" ? 0.5 : -0.5) * speeds.turn;
  } else {
    error = "unknown jog direction '" + direction + "'";
    return false;
  }
  UiValue command = qar_ui_model::make_default_value(message);
  if (draft != nullptr) {
    const UiValue * header = draft->find("header");
    if (header != nullptr && header->is_object() && command.find("header") != nullptr) {
      command.set("header", *header);
    }
  }
  UiValue * twist = prefix.empty() ? &command : command.find(prefix);
  UiValue * vector = twist != nullptr ? twist->find(group) : nullptr;
  if (vector == nullptr || !vector->is_object() || vector->find(axis) == nullptr) {
    error = std::string("the message has no ") + group + "." + axis;
    return false;
  }
  vector->set(axis, UiValue(value));
  if (curve != 0.0) {
    UiValue * angular = twist->find("angular");
    if (angular == nullptr || !angular->is_object() || angular->find("z") == nullptr) {
      error = "the message has no angular.z";
      return false;
    }
    angular->set("z", UiValue(curve));
  }
  const std::vector<qar_ui_model::ValueProblem> problems =
    qar_ui_model::validate_value(message, command);
  if (!problems.empty()) {
    error = problems.front().path + ": " + problems.front().message;
    return false;
  }
  out = std::move(command);
  return true;
}

std::vector<std::string> offered_frames(
  const TfTreeModel & model, const std::string & fixed_frame, std::size_t max_entries)
{
  std::vector<std::string> frames;
  std::set<std::string> seen;
  const auto add = [&](const std::string & name) {
      if (frames.size() < max_entries && !name.empty() && seen.insert(name).second) {
        frames.push_back(name);
      }
    };
  const std::string fixed = tf_normalize_name(fixed_frame);
  add(fixed);
  const std::vector<std::string> names = model.names();
  const std::string fixed_root = model.contains(fixed) ? model.root_of(fixed) : std::string();
  if (!fixed_root.empty()) {
    for (const std::string & name : names) {
      if (model.root_of(name) == fixed_root) {
        add(name);
      }
    }
  }
  for (const std::string & name : names) {
    add(name);
  }
  return frames;
}

std::string default_draft_frame(
  bool velocity_command, const TfTreeModel & model, const std::string & fixed_frame)
{
  if (velocity_command && model.contains("base_link")) {
    return "base_link";
  }
  return tf_normalize_name(fixed_frame);
}

}  // namespace qar_rviz_streaming
