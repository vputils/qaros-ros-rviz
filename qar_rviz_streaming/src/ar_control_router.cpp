// Copyright 2026 QuaternAR
// SPDX-License-Identifier: MIT

#include "qar_rviz_streaming/ar_control_router.hpp"

#include <algorithm>
#include <cmath>
#include <sstream>
#include <utility>
#include <vector>

#include "qar_rviz_streaming/ar_panel_generator.hpp"

namespace qar_rviz_streaming
{
namespace
{
using qar_ui_model::FieldPath;
using qar_ui_model::UiValue;

bool action_kind_from_id(const std::string & action, RosActionKind & out_kind)
{
  if (action == ar_actions::kSetField) {
    out_kind = RosActionKind::SetField;
    return true;
  }
  if (action == ar_actions::kPublish) {
    out_kind = RosActionKind::PublishTopic;
    return true;
  }
  if (action == ar_actions::kCall) {
    out_kind = RosActionKind::CallService;
    return true;
  }
  if (action == ar_actions::kSendGoal) {
    out_kind = RosActionKind::SendGoal;
    return true;
  }
  if (action == ar_actions::kCancelGoal) {
    out_kind = RosActionKind::CancelGoal;
    return true;
  }
  if (action == ar_actions::kOpenVideo) {
    out_kind = RosActionKind::OpenVideoPanel;
    return true;
  }
  if (action == ar_actions::kJog) {
    out_kind = RosActionKind::JogTopic;
    return true;
  }
  return false;
}

/// An action only means something for the entity it was generated for; a
/// `ros.publish` arriving on a service panel is a bug or an attack, never a typo.
bool action_applies(RosEntityKind entity_kind, RosActionKind action)
{
  switch (action) {
    case RosActionKind::SetField:
      return true;
    case RosActionKind::PublishTopic:
      return entity_kind == RosEntityKind::Topic;
    case RosActionKind::CallService:
      return entity_kind == RosEntityKind::Service;
    case RosActionKind::SendGoal:
    case RosActionKind::CancelGoal:
      return entity_kind == RosEntityKind::Action;
    case RosActionKind::OpenVideoPanel:
      // Coarse gate: right ENTITY KIND. The finer "which message type" check
      // (Image / CompressedImage only) happens in route(), which is the only
      // place that can see the entity's type_name.
      return entity_kind == RosEntityKind::Topic;
    case RosActionKind::JogTopic:
      return entity_kind == RosEntityKind::Topic;
    case RosActionKind::None:
      return false;
  }
  return false;
}

bool is_streamable_image_type(const std::string & type_name)
{
  return type_name == "sensor_msgs/msg/Image" || type_name == "sensor_msgs/msg/CompressedImage";
}

ControlRouting refuse(std::string error)
{
  ControlRouting routing;
  routing.ok = false;
  routing.error = std::move(error);
  return routing;
}

std::string number_text(double value)
{
  std::ostringstream text;
  text << value;
  return text.str();
}

/// Numbers compare by value, so a preset written as `0.0` equals the `0` a page sends back.
bool same_value(const UiValue & a, const UiValue & b)
{
  if (a.is_number() && b.is_number()) {
    return std::fabs(a.as_double() - b.as_double()) <= 1e-9;
  }
  if (a.kind() != b.kind()) {
    return false;
  }
  if (a.is_array()) {
    if (a.size() != b.size()) {
      return false;
    }
    for (std::size_t i = 0; i < a.size(); ++i) {
      if (!same_value(*a.at(i), *b.at(i))) {
        return false;
      }
    }
    return true;
  }
  if (a.is_object()) {
    if (a.size() != b.size()) {
      return false;
    }
    for (const qar_ui_model::UiObjectEntry & entry : a.entries()) {
      const UiValue * other = b.find(entry.key);
      if (other == nullptr || !same_value(entry.value, *other)) {
        return false;
      }
    }
    return true;
  }
  return a == b;
}

/// One number against the range of its widget; empty when it fits.
std::string number_problem(
  const qar_ui_model::Widget & widget, const std::string & path, const UiValue & value,
  bool integer)
{
  if (!value.is_number() || !std::isfinite(value.as_double())) {
    return path + ": not a finite number";
  }
  const double number = value.as_double();
  if (integer && std::floor(number) != number) {
    return path + ": " + number_text(number) + " is not a whole number";
  }
  // A little slack so that the end of a range written as 0.1 * 5 is still inside.
  const auto slack = [](double bound) { return 1e-9 * std::max(1.0, std::fabs(bound)); };
  const bool below = widget.min && number < *widget.min - slack(*widget.min);
  const bool above = widget.max && number > *widget.max + slack(*widget.max);
  if (below || above) {
    return path + ": " + number_text(number) + " is outside " +
           (widget.min ? number_text(*widget.min) : std::string("-inf")) + ".." +
           (widget.max ? number_text(*widget.max) : std::string("inf"));
  }
  return {};
}

/// A pick of a list picker must be one of the strings the host offers at the widget's options
/// binding (the frames of the TF tree), or the value the draft holds already (a restored or an
/// earlier choice that is not in the list). Empty when it fits.
std::string list_pick_problem(
  const qar_ui_model::Widget & widget, const std::string & path, const UiValue & value,
  const UiValue & document)
{
  if (!value.is_string()) {
    return path + ": not a text value";
  }
  const std::string & picked = value.as_string();
  if (picked.empty()) {
    return path + ": nothing is picked";
  }
  FieldPath options_path;
  std::string error;
  if (widget.options_binding.empty() ||
    !FieldPath::parse(widget.options_binding, options_path, error))
  {
    return path + ": the picker has no list of options";
  }
  const UiValue * options = qar_ui_model::get_path(document, options_path);
  if (options != nullptr && options->is_array()) {
    for (std::size_t i = 0; i < options->size(); ++i) {
      const UiValue * option = options->at(i);
      if (option != nullptr && option->is_string() && option->as_string() == picked) {
        return {};
      }
    }
  }
  FieldPath current_path;
  if (FieldPath::parse(widget.binding, current_path, error)) {
    const UiValue * current = qar_ui_model::get_path(document, current_path);
    if (current != nullptr && current->is_string() && current->as_string() == picked) {
      return {};
    }
  }
  return path + ": '" + picked + "' is not in the offered list";
}

/// What a value must be to come from this widget: the range of a slider or a number, every
/// component of a vector, a unit quaternion, one of the values of a choice, a bool for a
/// switch. Empty when the value fits. A text field never edits a topic's draft: an AR page has
/// no keyboard, so a text edit can only come from a script.
std::string value_problem(
  const qar_ui_model::Widget & widget, const std::string & path, const UiValue & value,
  const qar_ui_model::ResolvedField & resolved, const UiValue & document)
{
  using qar_ui_model::WidgetType;
  switch (widget.type) {
    case WidgetType::Slider:
    case WidgetType::NumberInput:
      {
        const bool integer = widget.integer ||
          (resolved.field != nullptr && qar_ui_model::is_integer(resolved.field->kind));
        return number_problem(widget, path, value, integer);
      }
    case WidgetType::Vector3:
      {
        if (!value.is_object()) {
          return {};  // the schema check names a value of the wrong kind
        }
        std::vector<std::string> names = widget.components;
        if (names.empty()) {
          names = {"x", "y", "z"};
        }
        for (const std::string & name : names) {
          const UiValue * component = value.find(name);
          if (component == nullptr) {
            return path + "." + name + ": the component is missing";
          }
          // A vector of integer members takes whole numbers.
          const qar_ui_model::FieldDescription * member =
            resolved.field != nullptr && resolved.field->message
            ? resolved.field->message->find_field(name) : nullptr;
          const bool integer = member != nullptr && qar_ui_model::is_integer(member->kind);
          const std::string problem =
            number_problem(widget, path + "." + name, *component, integer);
          if (!problem.empty()) {
            return problem;
          }
        }
        return {};
      }
    case WidgetType::Quaternion:
      {
        if (!value.is_object()) {
          return {};
        }
        double norm_squared = 0.0;
        for (const char * name : {"x", "y", "z", "w"}) {
          const UiValue * component = value.find(name);
          if (component == nullptr || !component->is_number() ||
            !std::isfinite(component->as_double()))
          {
            return path + ": not a finite quaternion";
          }
          norm_squared += component->as_double() * component->as_double();
        }
        if (std::fabs(std::sqrt(norm_squared) - 1.0) > 1e-3) {
          return path + ": not a unit quaternion";
        }
        return {};
      }
    case WidgetType::Choice:
      for (const qar_ui_model::ChoiceOption & option : widget.choices) {
        if (same_value(option.value, value)) {
          return {};
        }
      }
      return path + ": not one of the choices";
    case WidgetType::Toggle:
      return value.is_bool() ? std::string() : path + ": not a switch value";
    case WidgetType::ListPicker:
      return list_pick_problem(widget, path, value, document);
    case WidgetType::TextInput:
      // The write rule offers no type with a text field of its own, so a page of any kind has
      // none to edit.
      return path + ": text cannot be typed on an AR page";
    default:
      return {};
  }
}

/// The first editable choice below the staged section @p key whose value is none of its options
/// (a transition that nobody has picked yet holds the default of the field, which is not one of
/// them): the words to refuse a send with. Empty when every choice stands on one of its options.
std::string unchosen_choice_problem(
  const qar_ui_model::Widget & root, const UiValue & document, const std::string & key)
{
  std::string problem;
  qar_ui_model::walk_widgets(
    root,
    [&](const qar_ui_model::Widget & widget, const qar_ui_model::Widget *, std::size_t) {
      if (problem.empty() && widget.type == qar_ui_model::WidgetType::Choice && widget.editable &&
      widget.binding.compare(0, key.size() + 1, key + ".") == 0)
      {
        FieldPath path;
        std::string error;
        const UiValue * value = FieldPath::parse(widget.binding, path, error) ?
        qar_ui_model::get_path(document, path) : nullptr;
        const bool chosen = value == nullptr || std::any_of(
          widget.choices.begin(), widget.choices.end(),
          [&](const qar_ui_model::ChoiceOption & option) {
            return same_value(option.value, *value);
          });
        if (!chosen) {
          problem = "choose " + (widget.label.empty() ? widget.binding : widget.label) +
          " first";
        }
      }
      return qar_ui_model::WalkControl::Continue;
    });
  return problem;
}

}  // namespace

const char * to_string(RosActionKind kind)
{
  switch (kind) {
    case RosActionKind::None:
      return "none";
    case RosActionKind::SetField:
      return "set";
    case RosActionKind::PublishTopic:
      return "publish";
    case RosActionKind::CallService:
      return "call";
    case RosActionKind::SendGoal:
      return "send_goal";
    case RosActionKind::CancelGoal:
      return "cancel_goal";
    case RosActionKind::OpenVideoPanel:
      return "open_video_panel";
    case RosActionKind::JogTopic:
      return "jog";
  }
  return "none";
}

const char * ArControlRouter::outbound_key(RosActionKind kind)
{
  switch (kind) {
    case RosActionKind::PublishTopic:
      return ar_doc::kDraft;
    case RosActionKind::CallService:
      return ar_doc::kRequest;
    case RosActionKind::SendGoal:
      return ar_doc::kGoal;
    default:
      return nullptr;
  }
}

ArControlRouter::ArControlRouter(
  RosEntityRef entity,
  qar_ui_model::UiModel model,
  qar_ui_model::MessageDescriptionPtr schema)
: entity_(std::move(entity)),
  model_(std::move(model)),
  schema_(std::move(schema))
{
  document_ = schema_ ? qar_ui_model::make_default_value(*schema_) : UiValue::object();
  if (!document_.is_object()) {
    document_ = UiValue::object();
  }
}

bool ArControlRouter::set_document_value(
  const std::string & path, UiValue value, std::string * out_error)
{
  FieldPath parsed;
  std::string error;
  if (!FieldPath::parse(path, parsed, error)) {
    if (out_error != nullptr) {
      *out_error = "invalid path '" + path + "': " + error;
    }
    return false;
  }
  if (!qar_ui_model::set_path(document_, parsed, std::move(value), error)) {
    if (out_error != nullptr) {
      *out_error = "could not write '" + path + "': " + error;
    }
    return false;
  }
  return true;
}

ControlRouting ArControlRouter::route(const qar_ui_model::ControlBody & control)
{
  if (control.control.empty()) {
    return refuse("control event names no widget");
  }
  const qar_ui_model::Widget * widget = model_.find(control.control);
  if (widget == nullptr) {
    return refuse("unknown control '" + control.control + "'");
  }

  // The frame's action is used only when the widget declares none, and then only for an
  // action that sends nothing (cancel, open video): a page must not be able to turn a
  // widget into a "publish" by relabelling it.
  std::string action_id = widget->action;
  if (action_id.empty()) {
    action_id = control.action;
  } else if (!control.action.empty() && control.action != action_id) {
    return refuse(
      "control '" + control.control + "' declares action '" + action_id +
      "' but the event named '" + control.action + "'");
  }
  if (action_id.empty()) {
    return refuse("control '" + control.control + "' has no action");
  }

  RosActionKind kind = RosActionKind::None;
  if (!action_kind_from_id(action_id, kind)) {
    return refuse("unknown action '" + action_id + "'");
  }
  if (!action_applies(entity_.kind, kind)) {
    return refuse(
      std::string("action '") + action_id + "' does not apply to a " +
      to_string(entity_.kind));
  }
  if (!schema_) {
    return refuse("panel has no schema");
  }

  ControlRouting routing;
  routing.intent.kind = kind;
  routing.intent.entity = entity_;

  if (kind == RosActionKind::SetField) {
    // Only an editable input that declares `ros.set` stages a field: a frame cannot turn a
    // label or a button into one.
    if (widget->action != ar_actions::kSetField) {
      return refuse("control '" + control.control + "' does not declare '" +
             ar_actions::kSetField + "'");
    }
    if (!qar_ui_model::is_input(widget->type) || !widget->editable) {
      return refuse("control '" + control.control + "' is not an editable input");
    }
    // The widget's own binding is the path. A frame that names another one is refused; a
    // frame that names a section ROS owns is told that it is not editable.
    const std::string & path_text = widget->binding;
    if (path_text.empty()) {
      return refuse("control '" + control.control + "' has no binding");
    }
    std::string error;
    if (!control.path.empty() && control.path != path_text) {
      FieldPath named;
      if (FieldPath::parse(control.path, named, error) && !named.empty() &&
        !is_writable_document_section(named.segments.front().name))
      {
        return refuse("'" + control.path + "' is not editable");
      }
      return refuse(
        "'" + control.path + "' is not the binding of control '" + control.control + "' ('" +
        path_text + "')");
    }
    FieldPath path;
    if (!FieldPath::parse(path_text, path, error)) {
      return refuse("invalid binding '" + path_text + "': " + error);
    }
    if (path.empty()) {
      return refuse("control '" + control.control + "' binds the whole document");
    }
    // Only the staged sections are writable. `msg`, `response`, `feedback`,
    // `result` and `status` are what ROS said; a page may not rewrite them. The one other thing
    // a page sets is the switch of the message that the host sends by itself.
    const std::string & section = path.segments.front().name;
    if (!is_writable_document_section(section) && !is_page_option_binding(path_text)) {
      return refuse("'" + path_text + "' is not editable");
    }
    qar_ui_model::ResolvedField resolved;
    if (!qar_ui_model::resolve_field_path(*schema_, path, resolved, error)) {
      return refuse("'" + path_text + "' does not resolve: " + error);
    }
    // The value has to be one the widget can produce.
    const std::string problem =
      value_problem(*widget, path_text, control.value, resolved, document_);
    if (!problem.empty()) {
      return refuse(problem);
    }

    // Validate on a COPY: a rejected value must leave the staged message exactly
    // as it was, and validating the whole document is what catches a kind
    // mismatch, an out-of-range integer and an over-long string with its path.
    UiValue candidate = document_;
    if (!qar_ui_model::set_path(candidate, path, control.value, error)) {
      return refuse("could not write '" + path_text + "': " + error);
    }
    const auto problems = qar_ui_model::validate_value(*schema_, candidate);
    if (!problems.empty()) {
      return refuse(problems.front().path + ": " + problems.front().message);
    }
    document_ = std::move(candidate);

    routing.ok = true;
    routing.intent.document_path = path.to_string();
    routing.intent.value = control.value;
    return routing;
  }

  if (kind == RosActionKind::CancelGoal) {
    routing.ok = true;
    return routing;
  }

  if (kind == RosActionKind::OpenVideoPanel) {
    // action_applies already confirmed a Topic; this is the finer check only
    // route() can make, since it alone sees the entity's type_name.
    if (!is_streamable_image_type(entity_.type_name)) {
      return refuse(
        std::string("action '") + action_id + "' only applies to a sensor_msgs/msg/Image or "
        "sensor_msgs/msg/CompressedImage topic, not " + entity_.type_name);
    }
    routing.ok = true;
    return routing;
  }

  if (kind == RosActionKind::JogTopic) {
    // A jog sends no staged section: the host builds a message from the draft and the speed
    // row. What the router holds the page to is the button, which names its own direction.
    if (widget->type != qar_ui_model::WidgetType::Button || widget->action != action_id) {
      return refuse(
        "control '" + control.control + "' is not a button that declares '" + action_id + "'");
    }
    if (!widget->payload.is_string() || !is_jog_direction(widget->payload.as_string())) {
      return refuse(
        "control '" + control.control + "' has no direction of its own; a jog button sends only "
        "its own direction");
    }
    if (!control.value.is_null() && !same_value(control.value, widget->payload)) {
      return refuse(
        "control '" + control.control + "' does not carry that direction; a jog button sends only "
        "its own");
    }
    const qar_ui_model::FieldDescription * draft = schema_->find_field(ar_doc::kDraft);
    if (draft == nullptr || !draft->message) {
      return refuse(std::string("the panel has no '") + ar_doc::kDraft + "' section");
    }
    routing.ok = true;
    routing.intent.value = widget->payload;
    return routing;
  }

  const char * key = outbound_key(kind);
  if (key == nullptr) {
    return refuse(std::string("action '") + action_id + "' carries no payload");
  }

  // Only a button that declares the action sends: a frame cannot turn another widget into one.
  if (widget->type != qar_ui_model::WidgetType::Button || widget->action != action_id) {
    return refuse(
      "control '" + control.control + "' is not a button that declares '" + action_id + "'");
  }

  // A button may carry a preset (`{"linear":{"x":0}}` on a Stop button); that
  // IS the message, and it is the button's own: a frame cannot bring another one. Otherwise the
  // staged section is sent as composed.
  UiValue payload;
  if (widget->payload.is_object()) {
    if (!control.value.is_null() && !same_value(control.value, widget->payload)) {
      return refuse(
        "control '" + control.control + "' does not carry that payload; a button sends only its "
        "own preset");
    }
    payload = widget->payload;
  } else if (control.value.is_object()) {
    return refuse(
      "control '" + control.control + "' has no preset; a button sends only the staged " + key);
  } else if (const UiValue * staged = document_.find(key)) {
    payload = *staged;
  } else {
    payload = UiValue::object();
  }
  if (!widget->payload.is_object()) {
    const std::string unchosen = unchosen_choice_problem(model_.root, document_, key);
    if (!unchosen.empty()) {
      return refuse(unchosen);
    }
  }

  const qar_ui_model::FieldDescription * section = schema_->find_field(key);
  if (section == nullptr || !section->message) {
    return refuse(std::string("the panel has no '") + key + "' section");
  }
  const auto problems = qar_ui_model::validate_value(*section->message, payload);
  if (!problems.empty()) {
    return refuse(problems.front().path + ": " + problems.front().message);
  }

  routing.ok = true;
  routing.intent.payload = std::move(payload);
  return routing;
}

}  // namespace qar_rviz_streaming
