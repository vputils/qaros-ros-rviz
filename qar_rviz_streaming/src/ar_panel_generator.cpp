// Copyright 2026 QuaternAR
// SPDX-License-Identifier: MIT

#include "qar_rviz_streaming/ar_panel_generator.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <string_view>
#include <utility>

#include "qar_rviz_streaming/ar_tool_writability.hpp"

namespace qar_rviz_streaming
{
namespace
{
using qar_ui_model::FieldDescription;
using qar_ui_model::FieldKind;
using qar_ui_model::MessageDescription;
using qar_ui_model::MessageDescriptionBuilder;
using qar_ui_model::UiModel;
using qar_ui_model::UiValue;
using qar_ui_model::Widget;

/// A nested message whose members are exactly these numeric scalars gets the
/// purpose-built widget. This is a STRUCTURAL test (the field shape), not a
/// semantic one: "geometry_msgs/Point is a position you can drag" is the
/// semantic templates' call.
bool has_numeric_members(const MessageDescription & message, const std::vector<const char *> & names)
{
  for (const char * name : names) {
    const FieldDescription * member = message.find_field(name);
    if (member == nullptr || member->is_array() || !qar_ui_model::is_numeric(member->kind)) {
      return false;
    }
  }
  return true;
}

bool looks_like_quaternion(const MessageDescription & message)
{
  return message.fields.size() == 4 && has_numeric_members(message, {"x", "y", "z", "w"});
}

bool looks_like_vector3(const MessageDescription & message)
{
  return message.fields.size() == 3 && has_numeric_members(message, {"x", "y", "z"});
}

std::string join_path(const std::string & prefix, const std::string & name)
{
  return prefix.empty() ? name : prefix + "." + name;
}

/// The member that rosidl gives a message without fields. It carries nothing.
constexpr const char * kPlaceholderMember = "structure_needs_at_least_one_member";

bool is_header_message(const MessageDescription & message)
{
  return qar_ui_model::normalize_type_name(message.type_name) == "std_msgs/msg/Header";
}

/// Decimals needed to show multiples of @p step (at most six).
int decimals_of(double step)
{
  int decimals = 0;
  double scaled = step;
  while (decimals < 6 && std::fabs(scaled - std::round(scaled)) > 1e-9) {
    scaled *= 10.0;
    ++decimals;
  }
  return decimals;
}

/// The picker of a frame name; the document holds its list at `options.frames`.
Widget make_frame_picker(
  const std::string & id, const std::string & path, const std::string & label)
{
  const std::string options = std::string(ar_doc::kOptions) + "." + ar_doc::kFrames;
  Widget picker = qar_ui_model::widgets::list_picker(id, path, label, options);
  picker.with_empty_text("No frames yet").with_unlisted_text("(not in TF)");
  picker.with_action(ar_actions::kSetField);
  return picker;
}

/// The range of the three sliders of a vector field @p field of @p parent: a Twist keeps to the
/// limits of a ground robot, any other vector of floats is a position in metres, and a vector of
/// integers has the range of its kind.
NumberSpec vector_spec(
  const MessageDescription & parent, const FieldDescription & field,
  const FieldDescription & first_member)
{
  if (qar_ui_model::is_integer(first_member.kind)) {
    return keyboard_free_number_spec(first_member.kind);
  }
  if (qar_ui_model::normalize_type_name(parent.type_name) == "geometry_msgs/msg/Twist") {
    return field.name == "angular" ? NumberSpec{-1.0, 1.0, 0.1, false, 1} :
           NumberSpec{-0.5, 0.5, 0.05, false, 2};
  }
  return kSpecPosition;
}

/// A purpose-built widget for the members of a vector or an orientation, set by sliders.
void make_component_sliders(Widget & widget, const NumberSpec * spec)
{
  widget.with_editable(true).with_action(ar_actions::kSetField);
  widget.with_typed_entry(false).with_slider_components(true);
  if (spec == nullptr) {
    widget.with_step(kSpecAngleDeg.step);
    return;
  }
  widget.with_range(spec->min, spec->max).with_step(spec->step).with_precision(spec->precision);
  widget.integer = spec->integer;
}

/// The path of a binding inside its message: `request.transition.id` -> `transition.id`.
std::string message_path(const std::string & binding)
{
  const std::size_t dot = binding.find('.');
  return dot == std::string::npos ? std::string() : binding.substr(dot + 1);
}

/// The part of the comma separated @p list that belongs to @p path: for `choices` the whole value
/// of `path=...`, for `ranges` the one item `path=...`. Empty when the list does not name it.
bool hint_for(const char * list, const std::string & path, bool whole, std::string & out)
{
  const std::string text = list;
  std::size_t begin = 0;
  while (begin < text.size()) {
    std::size_t end = text.find(',', begin);
    if (end == std::string::npos) {
      end = text.size();
    }
    const std::string item = text.substr(begin, end - begin);
    const std::size_t equals = item.find('=');
    if (equals == path.size() && item.compare(0, equals, path) == 0) {
      out = whole ? text.substr(begin + equals + 1) : item.substr(equals + 1);
      return true;
    }
    begin = end + 1;
  }
  return false;
}

/// The options of the choice that the row of the type names for @p path (`Label:value,...`).
std::vector<qar_ui_model::ChoiceOption> choice_options(
  const KeyboardFreeTypeRow & row, const std::string & path, bool integer)
{
  std::vector<qar_ui_model::ChoiceOption> options;
  std::string list;
  if (!hint_for(row.choices, path, true, list)) {
    return options;
  }
  std::size_t begin = 0;
  while (begin < list.size()) {
    std::size_t end = list.find(',', begin);
    if (end == std::string::npos) {
      end = list.size();
    }
    const std::string item = list.substr(begin, end - begin);
    const std::size_t colon = item.rfind(':');
    if (colon != std::string::npos && colon > 0) {
      const double number = std::strtod(item.c_str() + colon + 1, nullptr);
      options.push_back({item.substr(0, colon),
          integer ? UiValue(static_cast<std::int64_t>(number)) : UiValue(number)});
    }
    begin = end + 1;
  }
  return options;
}

/// The range that the row of the type names for @p path (`min:max:step`), over @p spec.
void apply_range_hint(const KeyboardFreeTypeRow & row, const std::string & path, NumberSpec & spec)
{
  std::string item;
  if (!hint_for(row.ranges, path, false, item)) {
    return;
  }
  char * rest = nullptr;
  const double min = std::strtod(item.c_str(), &rest);
  if (rest == nullptr || *rest != ':') {
    return;
  }
  const double max = std::strtod(rest + 1, &rest);
  if (rest == nullptr || *rest != ':') {
    return;
  }
  const double step = std::strtod(rest + 1, nullptr);
  if (!(min < max) || !(step > 0.0)) {
    return;
  }
  spec.min = min;
  spec.max = max;
  spec.step = step;
  if (!spec.integer) {
    spec.precision = std::max(spec.precision, decimals_of(step));
  }
}

/// One writable/read-only section of the document, laid out field by field.
struct SectionBuilder
{
  const PanelGenerationRequest * request = nullptr;
  std::size_t budget = 0;
  bool truncated = false;

  /// A number of a writable section: a choice when the row of the type names one for the field,
  /// else a slider of the range of the kind, the field or the row.
  Widget number_widget(
    const FieldDescription & field, const std::string & id, const std::string & path,
    const std::string & label) const
  {
    NumberSpec spec = keyboard_free_number_spec(field);
    const KeyboardFreeTypeRow * row = find_keyboard_free_row(request->entity.type_name);
    if (row != nullptr) {
      const std::string inside = message_path(path);
      const auto options = choice_options(*row, inside, qar_ui_model::is_integer(field.kind));
      if (!options.empty()) {
        return qar_ui_model::widgets::choice(id, path, label, options);
      }
      apply_range_hint(*row, inside, spec);
    }
    return keyboard_free_number_widget(id, path, label, spec);
  }

  /// A writable section never holds a text field or a typed number: a bool is a switch, a number
  /// a slider, a frame name a picker. A string that is not a frame name has no control and
  /// stays out of the page (the write rule allows a type only when it may stay empty).
  bool make_leaf(
    const FieldDescription & field, const std::string & id, const std::string & path,
    bool writable, Widget & out) const
  {
    const std::string label = field.display_label();
    if (!writable) {
      out = qar_ui_model::widgets::value(id, path, label);
    } else if (qar_ui_model::is_boolean(field.kind)) {
      out = qar_ui_model::widgets::toggle(id, path, label);
    } else if (qar_ui_model::is_string(field.kind)) {
      if (!is_frame_field_name(field.name)) {
        return false;
      }
      out = make_frame_picker(id, path, label);
    } else {
      out = number_widget(field, id, path, label);
    }

    if (!field.unit.empty()) {
      out.with_unit(field.unit);
    }
    if (!field.description.empty()) {
      out.with_description(field.description);
    }
    if (writable) {
      out.with_editable(true).with_action(ar_actions::kSetField);
    }
    return true;
  }

  void append(
    Widget & parent, const std::string & id_prefix, const std::string & bind_prefix,
    const MessageDescription & message, bool writable, std::size_t depth)
  {
    for (const FieldDescription & field : message.fields) {
      if (field.name == kPlaceholderMember) {
        continue;  // nothing to show and nothing to set
      }
      if (budget == 0) {
        truncated = true;
        return;
      }
      const std::string path = join_path(bind_prefix, field.name);
      const std::string id = id_prefix + "." + field.name;

      // An array is one thing, and which array deserves a table, a chart or a
      // point cloud viewer is a semantic judgement for the semantic templates.
      // Here it is shown whole and is never editable — an absent field takes the
      // type's default, so a publish still produces a valid message.
      if (field.is_array()) {
        --budget;
        parent.add(
          qar_ui_model::widgets::json_inspector(id, path).with_label(field.display_label()));
        continue;
      }

      if (field.is_message()) {
        if (!field.message) {
          continue;  // validate_description would have flagged it; skip quietly
        }
        // A header of a command: the frame is chosen from a list, the stamp is set by the plugin
        // when the message is sent, so it is not shown.
        if (writable && is_header_message(*field.message)) {
          const FieldDescription * frame = field.message->find_field("frame_id");
          if (frame != nullptr && qar_ui_model::is_string(frame->kind) && !frame->is_array()) {
            --budget;
            parent.add(make_frame_picker(id + ".frame_id", path + ".frame_id", "Frame")
              .with_editable(true));
          }
          continue;
        }
        if (looks_like_quaternion(*field.message)) {
          --budget;
          Widget quaternion =
            qar_ui_model::widgets::quaternion(id, path, field.display_label());
          if (writable) {
            make_component_sliders(quaternion, nullptr);
          } else {
            quaternion.with_editable(false);
          }
          parent.add(std::move(quaternion));
          continue;
        }
        if (looks_like_vector3(*field.message)) {
          --budget;
          Widget vector = qar_ui_model::widgets::vector3(id, path, field.display_label());
          if (writable) {
            const NumberSpec spec = vector_spec(message, field, *field.message->find_field("x"));
            make_component_sliders(vector, &spec);
          } else {
            vector.with_editable(false);
          }
          parent.add(std::move(vector));
          continue;
        }
        if (depth + 1 >= request->max_depth) {
          --budget;
          parent.add(
            qar_ui_model::widgets::json_inspector(id, path).with_label(field.display_label()));
          continue;
        }
        Widget group = qar_ui_model::widgets::section(id, field.display_label());
        append(group, id, path, *field.message, writable, depth + 1);
        if (!group.children.empty()) {
          parent.add(std::move(group));
        }
        continue;
      }

      Widget leaf;
      if (make_leaf(field, id, path, writable, leaf)) {
        --budget;
        parent.add(std::move(leaf));
      }
    }
  }
};

/// Section title + whether it is composed here or reported by ROS.
struct SectionSpec
{
  const char * key;
  const MessageDescription * description;
  bool writable;
  const char * title;
};

}  // namespace

bool is_writable_document_section(std::string_view key)
{
  return key == ar_doc::kDraft || key == ar_doc::kRequest || key == ar_doc::kGoal;
}

bool is_page_option_binding(std::string_view binding)
{
  const std::string options = std::string(ar_doc::kOptions) + ".";
  return binding == options + ar_doc::kAutoSend || binding == options + ar_doc::kJogSpeed;
}

bool is_jog_direction(std::string_view word)
{
  return word == ar_jog::kForward || word == ar_jog::kBack || word == ar_jog::kTurnLeft ||
         word == ar_jog::kTurnRight || word == ar_jog::kStrafeLeft ||
         word == ar_jog::kStrafeRight || word == ar_jog::kCurveLeft ||
         word == ar_jog::kCurveRight;
}

const JogSpeed * JogTable::find(std::string_view name) const
{
  for (const JogSpeed & speed : speeds) {
    if (speed.name == name) {
      return &speed;
    }
  }
  return nullptr;
}

const JogSpeed * JogTable::find_or_default(std::string_view name) const
{
  if (const JogSpeed * speed = find(name)) {
    return speed;
  }
  if (const JogSpeed * speed = find(default_speed)) {
    return speed;
  }
  return speeds.empty() ? nullptr : &speeds.front();
}

namespace
{

/// How deep a frame field is searched: as deep as the generator lays out nested messages.
constexpr std::size_t kFrameSearchDepth = 4;

bool has_frame_field_at(const MessageDescription & message, std::size_t depth)
{
  for (const FieldDescription & field : message.fields) {
    if (field.is_array()) {
      continue;
    }
    if (qar_ui_model::is_string(field.kind) && is_frame_field_name(field.name)) {
      return true;
    }
    if (field.is_message() && field.message && depth + 1 < kFrameSearchDepth &&
      has_frame_field_at(*field.message, depth + 1))
    {
      return true;
    }
  }
  return false;
}

}  // namespace

bool has_frame_field(const MessageDescription & message)
{
  return has_frame_field_at(message, 0);
}

bool is_placeholder_message(const MessageDescription & message)
{
  return message.fields.size() == 1 && message.fields.front().name == kPlaceholderMember;
}

NumberSpec keyboard_free_number_spec(qar_ui_model::FieldKind kind)
{
  switch (kind) {
    case FieldKind::Int8:
      return {-128.0, 127.0, 1.0, true, 0};
    case FieldKind::UInt8:
    case FieldKind::Byte:
    case FieldKind::Char:
      return {0.0, 255.0, 1.0, true, 0};
    case FieldKind::Int16:
    case FieldKind::Int32:
    case FieldKind::Int64:
      return {-1000.0, 1000.0, 1.0, true, 0};
    case FieldKind::UInt16:
    case FieldKind::UInt32:
    case FieldKind::UInt64:
    case FieldKind::WChar:
      return {0.0, 1000.0, 1.0, true, 0};
    default:
      return {-100.0, 100.0, 0.1, false, 2};
  }
}

NumberSpec keyboard_free_number_spec(const FieldDescription & field)
{
  NumberSpec spec = keyboard_free_number_spec(field.kind);
  const bool own_range = field.min && field.max && *field.min < *field.max;
  if (own_range) {
    spec.min = *field.min;
    spec.max = *field.max;
  }
  const double span = spec.max - spec.min;
  if (field.step && *field.step > 0.0) {
    spec.step = *field.step;
  } else if (own_range && !spec.integer && span / spec.step < 20.0) {
    spec.step = span / 100.0;  // a small own range wants a finer step than the kind's
  }
  if (span / spec.step > kMaxSliderSteps) {
    spec.step = spec.integer ? std::ceil(span / kMaxSliderSteps) : span / 1000.0;
  }
  if (!spec.integer) {
    spec.precision = std::max(spec.precision, decimals_of(spec.step));
  }
  return spec;
}

qar_ui_model::Widget keyboard_free_number_widget(
  const std::string & id, const std::string & binding, const std::string & label,
  const NumberSpec & spec)
{
  Widget slider = qar_ui_model::widgets::slider(id, binding, label, spec.min, spec.max);
  slider.with_step(spec.step).with_precision(spec.integer ? 0 : spec.precision);
  slider.with_integer(spec.integer).with_typed_entry(false);
  slider.with_editable(true).with_action(ar_actions::kSetField);
  return slider;
}

const qar_ui_model::MessageDescription * PanelGenerationRequest::primary() const
{
  switch (entity.kind) {
    case RosEntityKind::Topic:
      return message.get();
    case RosEntityKind::Service:
      return service.request.get();
    case RosEntityKind::Action:
      return action.goal.get();
  }
  return nullptr;
}

bool PanelGenerationRequest::valid(std::string & out_error) const
{
  if (entity.name.empty()) {
    out_error = "entity has no name";
    return false;
  }
  switch (entity.kind) {
    case RosEntityKind::Topic:
      if (!message) {
        out_error = "no message description for topic " + entity.name;
        return false;
      }
      break;
    case RosEntityKind::Service:
      if (!service.request || !service.response) {
        out_error = "service " + entity.name + " has no request/response description";
        return false;
      }
      break;
    case RosEntityKind::Action:
      if (!action.goal) {
        out_error = "action " + entity.name + " has no goal description";
        return false;
      }
      break;
  }
  if (max_depth == 0 || max_fields == 0) {
    out_error = "max_depth and max_fields must be positive";
    return false;
  }
  return true;
}

qar_ui_model::MessageDescriptionPtr make_document_schema(const PanelGenerationRequest & request)
{
  MessageDescriptionBuilder builder(
    std::string("qar_ar_panel/") + to_string(request.entity.kind) + "/" +
    request.entity.type_name);
  builder.description(request.entity.name);

  // The frames a picker lists. Only a page that can set a frame has the section.
  const MessageDescription * settable = nullptr;
  switch (request.entity.kind) {
    case RosEntityKind::Topic:
      settable = request.writable ? request.message.get() : nullptr;
      break;
    case RosEntityKind::Service:
      settable = request.service.request.get();
      break;
    case RosEntityKind::Action:
      settable = request.action.goal.get();
      break;
  }

  switch (request.entity.kind) {
    case RosEntityKind::Topic:
      if (request.message) {
        builder.field(FieldDescription::nested(ar_doc::kMessage, request.message));
        if (request.writable) {
          builder.field(FieldDescription::nested(ar_doc::kDraft, request.message));
        }
      }
      break;
    case RosEntityKind::Service:
      if (request.service.request) {
        builder.field(FieldDescription::nested(ar_doc::kRequest, request.service.request));
      }
      if (request.service.response) {
        builder.field(FieldDescription::nested(ar_doc::kResponse, request.service.response));
      }
      break;
    case RosEntityKind::Action:
      if (request.action.goal) {
        builder.field(FieldDescription::nested(ar_doc::kGoal, request.action.goal));
      }
      if (request.action.feedback) {
        builder.field(FieldDescription::nested(ar_doc::kFeedback, request.action.feedback));
      }
      if (request.action.result) {
        builder.field(FieldDescription::nested(ar_doc::kResult, request.action.result));
      }
      // Not a ROS message: the goal's lifecycle as one readable line.
      builder.field(
        FieldDescription::primitive(ar_doc::kStatus, FieldKind::String).with_label("Goal status"));
      break;
  }
  const bool has_frames = settable != nullptr && has_frame_field(*settable);
  if (has_frames || !request.auto_send_label.empty() || !request.jog.empty()) {
    MessageDescriptionBuilder options("qar_ar_panel/options");
    if (has_frames) {
      options.field(
        FieldDescription::primitive(ar_doc::kFrames, FieldKind::String).unbounded_array());
    }
    if (!request.auto_send_label.empty()) {
      options.field(FieldDescription::primitive(ar_doc::kAutoSend, FieldKind::Bool));
    }
    if (!request.jog.empty()) {
      options.field(FieldDescription::primitive(ar_doc::kJogSpeed, FieldKind::String));
    }
    builder.field(FieldDescription::nested(ar_doc::kOptions, options.build()));
  }
  return builder.build();
}

int GenericFormTemplate::match(const PanelGenerationRequest &) const
{
  return 1;  // the floor: any real template outscores it
}

bool GenericFormTemplate::build(
  const PanelGenerationRequest & request,
  const MessageDescription & schema,
  UiModel & out_model,
  std::string & out_error) const
{
  const std::string panel_id = make_panel_id(request.entity.kind, request.entity.name);
  Widget root = qar_ui_model::widgets::panel(panel_id, request.entity.name);
  root.with_description(request.entity.type_name);

  std::vector<SectionSpec> sections;
  switch (request.entity.kind) {
    case RosEntityKind::Topic:
      sections.push_back({ar_doc::kMessage, request.message.get(), false, "Latest message"});
      if (request.writable) {
        sections.push_back({ar_doc::kDraft, request.message.get(), true, "Publish"});
      }
      break;
    case RosEntityKind::Service:
      sections.push_back({ar_doc::kRequest, request.service.request.get(), true, "Request"});
      sections.push_back({ar_doc::kResponse, request.service.response.get(), false, "Response"});
      break;
    case RosEntityKind::Action:
      sections.push_back({ar_doc::kGoal, request.action.goal.get(), true, "Goal"});
      sections.push_back({ar_doc::kFeedback, request.action.feedback.get(), false, "Feedback"});
      sections.push_back({ar_doc::kResult, request.action.result.get(), false, "Result"});
      break;
  }

  if (request.entity.kind == RosEntityKind::Action) {
    root.add(
      qar_ui_model::widgets::value(panel_id + ".status", ar_doc::kStatus, "Goal status"));
  }

  SectionBuilder fields;
  fields.request = &request;
  for (const SectionSpec & spec : sections) {
    if (spec.description == nullptr) {
      continue;
    }
    // Each section gets its own field budget so a fat response cannot starve
    // the request form the operator actually has to fill in.
    fields.budget = request.max_fields;
    fields.truncated = false;

    const std::string section_id = panel_id + "." + spec.key;
    Widget section = qar_ui_model::widgets::section(section_id, spec.title);
    fields.append(section, section_id, spec.key, *spec.description, spec.writable, 0);
    if (section.children.empty() && is_placeholder_message(*spec.description)) {
      section.add(qar_ui_model::widgets::label(
        section_id + ".none", "No fields: the message itself is the event."));
    }
    if (fields.truncated) {
      section.add(
        qar_ui_model::widgets::json_inspector(section_id + ".raw", spec.key)
        .with_label("All fields (raw)"));
    }

    // The button that turns the staged section into a ROS operation. `confirm`
    // is on the two that command the robot; cancel is the safe direction and
    // must fire on the first press.
    if (spec.writable) {
      switch (request.entity.kind) {
        case RosEntityKind::Topic:
          section.add(
            qar_ui_model::widgets::button(panel_id + ".publish", "Publish", ar_actions::kPublish)
            .with_confirm(true));
          break;
        case RosEntityKind::Service:
          section.add(
            qar_ui_model::widgets::button(panel_id + ".call", "Call service", ar_actions::kCall));
          break;
        case RosEntityKind::Action:
          section.add(
            qar_ui_model::widgets::button(panel_id + ".send", "Send goal", ar_actions::kSendGoal)
            .with_confirm(true));
          section.add(
            qar_ui_model::widgets::button(
              panel_id + ".cancel", "Cancel goal", ar_actions::kCancelGoal));
          break;
      }
    }
    if (section.children.empty()) {
      continue;
    }
    root.add(std::move(section));
  }

  if (root.children.empty()) {
    out_error = "nothing to show for " + request.entity.name;
    return false;
  }

  out_model = UiModel{};
  out_model.root = std::move(root);
  out_model.initial_data = qar_ui_model::make_default_value(schema);

  UiValue metadata = UiValue::object();
  metadata.set("entity_kind", UiValue(std::string(to_string(request.entity.kind))));
  metadata.set("entity_name", UiValue(request.entity.name));
  metadata.set("type_name", UiValue(request.entity.type_name));
  metadata.set("writable", UiValue(request.writable));
  metadata.set("template", UiValue(name()));
  out_model.metadata = std::move(metadata);
  return true;
}

PanelTemplateRegistry::PanelTemplateRegistry()
{
  templates_.push_back(std::make_shared<GenericFormTemplate>());
}

void PanelTemplateRegistry::add(std::shared_ptr<IPanelTemplate> tmpl)
{
  if (tmpl) {
    templates_.push_back(std::move(tmpl));
  }
}

const IPanelTemplate * PanelTemplateRegistry::select(const PanelGenerationRequest & request) const
{
  const IPanelTemplate * best = nullptr;
  int best_score = 0;
  for (const auto & tmpl : templates_) {
    const int score = tmpl->match(request);
    if (score > best_score) {
      best_score = score;
      best = tmpl.get();
    }
  }
  return best;
}

std::vector<std::string> PanelTemplateRegistry::template_names() const
{
  std::vector<std::string> names;
  names.reserve(templates_.size());
  for (const auto & tmpl : templates_) {
    names.push_back(tmpl->name());
  }
  return names;
}

PanelGenerationResult PanelTemplateRegistry::generate(
  const PanelGenerationRequest & request) const
{
  PanelGenerationResult result;
  if (!request.valid(result.error)) {
    return result;
  }
  const IPanelTemplate * tmpl = select(request);
  if (tmpl == nullptr) {
    result.error = "no panel template applies to " + request.entity.name;
    return result;
  }
  result.template_name = tmpl->name();
  // The switch for a message that the page sends by itself: the template says whether and how it
  // is called, the schema holds its value, and the page shows it first.
  PanelGenerationRequest asked = request;
  asked.auto_send_label = tmpl->auto_send_label(request);
  result.auto_send_label = asked.auto_send_label;
  asked.jog = tmpl->jog_table(request);
  result.jog = asked.jog;
  result.document_schema = make_document_schema(asked);
  if (!result.document_schema) {
    result.error = "could not build the document schema for " + request.entity.name;
    return result;
  }
  if (!tmpl->build(asked, *result.document_schema, result.model, result.error)) {
    if (result.error.empty()) {
      result.error = "template '" + result.template_name + "' produced no model";
    }
    return result;
  }
  if (!asked.auto_send_label.empty()) {
    Widget auto_send = qar_ui_model::widgets::toggle(
      result.model.root.id + "." + ar_doc::kAutoSend,
      std::string(ar_doc::kOptions) + "." + ar_doc::kAutoSend, asked.auto_send_label);
    auto_send.with_editable(true).with_action(ar_actions::kSetField);
    result.model.root.children.insert(result.model.root.children.begin(), std::move(auto_send));
  }

  // Validated against the schema here rather than at add_panel: a binding that
  // does not resolve is a generator bug, and this names the widget.
  result.problems = qar_ui_model::validate(result.model, result.document_schema.get());
  result.ok = qar_ui_model::is_valid(result.problems);
  if (!result.ok) {
    for (const qar_ui_model::UiProblem & problem : result.problems) {
      if (problem.severity == qar_ui_model::ProblemSeverity::Error) {
        result.error = problem.widget_id.empty()
          ? problem.message
          : "widget '" + problem.widget_id + "': " + problem.message;
        break;
      }
    }
  }
  return result;
}

}  // namespace qar_rviz_streaming
