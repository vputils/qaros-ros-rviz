// Copyright 2026 QuaternAR
// SPDX-License-Identifier: MIT

#include "qar_rviz_streaming/ar_control_panel_router.hpp"

#include <set>
#include <utility>

#include "qar_rviz_streaming/ar_control_panel_model.hpp"

namespace qar_rviz_streaming
{
namespace
{

using qar_ui_model::UiValue;

/// A text that is safe to echo into an answer or a log line: printable ASCII, at most 40 bytes.
std::string printable(const std::string & text)
{
  constexpr std::size_t kMaxBytes = 40;
  std::string out;
  for (std::size_t i = 0; i < text.size() && i < kMaxBytes; ++i) {
    const unsigned char c = static_cast<unsigned char>(text[i]);
    out.push_back((c >= 0x20 && c < 0x7f) ? static_cast<char>(c) : '?');
  }
  if (text.size() > kMaxBytes) {
    out += "...";
  }
  return out;
}

/// What a value is, in a few printable words.
std::string describe(const UiValue & value)
{
  switch (value.kind()) {
    case qar_ui_model::UiValueKind::Null:
      return "null";
    case qar_ui_model::UiValueKind::Bool:
      return value.as_bool() ? "true" : "false";
    case qar_ui_model::UiValueKind::Int:
      return std::to_string(value.as_int());
    case qar_ui_model::UiValueKind::Double:
      return "a number";
    case qar_ui_model::UiValueKind::String:
      return printable(value.as_string());
    case qar_ui_model::UiValueKind::Array:
      return "an array";
    case qar_ui_model::UiValueKind::Object:
      return "an object";
  }
  return "?";
}

ControlPanelRouting refuse(std::string error)
{
  ControlPanelRouting routing;
  routing.ok = false;
  routing.error = std::move(error);
  return routing;
}

/// The ids of every widget of the page: one that is in the set and has no action only shows
/// something.
const std::set<std::string> & page_widget_ids()
{
  static const std::set<std::string> kIds = []() {
      std::set<std::string> ids;
      const qar_ui_model::UiModel model = make_ar_control_page_model();
      qar_ui_model::walk_widgets(
        model.root, [&ids](const qar_ui_model::Widget & widget, const qar_ui_model::Widget *,
        std::size_t) {
          ids.insert(widget.id);
          return qar_ui_model::WalkControl::Continue;
        });
      return ids;
    }();
  return kIds;
}

}  // namespace

const char * to_string(ArPickMode mode)
{
  switch (mode) {
    case ArPickMode::Off:
      return "off";
    case ArPickMode::Point:
      return "point";
    case ArPickMode::NavGoal:
      return "nav_goal";
    case ArPickMode::InitialPose:
      return "initial_pose";
  }
  return "off";
}

bool ar_pick_mode_from_string(std::string_view text, ArPickMode & out)
{
  for (const ArPickMode mode :
    {ArPickMode::Off, ArPickMode::Point, ArPickMode::NavGoal, ArPickMode::InitialPose})
  {
    if (text == to_string(mode)) {
      out = mode;
      return true;
    }
  }
  return false;
}

const char * to_string(ControlPanelCommandKind kind)
{
  switch (kind) {
    case ControlPanelCommandKind::None:
      return "none";
    case ControlPanelCommandKind::SetPickMode:
      return "set_pick_mode";
    case ControlPanelCommandKind::ConfirmPick:
      return "confirm_pick";
    case ControlPanelCommandKind::CancelPick:
      return "cancel_pick";
    case ControlPanelCommandKind::SetPanelOn:
      return "set_panel_on";
    case ControlPanelCommandKind::SetToolOn:
      return "set_tool_on";
    case ControlPanelCommandKind::SetPickTopic:
      return "set_pick_topic";
    case ControlPanelCommandKind::SetArCopySize:
      return "set_ar_copy_size";
    case ControlPanelCommandKind::SetTab:
      return "set_tab";
    case ControlPanelCommandKind::PageStep:
      return "page_step";
    case ControlPanelCommandKind::OpenTool:
      return "open_tool";
    case ControlPanelCommandKind::ToolBack:
      return "tool_back";
    case ControlPanelCommandKind::SetToolView:
      return "set_tool_view";
    case ControlPanelCommandKind::ArmTool:
      return "arm_tool";
    case ControlPanelCommandKind::SetTfOn:
      return "set_tf_on";
    case ControlPanelCommandKind::SetTopicsPanelShown:
      return "set_topics_panel_shown";
    case ControlPanelCommandKind::SetTopicsFilter:
      return "set_topics_filter";
    case ControlPanelCommandKind::OpenGroup:
      return "open_group";
    case ControlPanelCommandKind::GroupBack:
      return "group_back";
    case ControlPanelCommandKind::SetTopicOn:
      return "set_topic_on";
    case ControlPanelCommandKind::SetAutoConfirm:
      return "set_auto_confirm";
    case ControlPanelCommandKind::SetTopicWritable:
      return "set_topic_writable";
  }
  return "none";
}

bool control_command_is_deferred(ControlPanelCommandKind kind)
{
  return kind == ControlPanelCommandKind::SetPanelOn ||
         kind == ControlPanelCommandKind::SetToolOn ||
         kind == ControlPanelCommandKind::SetTfOn ||
         kind == ControlPanelCommandKind::SetTopicsPanelShown ||
         kind == ControlPanelCommandKind::SetTopicOn ||
         kind == ControlPanelCommandKind::SetTopicWritable;
}

std::string auto_confirm_refusal(const AutoConfirmFacts & facts, bool on)
{
  if (facts.environment_decides) {
    return ar_control::kRefusalAutoConfirmFromEnvironment;
  }
  if (on && facts.pick_pending) {
    return ar_control::kRefusalConfirmFirst;
  }
  return std::string();
}

TopicWritablePlan plan_topic_writable(const TopicWritableFacts & facts, bool on)
{
  TopicWritablePlan plan;
  if (!facts.is_topic) {
    plan.error = ar_control::kRefusalNoTopicInSlot;
    return plan;
  }
  if (!facts.can_write) {
    plan.error = ar_control::kRefusalNotWritable;
    return plan;
  }
  plan.ok = true;
  if (on && !facts.chosen) {
    plan.action = TopicWritableAction::AddWritable;
  } else if (on && !facts.writable) {
    plan.action = TopicWritableAction::MakeWritable;
  } else if (!on && facts.chosen && facts.writable) {
    plan.action = TopicWritableAction::MakeReadOnly;
  } else {
    plan.resync = true;
  }
  return plan;
}

PickTopicSwitchPlan plan_pick_topic_switch(
  const PickTopicSwitchFacts & facts, std::size_t slot, bool on)
{
  PickTopicSwitchPlan plan;
  // The mode of the open tool, else the armed one: a page of the grid has no tool of its own.
  ArPickMode mode = facts.tool_mode;
  if (mode == ArPickMode::Off && !facts.armed_other) {
    mode = facts.armed_mode;
  }
  if (mode == ArPickMode::Off) {
    plan.error = ar_control::kRefusalNoPickTool;
    return plan;
  }
  if (slot >= facts.option_count || slot >= ar_control::kPickTopicSlots) {
    plan.error = ar_control::kRefusalNoTopicInSlot;
    return plan;
  }
  plan.mode = mode;
  plan.option = slot;
  if (!on) {
    plan.ok = true;
    plan.resync = true;
    return plan;
  }
  const bool mode_armed = !facts.armed_other && facts.armed_mode == mode;
  if (!mode_armed && facts.pick_pending) {
    plan.error = ar_control::kRefusalConfirmFirst;
    return plan;
  }
  plan.ok = true;
  plan.set_topic = slot != facts.chosen_index;
  plan.arm = !mode_armed;
  if (plan.arm) {
    plan.disarm = facts.armed_other ? ArPickMode::Off : facts.armed_mode;
    plan.disarm_desktop_mode = facts.armed_other;
  }
  return plan;
}

std::string pick_arm_refusal(const PickTopicSwitchFacts & facts)
{
  const bool tool_armed = !facts.armed_other && facts.armed_mode == facts.tool_mode;
  if (facts.tool_mode != ArPickMode::Off && !tool_armed && facts.pick_pending) {
    return ar_control::kRefusalConfirmFirst;
  }
  return std::string();
}

ControlPanelRouting route_control_panel_event(const qar_ui_model::ControlBody & control)
{
  const std::string & id = control.control;
  if (id.empty()) {
    return refuse("control event names no widget");
  }

  // Which widget of the page is this, and what does that widget declare?
  ControlPanelCommand command;
  const char * action = "";
  std::size_t slot = 0;
  if (id == ar_control::kIdTabs) {
    command.kind = ControlPanelCommandKind::SetTab;
    action = ar_control::kActionTab;
  } else if (id == ar_control::kIdPagePrev || id == ar_control::kIdPageNext) {
    command.kind = ControlPanelCommandKind::PageStep;
    action = ar_control::kActionPage;
  } else if (id == ar_control::kIdToolBack) {
    command.kind = ControlPanelCommandKind::ToolBack;
    action = ar_control::kActionToolBack;
  } else if (id == ar_control::kIdToolViewWithControls || id == ar_control::kIdToolViewHelpOnly) {
    command.kind = ControlPanelCommandKind::SetToolView;
    action = ar_control::kActionToolView;
  } else if (id == ar_control::kIdPickArm) {
    command.kind = ControlPanelCommandKind::ArmTool;
    action = ar_control::kActionPickArm;
  } else if (id == ar_control::kIdPickOff) {
    command.kind = ControlPanelCommandKind::SetPickMode;
    command.pick_mode = ArPickMode::Off;
    action = ar_control::kActionPickOff;
  } else if (id == ar_control::kIdPickConfirm) {
    command.kind = ControlPanelCommandKind::ConfirmPick;
    action = ar_control::kActionPickConfirm;
  } else if (id == ar_control::kIdPickCancel) {
    command.kind = ControlPanelCommandKind::CancelPick;
    action = ar_control::kActionPickCancel;
  } else if (ar_control::parse_slot_id(
      id, ar_control::kPanelIdPrefix, ar_control::kPanelSlots, slot))
  {
    command.kind = ControlPanelCommandKind::SetPanelOn;
    command.slot = slot;
    action = ar_control::kActionPanelToggle;
  } else if (ar_control::parse_slot_id(
      id, ar_control::kPickTopicIdPrefix, ar_control::kPickTopicSlots, slot))
  {
    // Checked before the tool buttons: "cp_pick_topic_1" is not a tool slot.
    command.kind = ControlPanelCommandKind::SetPickTopic;
    command.slot = slot;
    action = ar_control::kActionPickTopic;
  } else if (ar_control::parse_slot_id(
      id, ar_control::kToolIdPrefix, ar_control::kToolSlots, slot))
  {
    command.kind = ControlPanelCommandKind::OpenTool;
    command.slot = slot;
    action = ar_control::kActionToolOpen;
  } else if (id == ar_control::kIdArCopySize) {
    command.kind = ControlPanelCommandKind::SetArCopySize;
    action = ar_control::kActionArCopySize;
  } else if (id == ar_control::kIdPickAutoConfirm) {
    command.kind = ControlPanelCommandKind::SetAutoConfirm;
    action = ar_control::kActionPickAutoConfirm;
  } else if (id == ar_control::kIdTfOn) {
    command.kind = ControlPanelCommandKind::SetTfOn;
    action = ar_control::kActionTfOn;
  } else if (id == ar_control::kIdTopicsShown) {
    command.kind = ControlPanelCommandKind::SetTopicsPanelShown;
    action = ar_control::kActionTopicsShown;
  } else if (id == ar_control::kIdTopicsFilter) {
    command.kind = ControlPanelCommandKind::SetTopicsFilter;
    action = ar_control::kActionTopicsFilter;
  } else if (ar_control::parse_slot_id(
      id, ar_control::kGroupIdPrefix, ar_control::kGroupSlots, slot))
  {
    command.kind = ControlPanelCommandKind::OpenGroup;
    command.slot = slot;
    command.from_list = false;
    action = ar_control::kActionGroupOpen;
  } else if (ar_control::parse_slot_id(
      id, ar_control::kSubGroupIdPrefix, ar_control::kListSlots, slot))
  {
    command.kind = ControlPanelCommandKind::OpenGroup;
    command.slot = slot;
    command.from_list = true;
    action = ar_control::kActionGroupOpenSub;
  } else if (id == ar_control::kIdGroupBack) {
    command.kind = ControlPanelCommandKind::GroupBack;
    action = ar_control::kActionGroupBack;
  } else if (ar_control::parse_slot_id(
      id, ar_control::kTopicIdPrefix, ar_control::kListSlots, slot))
  {
    command.kind = ControlPanelCommandKind::SetTopicOn;
    command.slot = slot;
    action = ar_control::kActionTopicToggle;
  } else if (ar_control::parse_slot_id(
      id, ar_control::kTopicWritableIdPrefix, ar_control::kListSlots, slot))
  {
    command.kind = ControlPanelCommandKind::SetTopicWritable;
    command.slot = slot;
    action = ar_control::kActionTopicWritable;
  } else if (page_widget_ids().count(id) != 0) {
    return refuse("control '" + id + "' has no action");
  } else {
    return refuse("unknown control '" + printable(id) + "'");
  }

  // The widget's own action wins. A frame that names another one is refused: a page must not
  // be able to turn one widget into another by relabelling it.
  if (!control.action.empty() && control.action != action) {
    return refuse(
      "control '" + id + "' declares action '" + action + "' but the event named '" +
      printable(control.action) + "'");
  }

  const UiValue & value = control.value;
  switch (command.kind) {
    case ControlPanelCommandKind::SetTab:
      if (!value.is_string() || !control_tab_from_string(value.as_string(), command.tab)) {
        return refuse("not a tab: '" + describe(value) + "'");
      }
      break;
    case ControlPanelCommandKind::PageStep:
      if (value.is_string() && value.as_string() == "prev") {
        command.page_step = -1;
      } else if (value.is_string() && value.as_string() == "next") {
        command.page_step = 1;
      } else {
        return refuse("not a page step: '" + describe(value) + "'");
      }
      // The widget names the direction too; a frame that says the other one is not believed.
      if ((id == ar_control::kIdPagePrev) != (command.page_step < 0)) {
        return refuse("not a page step: '" + describe(value) + "'");
      }
      break;
    case ControlPanelCommandKind::SetToolView:
      if (!value.is_string() || !tool_view_from_string(value.as_string(), command.tool_view)) {
        return refuse("not a tool view: '" + describe(value) + "'");
      }
      break;
    case ControlPanelCommandKind::ArmTool:
      if (value.is_string() && value.as_string() == "armed") {
        command.on = true;
      } else if (value.is_string() && value.as_string() == "off") {
        command.on = false;
      } else {
        return refuse("not a pick arming: '" + describe(value) + "'");
      }
      break;
    case ControlPanelCommandKind::SetPanelOn:
      if (!value.is_bool()) {
        return refuse("a panel switch needs on or off");
      }
      command.on = value.as_bool();
      break;
    case ControlPanelCommandKind::SetToolOn:
      if (!value.is_bool()) {
        return refuse("a tool switch needs on or off");
      }
      command.on = value.as_bool();
      break;
    case ControlPanelCommandKind::SetPickTopic:
      if (!value.is_bool()) {
        return refuse("a topic switch needs on or off");
      }
      command.on = value.as_bool();
      break;
    case ControlPanelCommandKind::SetTopicOn:
      if (!value.is_bool()) {
        return refuse("a topic switch needs on or off");
      }
      command.on = value.as_bool();
      break;
    case ControlPanelCommandKind::SetAutoConfirm:
      if (!value.is_bool()) {
        return refuse("an auto-confirm switch needs on or off");
      }
      command.on = value.as_bool();
      break;
    case ControlPanelCommandKind::SetTopicWritable:
      if (!value.is_bool()) {
        return refuse("a writable switch needs on or off");
      }
      command.on = value.as_bool();
      break;
    case ControlPanelCommandKind::SetTfOn:
      if (!value.is_bool()) {
        return refuse("a TF switch needs on or off");
      }
      command.on = value.as_bool();
      break;
    case ControlPanelCommandKind::SetTopicsPanelShown:
      if (!value.is_bool()) {
        return refuse("a Topics panel switch needs on or off");
      }
      command.on = value.as_bool();
      break;
    case ControlPanelCommandKind::SetTopicsFilter:
      if (!value.is_string() || !topics_filter_from_string(value.as_string(), command.filter)) {
        return refuse("not a topic filter: '" + describe(value) + "'");
      }
      break;
    case ControlPanelCommandKind::SetArCopySize:
      // The words of the setting, exactly: the choice sends one of the two it offers.
      if (!value.is_string()) {
        return refuse("not a Qt panel size: '" + describe(value) + "'");
      }
      if (value.as_string() == to_string(ArCopySize::Enlarged)) {
        command.ar_copy_size = ArCopySize::Enlarged;
      } else if (value.as_string() == to_string(ArCopySize::Native)) {
        command.ar_copy_size = ArCopySize::Native;
      } else {
        return refuse("not a Qt panel size: '" + describe(value) + "'");
      }
      break;
    case ControlPanelCommandKind::SetPickMode:
    case ControlPanelCommandKind::ConfirmPick:
    case ControlPanelCommandKind::CancelPick:
    case ControlPanelCommandKind::OpenTool:
    case ControlPanelCommandKind::ToolBack:
    case ControlPanelCommandKind::OpenGroup:
    case ControlPanelCommandKind::GroupBack:
    case ControlPanelCommandKind::None:
      break;
  }

  ControlPanelRouting routing;
  routing.ok = true;
  routing.command = command;
  return routing;
}

}  // namespace qar_rviz_streaming
