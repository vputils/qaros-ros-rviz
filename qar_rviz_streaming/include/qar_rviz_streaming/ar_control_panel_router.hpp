// Copyright 2026 QuaternAR
// SPDX-License-Identifier: MIT

#ifndef QAR_RVIZ_STREAMING__AR_CONTROL_PANEL_ROUTER_HPP_
#define QAR_RVIZ_STREAMING__AR_CONTROL_PANEL_ROUTER_HPP_

/// @file ar_control_panel_router.hpp
/// @brief One control event of the AR control page -> the command it means, or the reason it is
/// refused. Pure: no GUI toolkit, no ROS client library, no session.
///
/// A control frame comes from a browser in a headset, so nothing in it is trusted. The router
/// checks what it can check without the panel's state: the widget id must be one of the page's
/// widgets that has an action, the action the frame names must be the one the widget declares
/// (a frame cannot turn one widget into another), and the value must have the type that the
/// widget sends. Whether a slot holds something, whether a QarOS session exists and whether a
/// list changed under the press are checks of the host, which knows the state.
///
/// The router is the counterpart of the page model in ar_control_panel_model.hpp: every widget
/// of the page that has an action is accepted here, and nothing else is.

#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>

#include "qar_ui_model/ui_protocol.hpp"

#include "qar_rviz_streaming/ar_control_panel_view.hpp"
#include "qar_rviz_streaming/ar_copy_scale.hpp"

namespace qar_rviz_streaming
{

/// The pick modes that the page offers, one for each tool with controls. A mode that only the
/// desktop can arm is not among them.
enum class ArPickMode : std::uint8_t { Off = 0, Point, NavGoal, InitialPose };
const char * to_string(ArPickMode mode);  ///< "off", "point", "nav_goal", "initial_pose"
/// @return false (and @p out unchanged) unless @p text is exactly one of the four words.
bool ar_pick_mode_from_string(std::string_view text, ArPickMode & out);

enum class ControlPanelCommandKind : std::uint8_t
{
  None = 0,
  SetPickMode,  ///< Off: disarm the pick mode
  ConfirmPick,  ///< publish the pending pick
  CancelPick,   ///< drop the pending pick
  SetPanelOn,   ///< show or hide one panel of the desktop in AR
  SetToolOn,    ///< show or hide the AR panel of one AR tool
  SetPickTopic,  ///< a topic switch of the opened tool's pick mode (plan_pick_topic_switch)
  SetArCopySize,  ///< the size of the AR copies of the Qt panels: enlarged or native
  SetTab,        ///< show the tab Panels, Tools or Topics (a view command)
  PageStep,      ///< the previous or the next page of the list on show (a view command)
  OpenTool,      ///< open the tool of a slot of the grid (a view command)
  ToolBack,      ///< back to the grid of tools (a view command)
  SetToolView,   ///< Controls, Text or Animation of the opened tool (a view command)
  ArmTool,       ///< arm or disarm the pick mode of the opened tool
  SetTfOn,       ///< the TF tree tab of the Topics panel on or off
  SetTopicsPanelShown,  ///< show or hide the Topics panel
  SetTopicsFilter,      ///< All, With a view or Chosen (a view command)
  OpenGroup,     ///< open the group of a slot of the chooser (a view command)
  GroupBack,     ///< one level up in the chooser (a view command)
  SetTopicOn,    ///< put a topic into the Topics panel or take it out
  SetAutoConfirm,    ///< publish a pick at once (on) or after Confirm (off)
  SetTopicWritable   ///< give a topic its writable view (on) or its read-only view (off)
};
/// "none", "set_pick_mode", "confirm_pick", "cancel_pick", "set_panel_on", "set_tool_on",
/// "set_pick_topic", "set_ar_copy_size", "set_tab", "page_step", "open_tool", "tool_back",
/// "set_tool_view", "arm_tool", "set_tf_on", "set_topics_panel_shown", "set_topics_filter",
/// "open_group", "group_back", "set_topic_on", "set_auto_confirm", "set_topic_writable"
const char * to_string(ControlPanelCommandKind kind);

struct ControlPanelCommand
{
  ControlPanelCommandKind kind = ControlPanelCommandKind::None;
  ArPickMode pick_mode = ArPickMode::Off;  ///< SetPickMode
  /// SetPanelOn, SetToolOn, SetPickTopic, OpenTool, OpenGroup, SetTopicOn, SetTopicWritable
  std::size_t slot = 0;
  /// SetPanelOn, SetToolOn, SetPickTopic, ArmTool, SetTfOn, SetTopicsPanelShown, SetTopicOn,
  /// SetAutoConfirm, SetTopicWritable
  bool on = false;
  ArCopySize ar_copy_size = ArCopySize::Enlarged;  ///< SetArCopySize
  ControlTab tab = ControlTab::Panels;             ///< SetTab
  int page_step = 0;                               ///< PageStep: -1 or +1
  ToolView tool_view = ToolView::Text;             ///< SetToolView
  TopicsFilter filter = TopicsFilter::All;         ///< SetTopicsFilter
  /// OpenGroup: true for a group inside the list of a group (slot of the entries), false for
  /// a group of the first level (slot of the groups).
  bool from_list = false;
};

struct ControlPanelRouting
{
  bool ok = false;
  std::string error;            ///< verbatim into PanelSession::ack(event, false, error)
  ControlPanelCommand command;  ///< valid when ok
};

/// @brief Checks widget id, declared action and value type of one control event.
///
/// Refusals, in the order they are checked:
///  * "control event names no widget";
///  * "unknown control '<id>'" for an id that is no widget of the page, and "control '<id>' has no
///    action" for a widget that only shows something;
///  * "control '<id>' declares action '<a>' but the event named '<b>'" when the frame names
///    another action (a frame that names none is read as the declared one);
///  * "not a pick arming: '<v>'", "not a tab: '<v>'", "not a page step: '<v>'", "not a tool view:
///    '<v>'", "not a topic filter: '<v>'", "a panel switch needs on or off", "a tool switch needs
///    on or off", "a topic switch needs on or off", "a TF switch needs on or off", "a Topics panel
///    switch needs on or off", "an auto-confirm switch needs on or off", "a writable switch needs
///    on or off" and "not a Qt panel size: '<v>'" for a wrong value.
/// A value that is echoed into a refusal is cut and made printable.
ControlPanelRouting route_control_panel_event(const qar_ui_model::ControlBody & control);

/// SetPanelOn, SetToolOn, SetTfOn, SetTopicsPanelShown, SetTopicOn and SetTopicWritable may call
/// QarOS or change what the Topics panel holds and run on the next render tick; the others run at
/// once (SetAutoConfirm sets a flag of the pick and a setting).
bool control_command_is_deferred(ControlPanelCommandKind kind);

/// What the host knows when a topic switch of the page is pressed. The switches of a pick tool's
/// page are the topics of that tool's own mode, whichever mode is armed.
struct PickTopicSwitchFacts
{
  /// The mode of the tool open on the page that sent the press; Off when no tool with a pick mode
  /// is open (the press then means the armed mode, as on a page of the grid).
  ArPickMode tool_mode = ArPickMode::Off;
  ArPickMode armed_mode = ArPickMode::Off;  ///< the pick mode of the page that is armed now
  bool armed_other = false;                 ///< the desktop armed a mode the page does not offer
  bool pick_pending = false;                ///< a pick of the armed mode waits for Confirm
  std::size_t option_count = 0;             ///< the topics the snapshot held for the mode
  std::size_t chosen_index = 0;             ///< the index of the topic in force among them
};

/// What the host does for one press on a topic switch.
struct PickTopicSwitchPlan
{
  bool ok = false;
  std::string error;           ///< the refusal when not ok
  ArPickMode mode = ArPickMode::Off;  ///< the mode whose topic is meant
  std::size_t option = 0;      ///< the index of the topic among the options of the mode
  bool set_topic = false;      ///< choose the topic (false: it is in force already)
  bool arm = false;            ///< arm @ref mode after the topic is set
  /// The pick mode of the page that the arming ends, so that its switch goes off; Off = none.
  ArPickMode disarm = ArPickMode::Off;
  /// The arming also ends a mode that only the desktop offers.
  bool disarm_desktop_mode = false;
  /// Nothing changes; the page is told the real state again (a switch is never turned off by
  /// pressing it, the topic is chosen by turning another one on).
  bool resync = false;
};

/// @brief Decides what a press on topic switch @p slot means; @p on is the value the switch sent.
///
///  * Turning a switch on in the page of a tool that is not armed arms that tool with that topic
///    and ends the mode that was armed (@ref PickTopicSwitchPlan::disarm).
///  * Turning a switch on in the page of the armed tool only chooses its topic (no arming).
///  * Turning a switch off changes nothing and asks for a resync.
///
/// Refusals: "Open a tool with a pick mode first" (no mode is meant), "No topic in this slot"
/// (the slot holds no option) and "Confirm or Cancel the waiting pick first" (turning on a switch
/// of a tool that is not armed while another pick waits: the pick would be dropped silently).
/// The host's own checks (the connection, a paused picture) come before the plan is carried out.
PickTopicSwitchPlan plan_pick_topic_switch(
  const PickTopicSwitchFacts & facts, std::size_t slot, bool on);

/// @brief The refusal of the `Armed` switch of the tool open on the page, or an empty string when
/// the press may go on. @p facts holds the tool's mode (tool_mode) and what is armed now.
///
/// Arming a tool that is not the armed one ends the armed mode, and with it a pick that waits: the
/// press is refused with "Confirm or Cancel the waiting pick first", as the topic switches of the
/// same page are. Arming the tool that is armed already is never refused here. The host's own
/// checks (the connection, a paused picture) come after this one.
std::string pick_arm_refusal(const PickTopicSwitchFacts & facts);

/// What the host knows when the `Auto-confirm` switch is pressed.
struct AutoConfirmFacts
{
  bool pick_pending = false;          ///< a pick waits for Confirm
  bool environment_decides = false;   ///< QAR_PANEL_PICK_AUTO_CONFIRM is set and acceptable
};

/// @brief The refusal of a press on the `Auto-confirm` switch, or an empty string when the press
/// may go on. @p on is the value the switch sent.
///
///  * the environment decides the setting: "Auto-confirm is set by the environment" (the edit
///    would not be kept, and the switch must keep showing the value in force);
///  * turning it on while a pick waits: "Confirm or Cancel the waiting pick first" (the waiting
///    pick would stay unpublished: it was made under the other rule);
///  * turning it off is never refused otherwise.
/// A press that is refused is answered with a resync of the page. The host's own checks (the
/// connection) are not part of this one: the switch only sets a flag of the pick and a setting.
std::string auto_confirm_refusal(const AutoConfirmFacts & facts, bool on);

/// What the host knows about the topic of a list slot when its `Writable` switch is pressed.
struct TopicWritableFacts
{
  bool is_topic = false;   ///< the slot holds a topic (not a group)
  bool can_write = false;  ///< the topic is of a type that has a writable view
  bool chosen = false;     ///< the topic is in the Topics panel
  bool writable = false;   ///< ... and has its writable view
};

/// What the host does for a press on a `Writable` switch.
enum class TopicWritableAction : std::uint8_t
{
  None = 0,       ///< nothing changes (the page is told the real state again)
  AddWritable,    ///< put the topic into the Topics panel with its writable view
  MakeWritable,   ///< the topic is in the panel with its read-only view: give it the writable one
  MakeReadOnly    ///< the topic is in the panel with its writable view: give it the read-only one
};

struct TopicWritablePlan
{
  bool ok = false;
  std::string error;  ///< the refusal when not ok
  TopicWritableAction action = TopicWritableAction::None;
  /// The press changes nothing; the page is told the real state again (the switch of a topic that
  /// is not in the panel is never "turned off": there is nothing to turn off).
  bool resync = false;
};

/// @brief Decides what a press on the `Writable` switch of a topic means; @p on is the value the
/// switch sent.
///
///  * on, the topic is not in the panel: AddWritable;
///  * on, in the panel read-only: MakeWritable; on, in the panel writable already: nothing;
///  * off, in the panel writable: MakeReadOnly; off otherwise: nothing;
///  * a slot that holds no topic, or a topic of a type without a writable view
///    (@ref TopicWritableFacts::can_write): refused, "No topic in this slot" and "This topic has
///    no writable view".
/// Turning a topic on with its own switch is unchanged: the topic is added with the view that the
/// rule of its type gives (writable for a Bool, Twist or TwistStamped), and its `Writable` switch
/// then shows that view.
TopicWritablePlan plan_topic_writable(const TopicWritableFacts & facts, bool on);

}  // namespace qar_rviz_streaming

#endif  // QAR_RVIZ_STREAMING__AR_CONTROL_PANEL_ROUTER_HPP_
