// Copyright 2026 QuaternAR
// SPDX-License-Identifier: MIT

#ifndef QAR_RVIZ_STREAMING__AR_CONTROL_PANEL_MODEL_HPP_
#define QAR_RVIZ_STREAMING__AR_CONTROL_PANEL_MODEL_HPP_

/// @file ar_control_panel_model.hpp
/// @brief The page of the AR control panel: its widget ids, actions, document paths and the
/// model that carries them. Pure; standard library and qar_ui_model only.
///
/// The page is one fixed widget tree, rendered with the Overlay chrome (no title, the page chip in
/// the corner) at the design size of 840 x 840 design pixels. From the top it holds
///
///  1. the status row: the state of the QarOS connection and the answer to the last command;
///  2. the notice row, always one touch target high: while a pick mode is armed the pick strip
///     (caption, Confirm, Cancel, Off), otherwise a refusal, the last error or the standing
///     explanation of the connection state;
///  3. the tab bar: Panels, Tools, Topics;
///  4. the content of the tab on show, which is one of
///      * Panels: ten switches in two columns for the panels of the desktop that can be shown in
///        AR, and the choice between the enlarged and the native size of their AR copies;
///      * Tools: the grid of the tools of RViz's tool bar, or one tool with its controls (the
///        choice Off | Armed, the switch Auto-confirm beside it, the topic switches), its help
///        text or its help animation;
///      * Topics: the switches TF tree and Topics panel, the filter and the groups of the ROS
///        graph, or the topics of one group, each with a Writable switch beside it when its type
///        has a writable view;
///  5. the footer with the pager of the list on show.
///
/// A page cannot grow or shrink at run time: its model is fixed when the page is served and only
/// its data document changes. Tabs and levels are therefore containers that the document shows
/// or hides (`view.tab`, `view.tools_level`, ...), and a list is a fixed number of SLOTS. A slot
/// is a widget whose caption comes from the document (`label_binding`) and which is shown only
/// while the document says so (`visible_binding`). @ref ArControlPanelState decides what each
/// slot holds.
///
/// The ids and the action ids below are the contract between this page and
/// @ref route_control_panel_event.

#include <cstddef>
#include <string>

#include "qar_ui_model/ui_model.hpp"
#include "qar_ui_model/ui_value.hpp"

namespace qar_rviz_streaming
{
namespace ar_control
{

constexpr const char * kPanelId = "qar_control";   ///< root id == PanelSession::panel_id()
constexpr const char * kPageTitle = "QAR control";
constexpr std::size_t kPanelSlots = 10;     ///< switches of the Panels tab, two columns
constexpr std::size_t kToolSlots = 12;      ///< buttons of the grid of tools, two columns
constexpr std::size_t kGroupSlots = 8;      ///< buttons of the groups of the chooser
constexpr std::size_t kListSlots = 5;       ///< topics (or sub-groups) of one group
constexpr std::size_t kHelpLines = 4;       ///< lines of the help text of a tool
constexpr std::size_t kPickTopicSlots = 4;  ///< the topic switches of a pick tool

// Action ids.
constexpr const char * kActionPickConfirm = "cp.pick.confirm";
constexpr const char * kActionPickCancel = "cp.pick.cancel";
constexpr const char * kActionPickOff = "cp.pick.off";
constexpr const char * kActionPickArm = "cp.pick.arm";
constexpr const char * kActionPanelToggle = "cp.panel.toggle";
constexpr const char * kActionPickTopic = "cp.pick.topic";
constexpr const char * kActionArCopySize = "cp.ar_copy.size";
constexpr const char * kActionTab = "cp.tab";
constexpr const char * kActionPage = "cp.page";
constexpr const char * kActionToolOpen = "cp.tool.open";
constexpr const char * kActionToolBack = "cp.tool.back";
constexpr const char * kActionToolView = "cp.tool.view";
constexpr const char * kActionTfOn = "cp.tf.on";
constexpr const char * kActionTopicsShown = "cp.topics.shown";
constexpr const char * kActionTopicsFilter = "cp.topics.filter";
constexpr const char * kActionGroupOpen = "cp.group.open";
constexpr const char * kActionGroupOpenSub = "cp.group.open_sub";
constexpr const char * kActionGroupBack = "cp.group.back";
constexpr const char * kActionTopicToggle = "cp.topic.toggle";
constexpr const char * kActionPickAutoConfirm = "cp.pick.auto_confirm";
constexpr const char * kActionTopicWritable = "cp.topic.writable";

// Widget ids.
constexpr const char * kIdConnection = "cp_conn";
constexpr const char * kIdAnswer = "cp_answer";
constexpr const char * kIdPickStrip = "cp_pick_strip";
constexpr const char * kIdPickStripCaption = "cp_pick_caption";
constexpr const char * kIdPickConfirm = "cp_pick_confirm";
constexpr const char * kIdPickCancel = "cp_pick_cancel";
constexpr const char * kIdPickOff = "cp_pick_off";
constexpr const char * kIdNoticeLine = "cp_notice_line";
constexpr const char * kIdTabs = "cp_tabs";
constexpr const char * kIdArCopySize = "cp_ar_copy_size";  ///< the choice "Qt panels"
constexpr const char * kIdToolBack = "cp_tool_back";
constexpr const char * kIdToolViewWithControls = "cp_tool_view3";  ///< Controls | Text | Animation
constexpr const char * kIdToolViewHelpOnly = "cp_tool_view2";      ///< Text | Animation
constexpr const char * kIdPickArm = "cp_pick_arm";                  ///< Off | Armed
constexpr const char * kIdPickAutoConfirm = "cp_pick_auto";  ///< the switch "Auto-confirm"
constexpr const char * kIdPickOther = "cp_pick_other";  ///< the notice "<tool> is armed"
constexpr const char * kIdPickOtherTitle = "cp_pick_other_title";
constexpr const char * kIdPickOtherLine = "cp_pick_other_line";
constexpr const char * kIdPickOtherHint = "cp_pick_other_hint";
constexpr const char * kIdPickTopic = "cp_pick_topic";  ///< the line "Publishes to"
constexpr const char * kIdMoreTopics = "cp_more_topics";  ///< the line "More topics on the desktop"
constexpr const char * kIdTfOn = "cp_tf_on";
constexpr const char * kIdTopicsShown = "cp_topics_shown";
constexpr const char * kIdTopicsFilter = "cp_topics_filter";
constexpr const char * kIdGroupBack = "cp_group_back";
constexpr const char * kIdPagePrev = "cp_page_prev";
constexpr const char * kIdPageNext = "cp_page_next";
constexpr const char * kPanelIdPrefix = "cp_panel_";  ///< + slot: the switch of a panel
constexpr const char * kToolIdPrefix = "cp_tool_";    ///< + slot: the button of a tool
constexpr const char * kPickTopicIdPrefix = "cp_pick_topic_";  ///< + slot: a topic switch
constexpr const char * kGroupIdPrefix = "cp_group_";  ///< + slot: the button of a group
constexpr const char * kSubGroupIdPrefix = "cp_sub_";  ///< + slot: a sub-group in a list
constexpr const char * kTopicIdPrefix = "cp_topic_";   ///< + slot: the switch of a topic
constexpr const char * kTopicWritableIdPrefix = "cp_topicw_";  ///< + slot: its "Writable" switch
constexpr const char * kAnimationIdPrefix = "cp_anim_";  ///< + animation id: one animation

// Paths into the data document.
constexpr const char * kPathConnection = "status.connection";
constexpr const char * kPathAnswer = "status.answer";
constexpr const char * kPathNoticeShow = "notice.show";
constexpr const char * kPathNoticeLevel = "notice.level";  ///< "error", "warning" or "neutral"
constexpr const char * kPathNoticeText = "notice.text";
constexpr const char * kPathViewTab = "view.tab";
constexpr const char * kPathViewToolsLevel = "view.tools_level";    ///< "grid" or "one"
constexpr const char * kPathViewToolView = "view.tool_view";
constexpr const char * kPathViewTopicsLevel = "view.topics_level";  ///< "groups" or "list"
constexpr const char * kPathViewTopicsFilter = "view.topics_filter";
constexpr const char * kPathPickArmed = "pick.armed";
constexpr const char * kPathPickPending = "pick.pending";
constexpr const char * kPathPickAutoConfirm = "pick.auto_confirm";  ///< picks publish at once
constexpr const char * kPathPickStripCaption = "pick.strip_caption";
constexpr const char * kPathPickMode = "pick.mode";
constexpr const char * kPathPickCaption = "pick.caption";
constexpr const char * kPathPickOtherShow = "pick.other_show";    ///< another pick is armed
constexpr const char * kPathPickOtherTitle = "pick.other_title";  ///< "<tool> is armed"
constexpr const char * kPathPickOtherLine = "pick.other_line";
constexpr const char * kPathPickOtherHint = "pick.other_hint";
constexpr const char * kPathPickTopic = "pick.topic";           ///< "<topic> (<type>)"
constexpr const char * kPathPickTopicShow = "pick.topic_show";  ///< armed, and no switch is on
constexpr const char * kPathMoreTopics = "more.topics";           ///< how many topics did not fit
constexpr const char * kPathMoreTopicsShow = "more.topics_show";
constexpr const char * kPathArCopySize = "settings.ar_copy_size";  ///< "enlarged" or "native"
constexpr const char * kPathPanelsEmptyShow = "panels.empty_show";
constexpr const char * kPathPanelsEmptyText = "panels.empty_text";
constexpr const char * kPathToolsEmptyShow = "tools.empty_show";
constexpr const char * kPathToolsEmptyText = "tools.empty_text";
constexpr const char * kPathToolName = "tool.name";
constexpr const char * kPathToolHasControls = "tool.has_controls";
constexpr const char * kPathToolHelpOnly = "tool.help_only";
constexpr const char * kPathToolArmed = "tool.armed";  ///< "armed" or "off"
constexpr const char * kPathToolAnim = "tool.anim";    ///< the animation id of the opened tool
constexpr const char * kPathTfOn = "topics.tf_on";
constexpr const char * kPathTopicsPanelOn = "topics.panel_on";
constexpr const char * kPathTopicsPanelDetail = "topics.panel_detail";
constexpr const char * kPathTopicsEmptyShow = "topics.empty_show";
constexpr const char * kPathTopicsEmptyText = "topics.empty_text";
constexpr const char * kPathTopicsEmptyDetail = "topics.empty_detail";
constexpr const char * kPathListHeading = "list.heading";
constexpr const char * kPathFooterShow = "footer.show";
constexpr const char * kPathFooterText = "footer.text";
constexpr const char * kPathFooterPrevOn = "footer.prev_on";
constexpr const char * kPathFooterNextOn = "footer.next_on";

/// The caption of the pick strip and of the tool while no mode is armed.
constexpr const char * kCaptionPickOff = "Choose Armed, then aim in the scene";

/// The caption of the pick block after a change of the topic has dropped the waiting pick.
constexpr const char * kCaptionTopicDropped = "Topic changed: the waiting pick was dropped";

/// The standing texts of the notice row, one for each state of the connection that has one.
constexpr const char * kNoticeConnecting =
  "Connecting to QarOS: switches work when it is connected";
constexpr const char * kNoticePaused =
  "The 3D picture is paused: press Connect on the desktop to pick";
constexpr const char * kNoticeNoLiveSession =
  "AR panels and tools are switched in a live QarOS session";
constexpr const char * kNoticeHubLost = "RViz is joining the QAROS Hub again: nothing to do here";

/// The words of the refusals that the host and the view commands give (the page shows them as
/// "Refused: <reason>").
constexpr const char * kRefusalListChanged = "The list changed: press again";
constexpr const char * kRefusalNotConnectedYet = "Not connected yet";
constexpr const char * kRefusalPaused = "The 3D picture is paused";
constexpr const char * kRefusalHubLost = "QAROS Hub not reachable";
constexpr const char * kRefusalNoPickWaiting = "No pick is waiting";
constexpr const char * kRefusalConfirmFirst = "Confirm or Cancel the waiting pick first";
constexpr const char * kRefusalNoPickTool = "Open a tool with a pick mode first";
constexpr const char * kRefusalNoTopicInSlot = "No topic in this slot";
constexpr const char * kRefusalAutoConfirmFromEnvironment =
  "Auto-confirm is set by the environment";
constexpr const char * kRefusalNotWritable = "This topic has no writable view";

/// The key of RViz's standard "Displays" dock in the desktop's list of panels ("dock:" and the
/// title of the dock). The page has no switch for it: the AR copy of the Displays panel is an
/// entry of the list of its own (see @ref ArControlPanelState).
constexpr const char * kStandardDisplaysKey = "dock:Displays";

/// "cp_panel_<slot>"
inline std::string panel_toggle_id(std::size_t slot)
{
  return std::string(kPanelIdPrefix) + std::to_string(slot);
}

/// "cp_tool_<slot>"
inline std::string tool_button_id(std::size_t slot)
{
  return std::string(kToolIdPrefix) + std::to_string(slot);
}

/// "cp_pick_topic_<slot>"
inline std::string pick_topic_toggle_id(std::size_t slot)
{
  return std::string(kPickTopicIdPrefix) + std::to_string(slot);
}

/// "cp_group_<slot>"
inline std::string group_button_id(std::size_t slot)
{
  return std::string(kGroupIdPrefix) + std::to_string(slot);
}

/// "cp_sub_<slot>"
inline std::string sub_group_button_id(std::size_t slot)
{
  return std::string(kSubGroupIdPrefix) + std::to_string(slot);
}

/// "cp_topic_<slot>"
inline std::string topic_toggle_id(std::size_t slot)
{
  return std::string(kTopicIdPrefix) + std::to_string(slot);
}

/// "cp_topicw_<slot>"
inline std::string topic_writable_id(std::size_t slot)
{
  return std::string(kTopicWritableIdPrefix) + std::to_string(slot);
}

/// Reads the slot out of a widget id: @p prefix followed by the decimal number of a slot below
/// @p limit, written without a sign, a leading zero or anything after it.
/// @return false (and @p out_slot unchanged) for any other id.
inline bool parse_slot_id(
  const std::string & id, const char * prefix, std::size_t limit, std::size_t & out_slot)
{
  const std::string head(prefix);
  if (id.size() <= head.size() || id.compare(0, head.size(), head) != 0) {
    return false;
  }
  const std::string digits = id.substr(head.size());
  if (digits.size() > 6 || (digits.size() > 1 && digits[0] == '0')) {
    return false;
  }
  std::size_t slot = 0;
  for (const char c : digits) {
    if (c < '0' || c > '9') {
      return false;
    }
    slot = slot * 10 + static_cast<std::size_t>(c - '0');
  }
  if (slot >= limit) {
    return false;
  }
  out_slot = slot;
  return true;
}

/// "panels.s<slot>.<field>"; the fields are show, title, detail and on.
inline std::string panel_path(std::size_t slot, const char * field)
{
  return "panels.s" + std::to_string(slot) + "." + field;
}

/// "tools.s<slot>.<field>"; the fields are show, title, detail and armed.
inline std::string tool_path(std::size_t slot, const char * field)
{
  return "tools.s" + std::to_string(slot) + "." + field;
}

/// "pick.topics.s<slot>.<field>"; the fields are show, title and on.
inline std::string pick_topic_path(std::size_t slot, const char * field)
{
  return "pick.topics.s" + std::to_string(slot) + "." + field;
}

/// "groups.s<slot>.<field>"; the fields are show, title and detail.
inline std::string group_path(std::size_t slot, const char * field)
{
  return "groups.s" + std::to_string(slot) + "." + field;
}

/// "help.<field><line>": help.l<i> is the text of line i, help.s<i> whether it is shown.
inline std::string help_path(char field, std::size_t line)
{
  return std::string("help.") + field + std::to_string(line);
}

/// "list.s<slot>.<field>"; the fields are show, is_group, is_topic, title, detail, on, can_write
/// and writable.
inline std::string list_path(std::size_t slot, const char * field)
{
  return "list.s" + std::to_string(slot) + "." + field;
}

}  // namespace ar_control

/// The page; it validates without a schema. Its initial data is
/// @ref make_ar_control_initial_document, so a page that is served before the first state
/// update is not blank.
qar_ui_model::UiModel make_ar_control_page_model();

/// The document of a page that has not heard from the panel yet: the connection is "offline",
/// the view is the first page of the Panels tab, no pick is armed and every slot is hidden. It
/// is what @ref ArControlPanelState publishes first for a snapshot of an offline desktop and a
/// view of its defaults.
qar_ui_model::UiValue make_ar_control_initial_document();

}  // namespace qar_rviz_streaming

#endif  // QAR_RVIZ_STREAMING__AR_CONTROL_PANEL_MODEL_HPP_
