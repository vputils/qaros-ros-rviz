// Copyright 2026 QuaternAR
// SPDX-License-Identifier: MIT

#include "qar_rviz_streaming/ar_control_panel_model.hpp"

#include <string>
#include <utility>

#include "qar_rviz_streaming/ar_control_panel_state.hpp"
#include "qar_rviz_streaming/ar_tool_help.hpp"

namespace qar_rviz_streaming
{
namespace
{

namespace widgets = qar_ui_model::widgets;
using qar_ui_model::ChoiceOption;
using qar_ui_model::StatusLevel;
using qar_ui_model::StatusRule;
using qar_ui_model::UiValue;
using qar_ui_model::Widget;

StatusRule rule(const char * word, StatusLevel level, const char * text)
{
  StatusRule out;
  out.equals = UiValue(word);
  out.level = level;
  out.text = text;
  return out;
}

/// A line of small text whose words come from the document.
Widget bound_text(const std::string & id, const std::string & path)
{
  return widgets::label(id, "").with_label_binding(path).with_compact();
}

/// A button of the page: one touch target high, with an acknowledgement-free press.
Widget press(const std::string & id, const char * text, const char * action)
{
  return widgets::button(id, text, action).with_compact();
}

Widget make_connection_widget()
{
  Widget light = widgets::status_light(
    ar_control::kIdConnection, ar_control::kPathConnection, "QarOS");
  light.with_compact()
  .with_rule(rule("live", StatusLevel::Ok, "Connected"))
  .with_rule(rule("connecting", StatusLevel::Warning, "Connecting"))
  .with_rule(rule("paused", StatusLevel::Warning, "Paused on the desktop"))
  .with_rule(rule("offline", StatusLevel::Stale, "Not connected"))
  .with_rule(rule("preview", StatusLevel::Neutral, "Offline preview"))
  .with_rule(rule("hub_lost", StatusLevel::Warning, "QAROS Hub not reachable"));
  return light;
}

/// The notice row: the pick strip while a mode is armed, else the standing or the error line. The
/// row keeps the height of one touch target whatever it holds.
Widget make_notice_row()
{
  Widget strip = widgets::row("cp_pick_strip");
  strip.with_visible_binding(ar_control::kPathPickArmed);
  strip.add(bound_text(ar_control::kIdPickStripCaption, ar_control::kPathPickStripCaption)
    .with_weight(7));
  strip.add(press(ar_control::kIdPickConfirm, "Confirm", ar_control::kActionPickConfirm)
    .with_enabled_binding(ar_control::kPathPickPending).with_weight(4));
  strip.add(press(ar_control::kIdPickCancel, "Cancel", ar_control::kActionPickCancel)
    .with_weight(3));
  strip.add(press(ar_control::kIdPickOff, "Off", ar_control::kActionPickOff).with_weight(2));

  Widget line = widgets::status_light(
    ar_control::kIdNoticeLine, ar_control::kPathNoticeLevel, "Notice");
  line.with_compact().with_detail_binding(ar_control::kPathNoticeText)
  .with_visible_binding(ar_control::kPathNoticeShow)
  .with_rule(rule("error", StatusLevel::Error, ""))
  .with_rule(rule("warning", StatusLevel::Warning, ""))
  .with_rule(rule("neutral", StatusLevel::Neutral, ""));

  Widget notice = widgets::column("cp_notice").with_min_rows(1);
  notice.add(std::move(strip)).add(std::move(line));
  return notice;
}

Widget make_tab_bar()
{
  Widget tabs = widgets::choice(
    ar_control::kIdTabs, ar_control::kPathViewTab, "Tab",
    {ChoiceOption{"Panels", UiValue("panels")}, ChoiceOption{"Tools", UiValue("tools")},
      ChoiceOption{"Topics", UiValue("topics")}});
  tabs.with_compact().with_action(ar_control::kActionTab);
  return tabs;
}

/// A column that the document shows while @p path holds @p word.
Widget shown_when(Widget column, const char * path, const char * word)
{
  column.with_visible_binding(path).with_visible_equals(UiValue(word));
  return column;
}

// --- Panels --------------------------------------------------------------------------------------

Widget make_panel_slot_widget(std::size_t slot)
{
  Widget toggle = widgets::toggle(
    ar_control::panel_toggle_id(slot), ar_control::panel_path(slot, "on"),
    "Panel " + std::to_string(slot + 1));
  toggle.with_label_binding(ar_control::panel_path(slot, "title"))
  .with_detail_binding(ar_control::panel_path(slot, "detail"))
  .with_visible_binding(ar_control::panel_path(slot, "show"))
  .with_action(ar_control::kActionPanelToggle)
  .with_compact();
  return toggle;
}

Widget make_panels_tab()
{
  Widget tab = shown_when(widgets::column("cp_tab_panels"), ar_control::kPathViewTab, "panels");
  for (std::size_t row = 0; row < ar_control::kPanelSlots / 2; ++row) {
    Widget pair = widgets::row("cp_prow_" + std::to_string(row)).with_cols(2);
    // A pair of slots is shown while its first slot is: no empty row takes a gap.
    pair.with_visible_binding(ar_control::panel_path(2 * row, "show"));
    pair.add(make_panel_slot_widget(2 * row)).add(make_panel_slot_widget(2 * row + 1));
    tab.add(std::move(pair));
  }
  tab.add(bound_text("cp_panels_empty", ar_control::kPathPanelsEmptyText)
    .with_visible_binding(ar_control::kPathPanelsEmptyShow));

  Widget size = widgets::choice(
    ar_control::kIdArCopySize, ar_control::kPathArCopySize, "Qt panels",
    {ChoiceOption{"Enlarged", UiValue("enlarged")}, ChoiceOption{"Native", UiValue("native")}});
  size.with_compact().with_weight(5).with_action(ar_control::kActionArCopySize);
  Widget size_row = widgets::row("cp_ar_row");
  size_row.add(widgets::label("cp_ar_label", "Qt panels").with_compact().with_weight(2));
  size_row.add(std::move(size));
  tab.add(std::move(size_row));
  return tab;
}

// --- Tools ---------------------------------------------------------------------------------------

Widget make_tool_slot_widget(std::size_t slot)
{
  Widget button = widgets::button(
    ar_control::tool_button_id(slot), "Tool " + std::to_string(slot + 1),
    ar_control::kActionToolOpen);
  button.with_label_binding(ar_control::tool_path(slot, "title"))
  .with_detail_binding(ar_control::tool_path(slot, "detail"))
  .with_active_binding(ar_control::tool_path(slot, "armed"))
  .with_visible_binding(ar_control::tool_path(slot, "show"))
  .with_compact();
  return button;
}

Widget make_pick_topic_slot_widget(std::size_t slot)
{
  Widget toggle = widgets::toggle(
    ar_control::pick_topic_toggle_id(slot), ar_control::pick_topic_path(slot, "on"),
    "Topic " + std::to_string(slot + 1));
  // Compact: the topic name stands inside the switch, so four switches fit two rows.
  toggle.with_label_binding(ar_control::pick_topic_path(slot, "title"))
  .with_visible_binding(ar_control::pick_topic_path(slot, "show"))
  .with_action(ar_control::kActionPickTopic)
  .with_compact();
  return toggle;
}

Widget make_tool_controls()
{
  Widget controls = shown_when(
    widgets::column("cp_tool_ctrl"), ar_control::kPathViewToolView, "controls");
  // The notice of another armed mode: title, line and hint are the three children the warn tone
  // styles (the big title, the line, the small hint).
  Widget other = widgets::column(ar_control::kIdPickOther);
  other.with_tone("warn").with_visible_binding(ar_control::kPathPickOtherShow);
  other.add(widgets::label(ar_control::kIdPickOtherTitle, "")
    .with_label_binding(ar_control::kPathPickOtherTitle));
  other.add(widgets::label(ar_control::kIdPickOtherLine, "")
    .with_label_binding(ar_control::kPathPickOtherLine));
  other.add(widgets::label(ar_control::kIdPickOtherHint, "")
    .with_label_binding(ar_control::kPathPickOtherHint));
  controls.add(std::move(other));
  // The choice Off | Armed and the switch "Auto-confirm" share one touch target row: with the
  // switch on, a pick is published at once and Confirm has nothing to confirm.
  Widget arm = widgets::choice(
    ar_control::kIdPickArm, ar_control::kPathToolArmed, "Pick",
    {ChoiceOption{"Off", UiValue("off")}, ChoiceOption{"Armed", UiValue("armed")}});
  arm.with_compact().with_weight(4).with_action(ar_control::kActionPickArm);
  Widget auto_confirm = widgets::toggle(
    ar_control::kIdPickAutoConfirm, ar_control::kPathPickAutoConfirm, "Auto-confirm");
  auto_confirm.with_weight(4).with_action(ar_control::kActionPickAutoConfirm).with_compact();
  Widget arm_row = widgets::row("cp_pick_arm_row");
  arm_row.add(std::move(arm)).add(std::move(auto_confirm));
  controls.add(std::move(arm_row));
  controls.add(bound_text("cp_pick_caption2", ar_control::kPathPickCaption));
  controls.add(
    widgets::value(ar_control::kIdPickTopic, ar_control::kPathPickTopic, "Publishes to")
    .with_visible_binding(ar_control::kPathPickTopicShow));
  for (std::size_t row = 0; row < ar_control::kPickTopicSlots / 2; ++row) {
    Widget pair = widgets::row("cp_pick_trow_" + std::to_string(row)).with_cols(2);
    pair.with_visible_binding(ar_control::pick_topic_path(2 * row, "show"));
    pair.add(make_pick_topic_slot_widget(2 * row)).add(make_pick_topic_slot_widget(2 * row + 1));
    controls.add(std::move(pair));
  }
  // One line of small text, "More topics on the desktop: <n>", not a readout of its own.
  controls.add(
    widgets::value(
      ar_control::kIdMoreTopics, ar_control::kPathMoreTopics, "More topics on the desktop:")
    .with_visible_binding(ar_control::kPathMoreTopicsShow)
    .with_compact());
  return controls;
}

Widget make_tool_text()
{
  Widget text = shown_when(widgets::column("cp_tool_text"), ar_control::kPathViewToolView, "text");
  for (std::size_t line = 0; line < ar_control::kHelpLines; ++line) {
    text.add(
      widgets::label("cp_help_" + std::to_string(line), "")
      .with_label_binding(ar_control::help_path('l', line))
      .with_visible_binding(ar_control::help_path('s', line)));
  }
  return text;
}

Widget make_tool_animations()
{
  Widget animations = shown_when(
    widgets::column("cp_tool_anim"), ar_control::kPathViewToolView, "animation");
  for (const std::string & id : tool_animation_ids()) {
    Widget box = shown_when(
      widgets::column("cp_animbox_" + id), ar_control::kPathToolAnim, id.c_str());
    box.add(make_tool_animation(id));
    if (id == "still") {
      // The still picture of a tool of a plugin has no steps; its one line of text goes under it.
      box.add(bound_text("cp_help_still", ar_control::help_path('l', 0)));
    }
    animations.add(std::move(box));
  }
  return animations;
}

Widget make_tool_head()
{
  Widget head = widgets::row("cp_tool_head");
  head.add(press(ar_control::kIdToolBack, "<", ar_control::kActionToolBack).with_weight(1));
  head.add(widgets::label("cp_tool_name", "").with_label_binding(ar_control::kPathToolName)
    .with_weight(3));
  Widget with_controls = widgets::choice(
    ar_control::kIdToolViewWithControls, ar_control::kPathViewToolView, "View",
    {ChoiceOption{"Controls", UiValue("controls")}, ChoiceOption{"Text", UiValue("text")},
      ChoiceOption{"Animation", UiValue("animation")}});
  with_controls.with_compact().with_weight(7).with_action(ar_control::kActionToolView)
  .with_visible_binding(ar_control::kPathToolHasControls);
  Widget help_only = widgets::choice(
    ar_control::kIdToolViewHelpOnly, ar_control::kPathViewToolView, "View",
    {ChoiceOption{"Text", UiValue("text")}, ChoiceOption{"Animation", UiValue("animation")}});
  help_only.with_compact().with_weight(5).with_action(ar_control::kActionToolView)
  .with_visible_binding(ar_control::kPathToolHelpOnly);
  head.add(std::move(with_controls)).add(std::move(help_only));
  return head;
}

Widget make_tools_tab()
{
  Widget tab = shown_when(widgets::column("cp_tab_tools"), ar_control::kPathViewTab, "tools");
  Widget grid = shown_when(
    widgets::column("cp_tools_grid"), ar_control::kPathViewToolsLevel, "grid");
  for (std::size_t row = 0; row < ar_control::kToolSlots / 2; ++row) {
    Widget pair = widgets::row("cp_trow_" + std::to_string(row)).with_cols(2);
    pair.with_visible_binding(ar_control::tool_path(2 * row, "show"));
    pair.add(make_tool_slot_widget(2 * row)).add(make_tool_slot_widget(2 * row + 1));
    grid.add(std::move(pair));
  }
  grid.add(bound_text("cp_tools_empty", ar_control::kPathToolsEmptyText)
    .with_visible_binding(ar_control::kPathToolsEmptyShow));
  tab.add(std::move(grid));

  Widget one = shown_when(widgets::column("cp_tool_one"), ar_control::kPathViewToolsLevel, "one");
  one.add(make_tool_head());
  one.add(make_tool_controls());
  one.add(make_tool_text());
  one.add(make_tool_animations());
  tab.add(std::move(one));
  return tab;
}

// --- Topics --------------------------------------------------------------------------------------

Widget make_group_slot_widget(std::size_t slot)
{
  Widget button = widgets::button(
    ar_control::group_button_id(slot), "Group " + std::to_string(slot + 1),
    ar_control::kActionGroupOpen);
  button.with_label_binding(ar_control::group_path(slot, "title"))
  .with_detail_binding(ar_control::group_path(slot, "detail"))
  .with_visible_binding(ar_control::group_path(slot, "show"))
  .with_compact();
  return button;
}

Widget make_topics_groups()
{
  Widget groups = shown_when(
    widgets::column("cp_topics_groups"), ar_control::kPathViewTopicsLevel, "groups");
  Widget switches = widgets::row("cp_topics_row").with_cols(2);
  switches.add(
    widgets::toggle(ar_control::kIdTfOn, ar_control::kPathTfOn, "TF tree")
    .with_action(ar_control::kActionTfOn).with_compact());
  switches.add(
    widgets::toggle(ar_control::kIdTopicsShown, ar_control::kPathTopicsPanelOn, "Topics panel")
    .with_detail_binding(ar_control::kPathTopicsPanelDetail)
    .with_action(ar_control::kActionTopicsShown).with_compact());
  groups.add(std::move(switches));

  Widget filter = widgets::choice(
    ar_control::kIdTopicsFilter, ar_control::kPathViewTopicsFilter, "Show",
    {ChoiceOption{"All", UiValue("all")}, ChoiceOption{"With a view", UiValue("view")},
      ChoiceOption{"Chosen", UiValue("chosen")}});
  filter.with_compact().with_weight(5).with_action(ar_control::kActionTopicsFilter);
  Widget filter_row = widgets::row("cp_filter_row");
  filter_row.add(widgets::label("cp_filter_label", "Show").with_compact().with_weight(1));
  filter_row.add(std::move(filter));
  groups.add(std::move(filter_row));

  for (std::size_t row = 0; row < ar_control::kGroupSlots / 2; ++row) {
    Widget pair = widgets::row("cp_grow_" + std::to_string(row)).with_cols(2);
    pair.with_visible_binding(ar_control::group_path(2 * row, "show"));
    pair.add(make_group_slot_widget(2 * row)).add(make_group_slot_widget(2 * row + 1));
    groups.add(std::move(pair));
  }
  Widget empty = widgets::column("cp_topics_empty").with_visible_binding(
    ar_control::kPathTopicsEmptyShow);
  empty.add(widgets::label("cp_topics_empty_text", "")
    .with_label_binding(ar_control::kPathTopicsEmptyText));
  empty.add(bound_text("cp_topics_empty_detail", ar_control::kPathTopicsEmptyDetail));
  groups.add(std::move(empty));
  return groups;
}

Widget make_topics_list()
{
  Widget list = shown_when(
    widgets::column("cp_topics_list"), ar_control::kPathViewTopicsLevel, "list");
  Widget head = widgets::row("cp_list_head");
  head.add(press(ar_control::kIdGroupBack, "< Groups", ar_control::kActionGroupBack)
    .with_weight(2));
  head.add(widgets::label("cp_group_name", "").with_label_binding(ar_control::kPathListHeading)
    .with_weight(5));
  list.add(std::move(head));
  // One row for each entry: a group button, or a topic switch with its "Writable" switch beside it
  // (shown for the topics that have a writable view). The row is shown while its slot holds an
  // entry, so an empty slot takes no gap.
  for (std::size_t slot = 0; slot < ar_control::kListSlots; ++slot) {
    Widget sub = widgets::button(
      ar_control::sub_group_button_id(slot), "Group " + std::to_string(slot + 1),
      ar_control::kActionGroupOpenSub);
    sub.with_label_binding(ar_control::list_path(slot, "title"))
    .with_visible_binding(ar_control::list_path(slot, "is_group"))
    .with_weight(8)
    .with_compact();
    Widget topic = widgets::toggle(
      ar_control::topic_toggle_id(slot), ar_control::list_path(slot, "on"),
      "Topic " + std::to_string(slot + 1));
    topic.with_label_binding(ar_control::list_path(slot, "title"))
    .with_detail_binding(ar_control::list_path(slot, "detail"))
    .with_visible_binding(ar_control::list_path(slot, "is_topic"))
    .with_action(ar_control::kActionTopicToggle)
    .with_weight(5)
    .with_compact();
    Widget writable = widgets::toggle(
      ar_control::topic_writable_id(slot), ar_control::list_path(slot, "writable"), "Writable");
    writable.with_visible_binding(ar_control::list_path(slot, "can_write"))
    .with_action(ar_control::kActionTopicWritable)
    .with_weight(3)
    .with_compact();
    Widget entry = widgets::row("cp_lrow_" + std::to_string(slot));
    entry.with_visible_binding(ar_control::list_path(slot, "show"));
    entry.add(std::move(sub)).add(std::move(topic)).add(std::move(writable));
    list.add(std::move(entry));
  }
  return list;
}

Widget make_topics_tab()
{
  Widget tab = shown_when(widgets::column("cp_tab_topics"), ar_control::kPathViewTab, "topics");
  tab.add(make_topics_groups());
  tab.add(make_topics_list());
  return tab;
}

Widget make_footer()
{
  Widget footer = widgets::row("cp_footer").with_visible_binding(ar_control::kPathFooterShow);
  footer.add(press(ar_control::kIdPagePrev, "<", ar_control::kActionPage)
    .with_payload(UiValue("prev")).with_enabled_binding(ar_control::kPathFooterPrevOn)
    .with_weight(2));
  footer.add(bound_text("cp_page_text", ar_control::kPathFooterText).with_weight(5));
  footer.add(press(ar_control::kIdPageNext, ">", ar_control::kActionPage)
    .with_payload(UiValue("next")).with_enabled_binding(ar_control::kPathFooterNextOn)
    .with_weight(2));
  return footer;
}

}  // namespace

qar_ui_model::UiModel make_ar_control_page_model()
{
  qar_ui_model::UiModel model;
  model.root = widgets::panel(ar_control::kPanelId, ar_control::kPageTitle);

  Widget status = widgets::row("cp_status").with_cols(2);
  status.add(make_connection_widget());
  status.add(bound_text(ar_control::kIdAnswer, ar_control::kPathAnswer));
  model.root.add(std::move(status));
  model.root.add(make_notice_row());
  model.root.add(make_tab_bar());
  model.root.add(make_panels_tab());
  model.root.add(make_tools_tab());
  model.root.add(make_topics_tab());
  model.root.add(make_footer());

  model.initial_data = make_ar_control_initial_document();
  return model;
}

qar_ui_model::UiValue make_ar_control_initial_document()
{
  ArControlPanelState state;
  const ControlPanelSnapshot offline;  // Offline, nothing armed, nothing listed
  state.update(offline, ArControlPanelView{}, std::chrono::steady_clock::time_point{});
  return state.document();
}

}  // namespace qar_rviz_streaming
