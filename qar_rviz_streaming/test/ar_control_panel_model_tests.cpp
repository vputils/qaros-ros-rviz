// Copyright 2026 QuaternAR
// SPDX-License-Identifier: MIT
//
// The model of the AR control page: every widget, its binding and its action, the slots of the
// lists, and that the page and its initial document agree about every path.

#include "qar_rviz_streaming/ar_control_panel_model.hpp"

#include <cstdint>
#include <iostream>
#include <set>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "qar_ui_model/ar_theme.hpp"
#include "qar_ui_model/html_renderer.hpp"
#include "qar_ui_model/page_metrics.hpp"
#include "qar_ui_model/type_description.hpp"

#include "qar_rviz_streaming/ar_control_panel_router.hpp"
#include "qar_rviz_streaming/ar_tool_help.hpp"

namespace
{

using qar_rviz_streaming::ControlPanelCommandKind;
using qar_rviz_streaming::make_ar_control_initial_document;
using qar_rviz_streaming::make_ar_control_page_model;
using qar_rviz_streaming::route_control_panel_event;
using qar_ui_model::UiModel;
using qar_ui_model::UiValue;
using qar_ui_model::Widget;
using qar_ui_model::WidgetType;
namespace ac = qar_rviz_streaming::ar_control;

const UiValue * document_value(const UiValue & document, const std::string & path)
{
  qar_ui_model::FieldPath parsed;
  std::string error;
  EXPECT_TRUE(qar_ui_model::FieldPath::parse(path, parsed, error)) << path << ": " << error;
  return qar_ui_model::get_path(document, parsed);
}

/// The dotted paths of the values that are not objects.
void collect_leaf_paths(
  const UiValue & value, const std::string & prefix, std::set<std::string> & out)
{
  if (!value.is_object()) {
    out.insert(prefix);
    return;
  }
  for (const qar_ui_model::UiObjectEntry & entry : value.entries()) {
    collect_leaf_paths(entry.value, prefix.empty() ? entry.key : prefix + "." + entry.key, out);
  }
}

/// Every path of the document that a widget of the page reads.
std::set<std::string> bound_paths(const UiModel & model)
{
  std::set<std::string> paths;
  qar_ui_model::walk_widgets(
    model.root, [&paths](const Widget & w, const Widget *, std::size_t) {
      for (const std::string * path : {&w.binding, &w.label_binding, &w.detail_binding,
          &w.active_binding, &w.indent_binding, &w.enabled_binding, &w.visible_binding})
      {
        if (!path->empty()) {
          paths.insert(*path);
        }
      }
      return qar_ui_model::WalkControl::Continue;
    });
  return paths;
}

const Widget & widget_of(const UiModel & model, const std::string & id)
{
  const Widget * found = model.find(id);
  EXPECT_NE(found, nullptr) << "no widget " << id;
  static const Widget kNone;
  return found != nullptr ? *found : kNone;
}

std::vector<std::string> child_ids(const Widget & w)
{
  std::vector<std::string> ids;
  for (const Widget & child : w.children) {
    ids.push_back(child.id);
  }
  return ids;
}

}  // namespace

TEST(ArControlPageModel, ValidatesWithNeitherErrorNorWarning)
{
  const UiModel model = make_ar_control_page_model();
  const std::vector<qar_ui_model::UiProblem> problems = qar_ui_model::validate(model);
  for (const qar_ui_model::UiProblem & problem : problems) {
    ADD_FAILURE() << qar_ui_model::to_string(problem.severity) << " " << problem.widget_id << ": "
                  << problem.message;
  }
  EXPECT_TRUE(problems.empty());

  EXPECT_EQ(model.root.type, WidgetType::Panel);
  EXPECT_EQ(model.root.id, ac::kPanelId);
  EXPECT_EQ(model.root.id, "qar_control");
  EXPECT_EQ(model.root.label, ac::kPageTitle);
  EXPECT_TRUE(model.root.description.empty()) << "no subtitle: the Overlay chrome has none";

  // The model survives its own wire form.
  UiModel parsed;
  std::string error;
  ASSERT_TRUE(qar_ui_model::from_value(qar_ui_model::to_value(model), parsed, error)) << error;
  EXPECT_EQ(qar_ui_model::to_value(parsed), qar_ui_model::to_value(model));
  EXPECT_TRUE(qar_ui_model::is_valid(qar_ui_model::validate(parsed)));
}

TEST(ArControlPageModel, TheTopLevelIsStatusNoticeTabsThreeTabsAndTheFooter)
{
  const UiModel model = make_ar_control_page_model();
  EXPECT_EQ(
    child_ids(model.root),
    (std::vector<std::string>{"cp_status", "cp_notice", "cp_tabs", "cp_tab_panels", "cp_tab_tools",
      "cp_tab_topics", "cp_footer"}));

  // The tabs are containers that the document shows while the tab choice holds their word.
  for (const char * tab : {"panels", "tools", "topics"}) {
    const Widget & column = widget_of(model, std::string("cp_tab_") + tab);
    EXPECT_EQ(column.type, WidgetType::Column);
    EXPECT_EQ(column.visible_binding, ac::kPathViewTab);
    EXPECT_EQ(column.visible_equals, UiValue(tab));
  }
  const Widget & tabs = widget_of(model, "cp_tabs");
  EXPECT_EQ(tabs.type, WidgetType::Choice);
  EXPECT_EQ(tabs.binding, ac::kPathViewTab);
  EXPECT_EQ(tabs.action, ac::kActionTab);
  EXPECT_TRUE(tabs.compact);
  ASSERT_EQ(tabs.choices.size(), 3u);
  EXPECT_EQ(tabs.choices[0].label, "Panels");
  EXPECT_EQ(tabs.choices[0].value, UiValue("panels"));
  EXPECT_EQ(tabs.choices[1].label, "Tools");
  EXPECT_EQ(tabs.choices[2].label, "Topics");
  EXPECT_EQ(tabs.choices[2].value, UiValue("topics"));
}

TEST(ArControlPageModel, TheStatusRowHoldsTheConnectionAndTheAnswer)
{
  const UiModel model = make_ar_control_page_model();
  const Widget & row = widget_of(model, "cp_status");
  EXPECT_EQ(row.type, WidgetType::Row);
  EXPECT_EQ(row.cols, 2);
  EXPECT_EQ(child_ids(row), (std::vector<std::string>{"cp_conn", "cp_answer"}));
  const Widget & light = widget_of(model, ac::kIdConnection);
  EXPECT_EQ(light.type, WidgetType::StatusLight);
  EXPECT_EQ(light.binding, ac::kPathConnection);
  EXPECT_TRUE(light.compact);
  struct Expected
  {
    const char * word;
    qar_ui_model::StatusLevel level;
    const char * text;
  };
  using qar_ui_model::StatusLevel;
  const Expected expected[] = {
    {"live", StatusLevel::Ok, "Connected"},
    {"connecting", StatusLevel::Warning, "Connecting"},
    {"paused", StatusLevel::Warning, "Paused on the desktop"},
    {"offline", StatusLevel::Stale, "Not connected"},
    {"preview", StatusLevel::Neutral, "Offline preview"},
    {"hub_lost", StatusLevel::Warning, "QAROS Hub not reachable"}};
  ASSERT_EQ(light.rules.size(), 6u);
  for (std::size_t i = 0; i < 6; ++i) {
    EXPECT_EQ(light.rules[i].equals, UiValue(expected[i].word)) << i;
    EXPECT_EQ(light.rules[i].level, expected[i].level) << i;
    EXPECT_EQ(light.rules[i].text, expected[i].text) << i;
  }
  const Widget & answer = widget_of(model, ac::kIdAnswer);
  EXPECT_EQ(answer.type, WidgetType::Label);
  EXPECT_EQ(answer.label_binding, ac::kPathAnswer);
}

TEST(ArControlPageModel, TheNoticeRowKeepsOneTouchTargetAndHoldsThePickStripOrTheLine)
{
  const UiModel model = make_ar_control_page_model();
  const Widget & notice = widget_of(model, "cp_notice");
  EXPECT_EQ(notice.type, WidgetType::Column);
  EXPECT_EQ(notice.min_rows, 1);
  EXPECT_EQ(child_ids(notice), (std::vector<std::string>{"cp_pick_strip", "cp_notice_line"}));

  const Widget & strip = widget_of(model, "cp_pick_strip");
  EXPECT_EQ(strip.type, WidgetType::Row);
  EXPECT_EQ(strip.visible_binding, ac::kPathPickArmed);
  EXPECT_EQ(
    child_ids(strip),
    (std::vector<std::string>{"cp_pick_caption", "cp_pick_confirm", "cp_pick_cancel",
      "cp_pick_off"}));
  const Widget & caption = widget_of(model, "cp_pick_caption");
  EXPECT_EQ(caption.label_binding, ac::kPathPickStripCaption);
  EXPECT_EQ(caption.weight, 7);
  const Widget & confirm = widget_of(model, ac::kIdPickConfirm);
  EXPECT_EQ(confirm.label, "Confirm");
  EXPECT_EQ(confirm.action, ac::kActionPickConfirm);
  EXPECT_EQ(confirm.enabled_binding, ac::kPathPickPending);
  EXPECT_EQ(confirm.weight, 4);
  EXPECT_EQ(widget_of(model, ac::kIdPickCancel).label, "Cancel");
  EXPECT_EQ(widget_of(model, ac::kIdPickCancel).weight, 3);
  EXPECT_EQ(widget_of(model, ac::kIdPickOff).label, "Off");
  EXPECT_EQ(widget_of(model, ac::kIdPickOff).action, ac::kActionPickOff);
  EXPECT_EQ(widget_of(model, ac::kIdPickOff).weight, 2);
  for (const Widget & child : strip.children) {
    EXPECT_TRUE(child.compact) << child.id;
  }

  const Widget & line = widget_of(model, ac::kIdNoticeLine);
  EXPECT_EQ(line.type, WidgetType::StatusLight);
  EXPECT_EQ(line.binding, ac::kPathNoticeLevel);
  EXPECT_EQ(line.detail_binding, ac::kPathNoticeText);
  EXPECT_EQ(line.visible_binding, ac::kPathNoticeShow);
  EXPECT_EQ(line.rules.size(), 3u);
}

TEST(ArControlPageModel, ThePanelsTabHasTenSwitchesInFiveRowsOfTwoAndTheQtPanelSizeChoice)
{
  const UiModel model = make_ar_control_page_model();
  const Widget & tab = widget_of(model, "cp_tab_panels");
  ASSERT_EQ(tab.children.size(), 5u + 1u + 1u);
  for (std::size_t row = 0; row < 5; ++row) {
    const Widget & pair = tab.children[row];
    EXPECT_EQ(pair.id, "cp_prow_" + std::to_string(row));
    EXPECT_EQ(pair.cols, 2);
    // A row is shown while its first slot is, so an empty row takes no gap.
    EXPECT_EQ(pair.visible_binding, ac::panel_path(2 * row, "show"));
    ASSERT_EQ(pair.children.size(), 2u);
    for (std::size_t k = 0; k < 2; ++k) {
      const std::size_t slot = 2 * row + k;
      const Widget & toggle = pair.children[k];
      EXPECT_EQ(toggle.id, ac::panel_toggle_id(slot));
      EXPECT_EQ(toggle.type, WidgetType::Toggle);
      EXPECT_TRUE(toggle.compact);
      EXPECT_EQ(toggle.binding, ac::panel_path(slot, "on"));
      EXPECT_EQ(toggle.label_binding, ac::panel_path(slot, "title"));
      EXPECT_EQ(toggle.detail_binding, ac::panel_path(slot, "detail"));
      EXPECT_EQ(toggle.visible_binding, ac::panel_path(slot, "show"));
      EXPECT_EQ(toggle.action, ac::kActionPanelToggle);
    }
  }
  EXPECT_EQ(tab.children[5].id, "cp_panels_empty");
  const Widget & size_row = tab.children[6];
  EXPECT_EQ(child_ids(size_row), (std::vector<std::string>{"cp_ar_label", "cp_ar_copy_size"}));
  const Widget & size = widget_of(model, ac::kIdArCopySize);
  EXPECT_EQ(size.binding, ac::kPathArCopySize);
  EXPECT_EQ(size.action, ac::kActionArCopySize);
  ASSERT_EQ(size.choices.size(), 2u);
  EXPECT_EQ(size.choices[0].label, "Enlarged");
  EXPECT_EQ(size.choices[0].value, UiValue("enlarged"));
  EXPECT_EQ(size.choices[1].label, "Native");
  EXPECT_EQ(size.choices[1].value, UiValue("native"));
  EXPECT_EQ(widget_of(model, "cp_ar_label").label, "Qt panels");
}

TEST(ArControlPageModel, TheToolsTabHasAGridOfTwelveButtonsAndOneToolWithThreeViews)
{
  const UiModel model = make_ar_control_page_model();
  const Widget & tab = widget_of(model, "cp_tab_tools");
  EXPECT_EQ(child_ids(tab), (std::vector<std::string>{"cp_tools_grid", "cp_tool_one"}));
  const Widget & grid = widget_of(model, "cp_tools_grid");
  EXPECT_EQ(grid.visible_binding, ac::kPathViewToolsLevel);
  EXPECT_EQ(grid.visible_equals, UiValue("grid"));
  ASSERT_EQ(grid.children.size(), 6u + 1u);
  for (std::size_t row = 0; row < 6; ++row) {
    const Widget & pair = grid.children[row];
    EXPECT_EQ(pair.cols, 2);
    EXPECT_EQ(pair.visible_binding, ac::tool_path(2 * row, "show"));
    for (std::size_t k = 0; k < 2; ++k) {
      const std::size_t slot = 2 * row + k;
      const Widget & button = pair.children[k];
      EXPECT_EQ(button.id, ac::tool_button_id(slot));
      EXPECT_EQ(button.type, WidgetType::Button);
      EXPECT_EQ(button.label_binding, ac::tool_path(slot, "title"));
      EXPECT_EQ(button.detail_binding, ac::tool_path(slot, "detail"));
      EXPECT_EQ(button.active_binding, ac::tool_path(slot, "armed"));
      EXPECT_EQ(button.visible_binding, ac::tool_path(slot, "show"));
      EXPECT_EQ(button.action, ac::kActionToolOpen);
    }
  }

  const Widget & one = widget_of(model, "cp_tool_one");
  EXPECT_EQ(one.visible_equals, UiValue("one"));
  EXPECT_EQ(
    child_ids(one),
    (std::vector<std::string>{"cp_tool_head", "cp_tool_ctrl", "cp_tool_text", "cp_tool_anim"}));
  EXPECT_EQ(
    child_ids(widget_of(model, "cp_tool_head")),
    (std::vector<std::string>{"cp_tool_back", "cp_tool_name", "cp_tool_view3", "cp_tool_view2"}));
  const Widget & view3 = widget_of(model, ac::kIdToolViewWithControls);
  EXPECT_EQ(view3.visible_binding, ac::kPathToolHasControls);
  ASSERT_EQ(view3.choices.size(), 3u);
  EXPECT_EQ(view3.choices[0].value, UiValue("controls"));
  EXPECT_EQ(view3.choices[1].value, UiValue("text"));
  EXPECT_EQ(view3.choices[2].value, UiValue("animation"));
  const Widget & view2 = widget_of(model, ac::kIdToolViewHelpOnly);
  EXPECT_EQ(view2.visible_binding, ac::kPathToolHelpOnly);
  ASSERT_EQ(view2.choices.size(), 2u);
  EXPECT_EQ(view2.choices[0].value, UiValue("text"));
  EXPECT_EQ(view3.binding, ac::kPathViewToolView);
  EXPECT_EQ(view2.binding, ac::kPathViewToolView);
  EXPECT_EQ(widget_of(model, ac::kIdToolBack).label, "<");
  // The three views are containers shown by the view word.
  EXPECT_EQ(widget_of(model, "cp_tool_ctrl").visible_equals, UiValue("controls"));
  EXPECT_EQ(widget_of(model, "cp_tool_text").visible_equals, UiValue("text"));
  EXPECT_EQ(widget_of(model, "cp_tool_anim").visible_equals, UiValue("animation"));
  for (const char * id : {"cp_tool_ctrl", "cp_tool_text", "cp_tool_anim"}) {
    EXPECT_EQ(widget_of(model, id).visible_binding, ac::kPathViewToolView) << id;
  }
}

TEST(ArControlPageModel, TheControlsOfAToolKeepTheIdsOfThePickBlock)
{
  const UiModel model = make_ar_control_page_model();
  const Widget & controls = widget_of(model, "cp_tool_ctrl");
  const Widget & arm = widget_of(model, ac::kIdPickArm);
  EXPECT_EQ(arm.action, ac::kActionPickArm);
  ASSERT_EQ(arm.choices.size(), 2u);
  EXPECT_EQ(arm.choices[0].label, "Off");
  EXPECT_EQ(arm.choices[0].value, UiValue("off"));
  EXPECT_EQ(arm.choices[1].label, "Armed");
  EXPECT_EQ(arm.choices[1].value, UiValue("armed"));
  EXPECT_EQ(arm.binding, ac::kPathToolArmed);
  EXPECT_EQ(widget_of(model, "cp_pick_caption2").label_binding, ac::kPathPickCaption);

  // The switch "Auto-confirm" stands beside the choice, in the same row.
  const Widget & auto_confirm = widget_of(model, ac::kIdPickAutoConfirm);
  EXPECT_EQ(auto_confirm.type, WidgetType::Toggle);
  EXPECT_TRUE(auto_confirm.compact);
  EXPECT_EQ(auto_confirm.label, "Auto-confirm");
  EXPECT_EQ(auto_confirm.binding, ac::kPathPickAutoConfirm);
  EXPECT_EQ(auto_confirm.action, ac::kActionPickAutoConfirm);
  EXPECT_TRUE(auto_confirm.visible_binding.empty()) << "shown on the page of every pick tool";

  const Widget & topic = widget_of(model, ac::kIdPickTopic);
  EXPECT_EQ(topic.label, "Publishes to");
  EXPECT_EQ(topic.binding, ac::kPathPickTopic);
  EXPECT_EQ(topic.visible_binding, ac::kPathPickTopicShow);
  for (std::size_t slot = 0; slot < ac::kPickTopicSlots; ++slot) {
    const Widget & toggle = widget_of(model, ac::pick_topic_toggle_id(slot));
    EXPECT_EQ(toggle.type, WidgetType::Toggle);
    EXPECT_TRUE(toggle.compact);
    EXPECT_EQ(toggle.binding, ac::pick_topic_path(slot, "on"));
    EXPECT_EQ(toggle.label_binding, ac::pick_topic_path(slot, "title"));
    EXPECT_EQ(toggle.visible_binding, ac::pick_topic_path(slot, "show"));
    EXPECT_EQ(toggle.action, ac::kActionPickTopic);
  }
  // Two rows of two.
  EXPECT_EQ(controls.children.size(), 1u + 1u + 1u + 1u + 2u + 1u);
  EXPECT_EQ(child_ids(widget_of(model, "cp_pick_trow_0")),
    (std::vector<std::string>{"cp_pick_topic_0", "cp_pick_topic_1"}));
  const Widget & more = widget_of(model, ac::kIdMoreTopics);
  EXPECT_EQ(more.label, "More topics on the desktop:");
  EXPECT_EQ(more.binding, ac::kPathMoreTopics);
  EXPECT_EQ(more.visible_binding, ac::kPathMoreTopicsShow);
  EXPECT_TRUE(more.compact);
}

TEST(ArControlPageModel, TheNoticeOfAnotherArmedModeIsThreeBoundLinesAtTheTopOfTheControls)
{
  const UiModel model = make_ar_control_page_model();
  const Widget & controls = widget_of(model, "cp_tool_ctrl");
  ASSERT_FALSE(controls.children.empty());
  const Widget & notice = controls.children[0];
  EXPECT_EQ(notice.id, ac::kIdPickOther) << "above the choice Off | Armed";
  EXPECT_EQ(notice.type, WidgetType::Column);
  EXPECT_EQ(notice.tone, "warn");
  EXPECT_EQ(notice.visible_binding, ac::kPathPickOtherShow);
  EXPECT_EQ(
    child_ids(notice),
    (std::vector<std::string>{ac::kIdPickOtherTitle, ac::kIdPickOtherLine, ac::kIdPickOtherHint}));
  const char * const paths[] = {
    ac::kPathPickOtherTitle, ac::kPathPickOtherLine, ac::kPathPickOtherHint};
  for (std::size_t i = 0; i < 3; ++i) {
    EXPECT_EQ(notice.children[i].type, WidgetType::Label);
    EXPECT_EQ(notice.children[i].label_binding, paths[i]);
    EXPECT_TRUE(notice.children[i].action.empty()) << "a notice is not pressable";
  }
  EXPECT_EQ(controls.children[1].id, "cp_pick_arm_row");
  EXPECT_EQ(
    child_ids(controls.children[1]),
    (std::vector<std::string>{ac::kIdPickArm, ac::kIdPickAutoConfirm}));
  // The document the page starts with carries the four paths.
  const qar_ui_model::UiValue initial = make_ar_control_initial_document();
  for (const char * path : {ac::kPathPickOtherShow, ac::kPathPickOtherTitle,
      ac::kPathPickOtherLine, ac::kPathPickOtherHint})
  {
    qar_ui_model::FieldPath parsed;
    std::string error;
    ASSERT_TRUE(qar_ui_model::FieldPath::parse(path, parsed, error)) << path;
    EXPECT_NE(qar_ui_model::get_path(initial, parsed), nullptr) << path;
  }
}

TEST(ArControlPageModel, TheTextViewHasFourLinesAndTheAnimationViewEightPictures)
{
  const UiModel model = make_ar_control_page_model();
  const Widget & text = widget_of(model, "cp_tool_text");
  ASSERT_EQ(text.children.size(), ac::kHelpLines) << "no heading above the lines";
  for (std::size_t line = 0; line < ac::kHelpLines; ++line) {
    const Widget & w = text.children[line];
    EXPECT_EQ(w.id, "cp_help_" + std::to_string(line));
    EXPECT_EQ(w.type, WidgetType::Label);
    EXPECT_EQ(w.label_binding, ac::help_path('l', line));
    EXPECT_EQ(w.visible_binding, ac::help_path('s', line));
  }

  const Widget & animations = widget_of(model, "cp_tool_anim");
  ASSERT_EQ(animations.children.size(), 8u);
  std::size_t frames = 0;
  std::size_t index = 0;
  for (const std::string & id : qar_rviz_streaming::tool_animation_ids()) {
    const Widget & box = animations.children[index++];
    EXPECT_EQ(box.id, "cp_animbox_" + id);
    EXPECT_EQ(box.visible_binding, ac::kPathToolAnim);
    EXPECT_EQ(box.visible_equals, UiValue(id));
    ASSERT_FALSE(box.children.empty());
    EXPECT_EQ(box.children[0].type, WidgetType::Animation);
    EXPECT_EQ(box.children[0].id, ac::kAnimationIdPrefix + id);
    frames += box.children[0].frames.size();
  }
  EXPECT_EQ(frames, 57u);
  // Only the still picture has a line of text of its own under it.
  EXPECT_EQ(widget_of(model, "cp_animbox_still").children.size(), 2u);
  EXPECT_EQ(widget_of(model, "cp_animbox_pose").children.size(), 1u);
  EXPECT_EQ(widget_of(model, "cp_help_still").label_binding, ac::help_path('l', 0));
}

TEST(ArControlPageModel, TheTopicsTabHasTheSwitchesTheFilterTheGroupsAndTheListOfAGroup)
{
  const UiModel model = make_ar_control_page_model();
  const Widget & groups = widget_of(model, "cp_topics_groups");
  EXPECT_EQ(groups.visible_binding, ac::kPathViewTopicsLevel);
  EXPECT_EQ(groups.visible_equals, UiValue("groups"));
  const Widget & tf = widget_of(model, ac::kIdTfOn);
  EXPECT_EQ(tf.label, "TF tree");
  EXPECT_EQ(tf.binding, ac::kPathTfOn);
  EXPECT_EQ(tf.action, ac::kActionTfOn);
  const Widget & shown = widget_of(model, ac::kIdTopicsShown);
  EXPECT_EQ(shown.label, "Topics panel");
  EXPECT_EQ(shown.binding, ac::kPathTopicsPanelOn);
  EXPECT_EQ(shown.detail_binding, ac::kPathTopicsPanelDetail);
  EXPECT_EQ(shown.action, ac::kActionTopicsShown);
  const Widget & filter = widget_of(model, ac::kIdTopicsFilter);
  EXPECT_EQ(filter.binding, ac::kPathViewTopicsFilter);
  ASSERT_EQ(filter.choices.size(), 3u);
  EXPECT_EQ(filter.choices[0].label, "All");
  EXPECT_EQ(filter.choices[1].label, "With a view");
  EXPECT_EQ(filter.choices[1].value, UiValue("view"));
  EXPECT_EQ(filter.choices[2].label, "Chosen");
  for (std::size_t row = 0; row < 4; ++row) {
    const Widget & pair = widget_of(model, "cp_grow_" + std::to_string(row));
    EXPECT_EQ(pair.cols, 2);
    EXPECT_EQ(pair.visible_binding, ac::group_path(2 * row, "show"));
    for (std::size_t k = 0; k < 2; ++k) {
      const Widget & button = pair.children[k];
      EXPECT_EQ(button.id, ac::group_button_id(2 * row + k));
      EXPECT_EQ(button.action, ac::kActionGroupOpen);
      EXPECT_EQ(button.label_binding, ac::group_path(2 * row + k, "title"));
    }
  }
  EXPECT_EQ(widget_of(model, "cp_topics_empty").visible_binding, ac::kPathTopicsEmptyShow);

  const Widget & list = widget_of(model, "cp_topics_list");
  EXPECT_EQ(list.visible_equals, UiValue("list"));
  EXPECT_EQ(widget_of(model, ac::kIdGroupBack).label, "< Groups");
  EXPECT_EQ(widget_of(model, ac::kIdGroupBack).action, ac::kActionGroupBack);
  EXPECT_EQ(widget_of(model, "cp_group_name").label_binding, ac::kPathListHeading);
  for (std::size_t slot = 0; slot < ac::kListSlots; ++slot) {
    const Widget & sub = widget_of(model, ac::sub_group_button_id(slot));
    EXPECT_EQ(sub.type, WidgetType::Button);
    EXPECT_EQ(sub.action, ac::kActionGroupOpenSub);
    EXPECT_EQ(sub.visible_binding, ac::list_path(slot, "is_group"));
    const Widget & topic = widget_of(model, ac::topic_toggle_id(slot));
    EXPECT_EQ(topic.type, WidgetType::Toggle);
    EXPECT_EQ(topic.action, ac::kActionTopicToggle);
    EXPECT_EQ(topic.binding, ac::list_path(slot, "on"));
    EXPECT_EQ(topic.label_binding, ac::list_path(slot, "title"));
    EXPECT_EQ(topic.detail_binding, ac::list_path(slot, "detail"));
    EXPECT_EQ(topic.visible_binding, ac::list_path(slot, "is_topic"));

    // The row of the entry is shown while the slot holds one; the "Writable" switch stands beside
    // the topic and is shown for the topics that have a writable view.
    const Widget & row = widget_of(model, "cp_lrow_" + std::to_string(slot));
    EXPECT_EQ(row.type, WidgetType::Row);
    EXPECT_EQ(row.visible_binding, ac::list_path(slot, "show"));
    EXPECT_EQ(
      child_ids(row),
      (std::vector<std::string>{ac::sub_group_button_id(slot), ac::topic_toggle_id(slot),
        ac::topic_writable_id(slot)}));
    const Widget & writable = widget_of(model, ac::topic_writable_id(slot));
    EXPECT_EQ(writable.type, WidgetType::Toggle);
    EXPECT_TRUE(writable.compact);
    EXPECT_EQ(writable.label, "Writable");
    EXPECT_EQ(writable.action, ac::kActionTopicWritable);
    EXPECT_EQ(writable.binding, ac::list_path(slot, "writable"));
    EXPECT_EQ(writable.visible_binding, ac::list_path(slot, "can_write"));
  }
}

TEST(ArControlPageModel, TheFooterIsThePagerOfTheListOnShow)
{
  const UiModel model = make_ar_control_page_model();
  const Widget & footer = widget_of(model, "cp_footer");
  EXPECT_EQ(footer.visible_binding, ac::kPathFooterShow);
  EXPECT_EQ(
    child_ids(footer), (std::vector<std::string>{"cp_page_prev", "cp_page_text", "cp_page_next"}));
  const Widget & prev = widget_of(model, ac::kIdPagePrev);
  const Widget & next = widget_of(model, ac::kIdPageNext);
  EXPECT_EQ(prev.label, "<");
  EXPECT_EQ(next.label, ">");
  EXPECT_EQ(prev.action, ac::kActionPage);
  EXPECT_EQ(next.action, ac::kActionPage);
  EXPECT_EQ(prev.payload, UiValue("prev"));
  EXPECT_EQ(next.payload, UiValue("next"));
  EXPECT_EQ(prev.enabled_binding, ac::kPathFooterPrevOn);
  EXPECT_EQ(next.enabled_binding, ac::kPathFooterNextOn);
  EXPECT_EQ(widget_of(model, "cp_page_text").label_binding, ac::kPathFooterText);
}

TEST(ArControlPageModel, EveryWidgetWithAnActionIsRoutedAndEveryOtherWidgetIsNot)
{
  const UiModel model = make_ar_control_page_model();
  std::size_t with_action = 0;
  qar_ui_model::walk_widgets(
    model.root, [&](const Widget & w, const Widget *, std::size_t) {
      qar_ui_model::ControlBody control;
      control.control = w.id;
      control.action = w.action;
      if (!w.choices.empty()) {
        control.value = w.choices.front().value;
      } else if (w.type == WidgetType::Toggle) {
        control.value = UiValue(true);
      } else {
        control.value = w.payload;
      }
      const auto routing = route_control_panel_event(control);
      if (!w.action.empty()) {
        ++with_action;
        EXPECT_TRUE(routing.ok) << w.id << ": " << routing.error;
        EXPECT_NE(routing.command.kind, ControlPanelCommandKind::None) << w.id;
      } else {
        EXPECT_FALSE(routing.ok) << w.id << " has no action";
        EXPECT_NE(routing.error.find("has no action"), std::string::npos) << routing.error;
      }
      return qar_ui_model::WalkControl::Continue;
    });
  // 4 + 1 + 10 + 10... : the count is pinned so that a widget added without a route shows up.
  EXPECT_EQ(
    with_action,
    1u /*tabs*/ + 3u /*strip buttons*/ + 10u /*panels*/ + 1u /*Qt size*/ + 12u /*tools*/ +
    1u /*back*/ + 2u /*views*/ + 1u /*arm*/ + 1u /*auto-confirm*/ + 4u /*pick topics*/ +
    2u /*TF, Topics panel*/ + 1u /*filter*/ + 8u /*groups*/ + 1u /*group back*/ +
    5u /*sub-groups*/ + 5u /*topics*/ + 5u /*writable*/ + 2u /*pager*/);
}

TEST(ArControlPageModel, EveryPathThePageReadsIsInTheInitialDocumentAndTheOtherWayRound)
{
  const UiModel model = make_ar_control_page_model();
  std::set<std::string> leaves;
  collect_leaf_paths(model.initial_data, "", leaves);
  EXPECT_FALSE(leaves.empty());
  const std::set<std::string> bound = bound_paths(model);
  for (const std::string & path : bound) {
    EXPECT_NE(document_value(model.initial_data, path), nullptr)
      << path << " is not in the document";
  }
  // What the document holds and no widget reads: the mode word, which the host reads back.
  for (const std::string & leaf : leaves) {
    if (leaf == ac::kPathPickMode) {
      continue;
    }
    EXPECT_EQ(bound.count(leaf), 1u) << leaf << " is in the document and no widget reads it";
  }
}

TEST(ArControlPageModel, TheInitialDocumentIsThePageOfAnOfflineDesktop)
{
  const UiValue document = make_ar_control_initial_document();
  EXPECT_EQ(*document_value(document, ac::kPathConnection), UiValue("offline"));
  EXPECT_EQ(*document_value(document, ac::kPathViewTab), UiValue("panels"));
  EXPECT_EQ(*document_value(document, ac::kPathViewToolsLevel), UiValue("grid"));
  EXPECT_EQ(*document_value(document, ac::kPathViewTopicsLevel), UiValue("groups"));
  EXPECT_EQ(*document_value(document, ac::kPathViewTopicsFilter), UiValue("all"));
  EXPECT_EQ(*document_value(document, ac::kPathPickArmed), UiValue(false));
  EXPECT_EQ(*document_value(document, ac::kPathPickMode), UiValue("off"));
  EXPECT_EQ(*document_value(document, ac::kPathPickCaption), UiValue(ac::kCaptionPickOff));
  EXPECT_EQ(*document_value(document, ac::kPathArCopySize), UiValue("enlarged"));
  EXPECT_EQ(*document_value(document, ac::kPathFooterShow), UiValue(false));
  EXPECT_EQ(*document_value(document, ac::kPathNoticeShow), UiValue(true));
  EXPECT_EQ(*document_value(document, ac::kPathNoticeText), UiValue(ac::kNoticeNoLiveSession));
  EXPECT_EQ(*document_value(document, ac::kPathAnswer), UiValue("Peers: 0"));
  for (std::size_t slot = 0; slot < ac::kPanelSlots; ++slot) {
    EXPECT_EQ(*document_value(document, ac::panel_path(slot, "show")), UiValue(false)) << slot;
    EXPECT_TRUE(document_value(document, ac::panel_path(slot, "title"))->is_null()) << slot;
  }
  for (std::size_t slot = 0; slot < ac::kToolSlots; ++slot) {
    EXPECT_EQ(*document_value(document, ac::tool_path(slot, "show")), UiValue(false)) << slot;
  }
  // The page is served with it: a page that is served before the first update is not blank.
  EXPECT_EQ(make_ar_control_page_model().initial_data, document);
}

TEST(ArControlPageModel, ThePageRendersWithTheOverlayChromeAndStaysUnderItsBudget)
{
  const UiModel model = make_ar_control_page_model();
  qar_ui_model::HtmlRenderOptions options;
  options.chrome = qar_ui_model::PageChrome::Overlay;
  std::string html;
  std::vector<qar_ui_model::UiProblem> problems;
  ASSERT_TRUE(qar_ui_model::render_html_page(model, options, html, problems));
  EXPECT_TRUE(problems.empty());
  EXPECT_EQ(html.find("<h1"), std::string::npos);
  EXPECT_EQ(html.find("class=\"qar-header\""), std::string::npos);
  EXPECT_NE(html.find("qar-panel-overlay"), std::string::npos);
  EXPECT_NE(html.find("data-qar-id=\"cp_status\""), std::string::npos);
  // The whole page is one document: the runtime, the stylesheet, the markup (the 8 animations
  // stand in it once), the model and the data. 192 KB measured (the runtime carries the list
  // picker and the component sliders); the bound leaves a little room.
  EXPECT_LE(html.size(), 200u * 1024u) << html.size();
  EXPECT_EQ(html.find("\"frames\""), std::string::npos) << "the model block carries no pictures";
  std::size_t animations = 0;
  for (const Widget & anim : widget_of(model, "cp_tool_anim").children) {
    animations += qar_ui_model::render_widget_fragment(anim).size();
  }
  EXPECT_LE(animations, 64u * 1024u) << animations;
  std::cout << "ar control page: " << html.size() << " bytes, the animation boxes " << animations
            << " bytes, runtime " << qar_ui_model::runtime_javascript().size() << ", css "
            << qar_ui_model::render_theme_css(options.theme).size() << "+"
            << qar_ui_model::render_primitives_css(options.theme).size() << ", model block "
            << qar_ui_model::to_value(model).entries().size() << " keys, markup "
            << qar_ui_model::render_widget_fragment(model.root).size() << "\n";
  {
    const std::size_t at = html.find("id=\"qar-model\"");
    const std::size_t end = html.find("</script>", at);
    std::cout << "model json " << (end - at) << " data json "
              << (html.find("</script>", html.find("id=\"qar-data\"")) -
                  html.find("id=\"qar-data\""))
              << "\n";
  }

  // The Standard chrome renders it as well (a desktop browser, a test).
  std::string standard;
  ASSERT_TRUE(qar_ui_model::render_html_page(model, {}, standard, problems));
  EXPECT_NE(standard.find("<h1 class=\"qar-title\">QAR control</h1>"), std::string::npos);
}

TEST(ArControlPageModel, TheSlotCountsAreTheOnesOfTheDesign)
{
  EXPECT_EQ(ac::kPanelSlots, 10u);
  EXPECT_EQ(ac::kToolSlots, 12u);
  EXPECT_EQ(ac::kGroupSlots, 8u);
  EXPECT_EQ(ac::kListSlots, 5u);
  EXPECT_EQ(ac::kHelpLines, 4u);
  EXPECT_EQ(ac::kPickTopicSlots, 4u);
  std::size_t slot = 99;
  EXPECT_TRUE(ac::parse_slot_id("cp_panel_9", ac::kPanelIdPrefix, ac::kPanelSlots, slot));
  EXPECT_EQ(slot, 9u);
  EXPECT_FALSE(ac::parse_slot_id("cp_panel_10", ac::kPanelIdPrefix, ac::kPanelSlots, slot));
  EXPECT_FALSE(ac::parse_slot_id("cp_panel_01", ac::kPanelIdPrefix, ac::kPanelSlots, slot));
  EXPECT_FALSE(ac::parse_slot_id("cp_panel_", ac::kPanelIdPrefix, ac::kPanelSlots, slot));
  EXPECT_FALSE(ac::parse_slot_id("cp_panel_1x", ac::kPanelIdPrefix, ac::kPanelSlots, slot));
  EXPECT_FALSE(ac::parse_slot_id("cp_panel_-1", ac::kPanelIdPrefix, ac::kPanelSlots, slot));
  EXPECT_EQ(slot, 9u) << "unchanged on a refusal";
  EXPECT_EQ(ac::group_path(3, "title"), "groups.s3.title");
  EXPECT_EQ(ac::list_path(4, "is_group"), "list.s4.is_group");
  EXPECT_EQ(ac::help_path('l', 2), "help.l2");
  EXPECT_EQ(ac::help_path('s', 0), "help.s0");
}
