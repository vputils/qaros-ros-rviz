// Copyright 2026 QuaternAR
// SPDX-License-Identifier: MIT
//
// The layout guarantee of the AR control page: whatever tab and level is on show, the page is no
// taller than its 840 design pixels, so the rail pager never appears on it, and the status row,
// the notice row and the tab bar have one height in every state.
//
// The page is one fixed widget tree whose containers the document shows and hides. A state is
// therefore measured on a copy of the tree with only what that state shows: each container whose
// visibility binding names a word is kept while the word is the state's, and every other
// container is kept except the ones the state does not fill (the empty-list lines, the notice
// line while the pick strip stands there). Every slot is taken to be filled, which is the
// tallest page of that state.

#include <gtest/gtest.h>

#include <algorithm>
#include <iostream>
#include <map>
#include <set>
#include <string>
#include <vector>

#include "qar_ui_model/ar_theme.hpp"
#include "qar_ui_model/html_renderer.hpp"
#include "qar_ui_model/page_metrics.hpp"
#include "qar_ui_model/ui_model.hpp"

#include "qar_rviz_streaming/ar_control_panel_model.hpp"

namespace
{

using qar_ui_model::ArTheme;
using qar_ui_model::UiModel;
using qar_ui_model::Widget;

constexpr double kDesignWidth = 840.0;
constexpr double kDesignHeight = 840.0;

struct State
{
  std::map<std::string, std::string> words;  ///< the word each showEq path holds
  std::set<std::string> hidden;              ///< the true/false paths that read false
};

bool shown(const Widget & w, const State & state)
{
  if (w.visible_binding.empty()) {
    return true;
  }
  if (!w.visible_equals.is_null()) {
    const auto it = state.words.find(w.visible_binding);
    return it != state.words.end() && it->second == w.visible_equals.as_string();
  }
  return state.hidden.count(w.visible_binding) == 0;
}

/// Removes every child that @p state does not show, and returns the widget.
Widget pruned(Widget w, const State & state)
{
  std::vector<Widget> kept;
  for (Widget & child : w.children) {
    if (shown(child, state)) {
      kept.push_back(pruned(std::move(child), state));
    }
  }
  w.children = std::move(kept);
  return w;
}

State base_state(const std::string & tab)
{
  State state;
  state.words["view.tab"] = tab;
  state.words["view.tools_level"] = "grid";
  state.words["view.tool_view"] = "controls";
  state.words["view.topics_level"] = "groups";
  state.words["tool.anim"] = "still";
  // Not filled in any state: the notice line (the pick strip stands there, the worst case), the
  // empty-list lines and the help-only choice of a tool with controls.
  for (const char * path : {"notice.show", "panels.empty_show", "tools.empty_show",
      "topics.empty_show", "tool.help_only"})
  {
    state.hidden.insert(path);
  }
  return state;
}

/// The height of the root panel of the page under the Overlay chrome: the padding above and
/// below, and the children one under the other with the gap of the page.
double page_height(const Widget & root, const ArTheme & theme)
{
  double total = 2.0 * theme.padding_px;
  std::size_t counted = 0;
  for (const Widget & child : root.children) {
    const double h = qar_ui_model::measure_widget_height(child, theme);
    if (h > 0.0) {
      total += h;
      ++counted;
    }
  }
  if (counted > 1) {
    total += static_cast<double>(counted - 1) * theme.gap_px;
  }
  return total;
}

double height_of(const State & state)
{
  const UiModel model = qar_rviz_streaming::make_ar_control_page_model();
  const Widget root = pruned(model.root, state);
  return page_height(root, ArTheme::dark());
}

std::vector<double> row_heights(const State & state)
{
  const UiModel model = qar_rviz_streaming::make_ar_control_page_model();
  const Widget root = pruned(model.root, state);
  std::vector<double> heights;
  for (const Widget & child : root.children) {
    heights.push_back(qar_ui_model::measure_widget_height(child, ArTheme::dark()));
  }
  return heights;
}

void expect_fits(const char * name, const State & state)
{
  const double height = height_of(state);
  std::cout << "ar_control_panel layout: " << name << " " << height << " design px high\n";
  EXPECT_GT(height, 300.0) << name << ": the state shows something";
  EXPECT_LE(height, kDesignHeight) << name;
}

}  // namespace

TEST(ArControlPanelLayout, TheDesignViewportIsSquare)
{
  EXPECT_DOUBLE_EQ(kDesignWidth, kDesignHeight);
  // The theme the page is measured under is the default one: 64 px targets, 16 px gaps, 24 px pad.
  const ArTheme theme = ArTheme::dark();
  EXPECT_EQ(theme.touch_target_px, 64);
  EXPECT_EQ(theme.gap_px, 16);
  EXPECT_EQ(theme.padding_px, 24);
}

TEST(ArControlPanelLayout, TheControlPageRenderedWithTheOverlayChromeHasNoRowBeyondTheMeasuredOnes)
{
  // The host serves the control page with the Overlay chrome (a session option of the web panel
  // server): the markup is then the chip over the page body, with no header and no status line,
  // which is the chrome-free page whose height the other tests of this file measure.
  qar_ui_model::HtmlRenderOptions options;
  options.chrome = qar_ui_model::PageChrome::Overlay;
  std::string html;
  std::vector<qar_ui_model::UiProblem> problems;
  ASSERT_TRUE(qar_ui_model::render_html_page(
      qar_rviz_streaming::make_ar_control_page_model(), options, html, problems));
  EXPECT_NE(html.find("<main class=\"qar-panel qar-panel-overlay"), std::string::npos);
  EXPECT_EQ(html.find("<header class=\"qar-header\">"), std::string::npos);
  EXPECT_EQ(html.find("<h1 class=\"qar-title\">"), std::string::npos);
  EXPECT_EQ(html.find("<footer class=\"qar-footer\">"), std::string::npos);
  EXPECT_EQ(html.find("id=\"qar-status\""), std::string::npos);

  // The Standard chrome adds a header row and a footer: the page would not fit its 840 px.
  qar_ui_model::HtmlRenderOptions standard;
  std::string standard_html;
  ASSERT_TRUE(qar_ui_model::render_html_page(
      qar_rviz_streaming::make_ar_control_page_model(), standard, standard_html, problems));
  EXPECT_NE(standard_html.find("<header class=\"qar-header\">"), std::string::npos);
}

TEST(ArControlPanelLayout, ThePanelsTabFitsWithAFullPage)
{
  expect_fits("tab Panels", base_state("panels"));
}

TEST(ArControlPanelLayout, TheGridOfToolsFits)
{
  expect_fits("tab Tools, grid", base_state("tools"));
}

TEST(ArControlPanelLayout, OneToolWithControlsFits)
{
  State state = base_state("tools");
  state.words["view.tools_level"] = "one";
  state.words["view.tool_view"] = "controls";
  state.hidden.insert("footer.show");
  // The line "Publishes to" names a topic that no switch holds, so it stands only where the
  // switches do not (the next test); here the switches and the line "More topics" are shown.
  state.hidden.insert("pick.topic_show");
  expect_fits("tab Tools, one tool, controls (notice, four switches, more topics)", state);
}

TEST(ArControlPanelLayout, TheNoticeOfAnotherArmedToolIsPartOfTheControlsAndStillFits)
{
  State state = base_state("tools");
  state.words["view.tools_level"] = "one";
  state.words["view.tool_view"] = "controls";
  state.hidden.insert("footer.show");
  state.hidden.insert("pick.topic_show");
  const double with_notice = height_of(state);
  state.hidden.insert("pick.other_show");
  const double without_notice = height_of(state);
  // Three lines (title, line, hint) and the gap above them.
  EXPECT_GT(with_notice - without_notice, 100.0);
  EXPECT_LE(with_notice, kDesignHeight);
}

TEST(ArControlPanelLayout, TheNoticeAndTheLineOfATopicNoSwitchHoldsFit)
{
  State state = base_state("tools");
  state.words["view.tools_level"] = "one";
  state.words["view.tool_view"] = "controls";
  state.hidden.insert("footer.show");
  // No switch: the topic in force is named by the line "Publishes to" alone.
  for (const char * path : {"pick.topics.s0.show", "pick.topics.s2.show", "more.topics_show"}) {
    state.hidden.insert(path);
  }
  expect_fits("tab Tools, one tool, controls (notice, line of the topic)", state);
}

TEST(ArControlPanelLayout, TheTextOfOneToolFits)
{
  State state = base_state("tools");
  state.words["view.tools_level"] = "one";
  state.words["view.tool_view"] = "text";
  state.hidden.insert("footer.show");
  expect_fits("tab Tools, one tool, text", state);
}

TEST(ArControlPanelLayout, TheAnimationOfOneToolFits)
{
  State state = base_state("tools");
  state.words["view.tools_level"] = "one";
  state.words["view.tool_view"] = "animation";
  state.hidden.insert("footer.show");
  expect_fits("tab Tools, one tool, animation (the still picture)", state);
  state.words["tool.anim"] = "pose";
  expect_fits("tab Tools, one tool, animation (pose)", state);
}

TEST(ArControlPanelLayout, TheGroupsOfTheTopicsTabFit)
{
  expect_fits("tab Topics, groups", base_state("topics"));
}

TEST(ArControlPanelLayout, TheTopicsOfOneGroupFit)
{
  State state = base_state("topics");
  state.words["view.topics_level"] = "list";
  // Of every entry the switch of a topic stands there: a group button is as high.
  for (std::size_t slot = 0; slot < 5; ++slot) {
    state.hidden.insert("list.s" + std::to_string(slot) + ".is_group");
  }
  expect_fits("tab Topics, one group", state);
}

/// The widget of the page with @p id, measured as it stands in the full tree.
double height_of_widget(const std::string & id)
{
  const UiModel model = qar_rviz_streaming::make_ar_control_page_model();
  double height = -1.0;
  qar_ui_model::walk_widgets(
    model.root, [&](const Widget & w, const Widget *, std::size_t) {
      if (w.id == id) {
        height = qar_ui_model::measure_widget_height(w, ArTheme::dark());
      }
      return qar_ui_model::WalkControl::Continue;
    });
  return height;
}

TEST(ArControlPanelLayout, TheAutoConfirmSwitchSharesTheRowOfTheArmingChoice)
{
  // One touch target high: the switch adds no row to the page of a pick tool.
  EXPECT_DOUBLE_EQ(height_of_widget("cp_pick_arm_row"), 64.0);
  EXPECT_DOUBLE_EQ(height_of_widget(qar_rviz_streaming::ar_control::kIdPickAutoConfirm), 64.0);
  EXPECT_DOUBLE_EQ(height_of_widget(qar_rviz_streaming::ar_control::kIdPickArm), 64.0);
}

TEST(ArControlPanelLayout, TheWritableSwitchStandsBesideTheTopicAndAddsNoRow)
{
  // The row of an entry is one touch target high whether it holds a group button, a topic switch
  // or a topic switch with its Writable switch: five entries fit as before.
  for (std::size_t slot = 0; slot < qar_rviz_streaming::ar_control::kListSlots; ++slot) {
    EXPECT_DOUBLE_EQ(height_of_widget("cp_lrow_" + std::to_string(slot)), 64.0) << slot;
  }
  EXPECT_DOUBLE_EQ(
    height_of_widget(qar_rviz_streaming::ar_control::topic_writable_id(0)), 64.0);
}

TEST(ArControlPanelLayout, TheStatusRowTheNoticeRowAndTheTabBarKeepOneHeightInEveryState)
{
  const std::vector<double> panels = row_heights(base_state("panels"));
  ASSERT_GE(panels.size(), 4u);
  // status row: the connection chip is 44 px high; notice row: one touch target; tab bar: one.
  EXPECT_DOUBLE_EQ(panels[0], 44.0);
  EXPECT_DOUBLE_EQ(panels[1], 64.0);
  EXPECT_DOUBLE_EQ(panels[2], 64.0);

  State topics = base_state("topics");
  State one = base_state("tools");
  one.words["view.tools_level"] = "one";
  for (const State & state : {topics, one}) {
    const std::vector<double> heights = row_heights(state);
    ASSERT_GE(heights.size(), 4u);
    EXPECT_DOUBLE_EQ(heights[0], panels[0]);
    EXPECT_DOUBLE_EQ(heights[1], panels[1]);
    EXPECT_DOUBLE_EQ(heights[2], panels[2]);
  }

  // The notice row keeps its height with nothing in it (neither the strip nor the line shown).
  State quiet = base_state("panels");
  quiet.hidden.insert("pick.armed");
  EXPECT_DOUBLE_EQ(row_heights(quiet)[1], 64.0);
}

TEST(ArControlPanelLayout, EveryPressableThingOfThePageIsOneTouchTargetHigh)
{
  // A button, a switch or a choice of the page is 64 px high, never less: the targets of a ray.
  const UiModel model = qar_rviz_streaming::make_ar_control_page_model();
  const ArTheme theme = ArTheme::dark();
  std::size_t checked = 0;
  qar_ui_model::walk_widgets(
    model.root, [&](const Widget & w, const Widget *, std::size_t) {
      using qar_ui_model::WidgetType;
      if (w.type == WidgetType::Button || w.type == WidgetType::Toggle ||
        w.type == WidgetType::Choice)
      {
        EXPECT_TRUE(w.compact) << w.id << " is compact: one target high, no caption row";
        const double h = qar_ui_model::measure_widget_height(w, theme);
        // A plain value readout of the pick topic is not pressable; the checks below are for
        // the controls only. The measure of a compact control is its touch target.
        EXPECT_DOUBLE_EQ(h, theme.touch_target_px) << w.id;
        ++checked;
      }
      return qar_ui_model::WalkControl::Continue;
    });
  EXPECT_GT(checked, 55u);
}
