// Copyright 2026 QuaternAR
// SPDX-License-Identifier: MIT
//
// The view of one person on the AR control page: the tab, the pages, the open tool and the open
// group, and the commands that change them.

#include <gtest/gtest.h>

#include <cstddef>
#include <string>
#include <vector>

#include "qar_rviz_streaming/ar_control_panel_router.hpp"
#include "qar_rviz_streaming/ar_control_panel_state.hpp"
#include "qar_rviz_streaming/ar_control_panel_view.hpp"

namespace
{

using qar_rviz_streaming::ArControlPanelView;
using qar_rviz_streaming::ControlPanelCommand;
using qar_rviz_streaming::ControlPanelCommandKind;
using qar_rviz_streaming::ControlPanelListEntry;
using qar_rviz_streaming::ControlPanelPanelEntry;
using qar_rviz_streaming::ControlPanelRvizToolEntry;
using qar_rviz_streaming::ControlPanelSnapshot;
using qar_rviz_streaming::ConnectionState;
using qar_rviz_streaming::ControlTab;
using qar_rviz_streaming::ToolView;
using qar_rviz_streaming::TopicsFilter;
using Kind = qar_rviz_streaming::ControlPanelCommandKind;

ControlPanelSnapshot snapshot_with(std::size_t panels, std::size_t tools)
{
  ControlPanelSnapshot s;
  s.connection = ConnectionState::Live;
  for (std::size_t i = 0; i < panels; ++i) {
    s.panels.push_back({"dock:P" + std::to_string(i), "Panel " + std::to_string(i), {}, ""});
  }
  const char * names[] = {"Interact", "Move Camera", "Select", "Focus Camera", "Measure",
    "2D Pose Estimate", "2D Goal Pose", "Publish Point"};
  const char * classes[] = {"rviz_default_plugins/Interact", "rviz_default_plugins/MoveCamera",
    "rviz_default_plugins/Select", "rviz_default_plugins/FocusCamera",
    "rviz_default_plugins/Measure", "rviz_default_plugins/SetInitialPose",
    "rviz_default_plugins/SetGoal", "rviz_default_plugins/PublishPoint"};
  for (std::size_t i = 0; i < tools; ++i) {
    if (i < 8) {
      s.rviz_tools.push_back({classes[i], names[i]});
    } else {
      s.rviz_tools.push_back({"pkg/Tool" + std::to_string(i), "Tool " + std::to_string(i)});
    }
  }
  return s;
}

ControlPanelCommand command(Kind kind)
{
  ControlPanelCommand c;
  c.kind = kind;
  return c;
}

ControlPanelCommand step(int direction)
{
  ControlPanelCommand c = command(Kind::PageStep);
  c.page_step = direction;
  return c;
}

ControlPanelCommand open_tool(std::size_t slot)
{
  ControlPanelCommand c = command(Kind::OpenTool);
  c.slot = slot;
  return c;
}

ControlPanelCommand tool_view(ToolView view)
{
  ControlPanelCommand c = command(Kind::SetToolView);
  c.tool_view = view;
  return c;
}

ControlPanelCommand open_group(std::size_t slot, bool from_list)
{
  ControlPanelCommand c = command(Kind::OpenGroup);
  c.slot = slot;
  c.from_list = from_list;
  return c;
}

std::vector<ControlPanelListEntry> entries(std::size_t groups, std::size_t topics)
{
  std::vector<ControlPanelListEntry> list;
  for (std::size_t i = 0; i < groups; ++i) {
    list.push_back({"g" + std::to_string(i), "/g" + std::to_string(i), "", true, false});
  }
  for (std::size_t i = 0; i < topics; ++i) {
    list.push_back({"/t" + std::to_string(i), "t" + std::to_string(i), "Foo", false, false});
  }
  return list;
}

bool apply(
  const ControlPanelCommand & c, const ControlPanelSnapshot & s, ArControlPanelView & v,
  std::string * why = nullptr)
{
  std::string reason;
  const bool ok = qar_rviz_streaming::apply_view_command(c, s, v, reason);
  if (why != nullptr) {
    *why = reason;
  }
  return ok;
}

}  // namespace

TEST(ArControlPanelView, ANewViewIsTheFirstPageOfThePanelsTab)
{
  const ArControlPanelView view;
  EXPECT_EQ(view.tab, ControlTab::Panels);
  EXPECT_EQ(view.panels_page, 0u);
  EXPECT_EQ(view.tools_page, 0u);
  EXPECT_EQ(view.groups_page, 0u);
  EXPECT_EQ(view.list_page, 0u);
  EXPECT_TRUE(view.open_tool.empty());
  EXPECT_TRUE(view.group_path.empty());
  EXPECT_EQ(view.filter, TopicsFilter::All);
  EXPECT_EQ(view.tool_view, ToolView::Animation);
  EXPECT_EQ(view.last_help_view, ToolView::Animation);
  EXPECT_STREQ(view.tools_level(), "grid");
  EXPECT_STREQ(view.topics_level(), "groups");
}

TEST(ArControlPanelView, TheWordsOfTheViewRoundTrip)
{
  using namespace qar_rviz_streaming;
  for (const ControlTab tab : {ControlTab::Panels, ControlTab::Tools, ControlTab::Topics}) {
    ControlTab back = ControlTab::Panels;
    ASSERT_TRUE(control_tab_from_string(to_string(tab), back));
    EXPECT_EQ(back, tab);
  }
  for (const ToolView v : {ToolView::Controls, ToolView::Text, ToolView::Animation}) {
    ToolView back = ToolView::Controls;
    ASSERT_TRUE(tool_view_from_string(to_string(v), back));
    EXPECT_EQ(back, v);
  }
  for (const TopicsFilter f : {TopicsFilter::All, TopicsFilter::WithView, TopicsFilter::Chosen}) {
    TopicsFilter back = TopicsFilter::All;
    ASSERT_TRUE(topics_filter_from_string(to_string(f), back));
    EXPECT_EQ(back, f);
  }
  ControlTab tab = ControlTab::Tools;
  EXPECT_FALSE(control_tab_from_string("Panels", tab));
  EXPECT_FALSE(control_tab_from_string("", tab));
  EXPECT_EQ(tab, ControlTab::Tools);
  EXPECT_STREQ(to_string(TopicsFilter::WithView), "view");
}

TEST(ArControlPanelView, PagesAreCountedAndClamped)
{
  using namespace qar_rviz_streaming;
  EXPECT_EQ(page_count(0, 10), 1u);
  EXPECT_EQ(page_count(10, 10), 1u);
  EXPECT_EQ(page_count(11, 10), 2u);
  EXPECT_EQ(page_count(40, 10), 4u);
  EXPECT_EQ(clamp_page(0, 0, 10), 0u);
  EXPECT_EQ(clamp_page(3, 11, 10), 1u);
  EXPECT_EQ(clamp_page(1, 11, 10), 1u);
  EXPECT_EQ(slots_per_page(ControlList::Panels), 10u);
  EXPECT_EQ(slots_per_page(ControlList::Tools), 12u);
  EXPECT_EQ(slots_per_page(ControlList::Groups), 8u);
  EXPECT_EQ(slots_per_page(ControlList::Entries), 5u);
}

TEST(ArControlPanelView, ATabCommandSetsTheTabAndKeepsTheRest)
{
  ArControlPanelView view;
  view.panels_page = 1;
  view.open_tool = "rviz_default_plugins/SetGoal";
  ControlPanelCommand c = command(Kind::SetTab);
  c.tab = ControlTab::Topics;
  EXPECT_TRUE(apply(c, ControlPanelSnapshot{}, view));
  EXPECT_EQ(view.tab, ControlTab::Topics);
  EXPECT_EQ(view.panels_page, 1u);
  EXPECT_EQ(view.open_tool, "rviz_default_plugins/SetGoal") << "kept while another tab shows";
  c.tab = ControlTab::Panels;
  EXPECT_TRUE(apply(c, ControlPanelSnapshot{}, view));
  EXPECT_EQ(view.tab, ControlTab::Panels);
}

TEST(ArControlPanelView, PagingThePanelsStopsAtBothEnds)
{
  const ControlPanelSnapshot s = snapshot_with(23, 0);  // 3 pages
  ArControlPanelView view;
  EXPECT_TRUE(apply(step(-1), s, view));
  EXPECT_EQ(view.panels_page, 0u) << "no wrap-around";
  EXPECT_TRUE(apply(step(1), s, view));
  EXPECT_TRUE(apply(step(1), s, view));
  EXPECT_EQ(view.panels_page, 2u);
  EXPECT_TRUE(apply(step(1), s, view));
  EXPECT_EQ(view.panels_page, 2u) << "no wrap-around";
  EXPECT_TRUE(apply(step(-1), s, view));
  EXPECT_EQ(view.panels_page, 1u);
}

TEST(ArControlPanelView, ASmallerListPullsThePageBack)
{
  // The list shrank to 12 panels (2 pages) while the view stood on page 5: the next press reads
  // the last page that exists, and one step back goes to the page before it.
  const ControlPanelSnapshot s = snapshot_with(12, 0);
  ArControlPanelView view;
  view.panels_page = 5;
  EXPECT_TRUE(apply(step(1), s, view));
  EXPECT_EQ(view.panels_page, 1u);
  view.panels_page = 5;
  EXPECT_TRUE(apply(step(-1), s, view));
  EXPECT_EQ(view.panels_page, 0u);
}

TEST(ArControlPanelView, ThePagerOfThePanelsDoesNotCountTheStandardDisplaysDock)
{
  ControlPanelSnapshot s = snapshot_with(10, 0);  // exactly one page
  s.panels.push_back({"dock:Displays", "Displays", {}, ""});
  ArControlPanelView view;
  EXPECT_TRUE(apply(step(1), s, view));
  EXPECT_EQ(view.panels_page, 0u);
  s.panels.push_back({"dock:Extra", "Extra", {}, ""});
  EXPECT_TRUE(apply(step(1), s, view));
  EXPECT_EQ(view.panels_page, 1u);
}

TEST(ArControlPanelView, TheToolGridPagesByTwelveAndAnOpenToolHasNoPager)
{
  const ControlPanelSnapshot s = snapshot_with(0, 20);
  ArControlPanelView view;
  view.tab = ControlTab::Tools;
  EXPECT_TRUE(apply(step(1), s, view));
  EXPECT_EQ(view.tools_page, 1u);
  EXPECT_TRUE(apply(step(1), s, view));
  EXPECT_EQ(view.tools_page, 1u);
  view.open_tool = "rviz_default_plugins/Interact";
  EXPECT_TRUE(apply(step(-1), s, view));
  EXPECT_EQ(view.tools_page, 1u) << "one tool is open: nothing pages";
  // The grid lists at most 24 tools.
  const ControlPanelSnapshot many = snapshot_with(0, 40);
  view.open_tool.clear();
  view.tools_page = 0;
  EXPECT_TRUE(apply(step(1), many, view));
  EXPECT_TRUE(apply(step(1), many, view));
  EXPECT_EQ(view.tools_page, 1u);
}

TEST(ArControlPanelView, TheTopicsTabPagesTheGroupsAndThenTheEntries)
{
  ControlPanelSnapshot s = snapshot_with(0, 0);
  s.topic_entries = entries(20, 0);  // 3 pages of 8
  ArControlPanelView view;
  view.tab = ControlTab::Topics;
  EXPECT_TRUE(apply(step(1), s, view));
  EXPECT_TRUE(apply(step(1), s, view));
  EXPECT_TRUE(apply(step(1), s, view));
  EXPECT_EQ(view.groups_page, 2u);
  EXPECT_EQ(view.list_page, 0u);

  view.group_path = {"/g1"};
  s.topic_entries = entries(1, 11);  // 12 entries: 3 pages of 5
  EXPECT_TRUE(apply(step(1), s, view));
  EXPECT_EQ(view.list_page, 1u);
  EXPECT_EQ(view.groups_page, 2u) << "the page of the groups is kept";
  EXPECT_STREQ(view.topics_level(), "list");
}

TEST(ArControlPanelView, OpeningAToolWithControlsShowsItsControls)
{
  const ControlPanelSnapshot s = snapshot_with(0, 8);
  ArControlPanelView view;
  view.tab = ControlTab::Tools;
  EXPECT_TRUE(apply(open_tool(7), s, view));  // Publish Point
  EXPECT_EQ(view.open_tool, "rviz_default_plugins/PublishPoint");
  EXPECT_EQ(view.tool_view, ToolView::Controls);
  EXPECT_STREQ(view.tools_level(), "one");
  EXPECT_TRUE(apply(command(Kind::ToolBack), s, view));
  EXPECT_TRUE(view.open_tool.empty());
  EXPECT_STREQ(view.tools_level(), "grid");
}

TEST(ArControlPanelView, OpeningAHelpToolShowsTheLastHelpViewTheOtherToolLeftOff)
{
  const ControlPanelSnapshot s = snapshot_with(0, 8);
  ArControlPanelView view;
  EXPECT_TRUE(apply(open_tool(0), s, view));  // Interact
  EXPECT_EQ(view.tool_view, ToolView::Animation) << "a help tool opens on its animation";
  EXPECT_TRUE(apply(tool_view(ToolView::Text), s, view));
  EXPECT_EQ(view.last_help_view, ToolView::Text);
  EXPECT_TRUE(apply(command(Kind::ToolBack), s, view));
  EXPECT_TRUE(apply(open_tool(1), s, view));  // Move Camera
  EXPECT_EQ(view.tool_view, ToolView::Text) << "the choice of the person is carried over";
  // A tool with controls opens on its controls, and Controls is not a help view.
  EXPECT_TRUE(apply(command(Kind::ToolBack), s, view));
  EXPECT_TRUE(apply(open_tool(6), s, view));  // 2D Goal Pose
  EXPECT_EQ(view.tool_view, ToolView::Controls);
  EXPECT_TRUE(apply(tool_view(ToolView::Animation), s, view));
  EXPECT_TRUE(apply(tool_view(ToolView::Controls), s, view));
  EXPECT_EQ(view.last_help_view, ToolView::Animation);
}

TEST(ArControlPanelView, AToolSlotThatHoldsNothingIsRefused)
{
  // The bar holds five tools; the grid adds the three stock tools it lacks (slots 5 to 7).
  const ControlPanelSnapshot s = snapshot_with(0, 5);
  ArControlPanelView view;
  std::string why;
  EXPECT_FALSE(apply(open_tool(8), s, view, &why));
  EXPECT_EQ(why, "no tool in this slot");
  EXPECT_TRUE(view.open_tool.empty());
  EXPECT_FALSE(apply(open_tool(11), s, view, &why));
  EXPECT_TRUE(apply(open_tool(7), s, view, &why));
  EXPECT_EQ(view.open_tool, "rviz_default_plugins/PublishPoint");
  view.open_tool.clear();
  // Without a QarOS session the grid lists nothing.
  ControlPanelSnapshot offline = s;
  offline.connection = ConnectionState::Offline;
  EXPECT_FALSE(apply(open_tool(0), offline, view, &why));
  EXPECT_EQ(why, "no tool in this slot");
}

TEST(ArControlPanelView, TheSlotsOfThePageOnShowAreTheOnesThatOpen)
{
  const ControlPanelSnapshot s = snapshot_with(0, 15);
  ArControlPanelView view;
  view.tools_page = 1;
  EXPECT_TRUE(apply(open_tool(2), s, view));
  EXPECT_EQ(view.open_tool, "pkg/Tool14");
  std::string why;
  view.open_tool.clear();
  EXPECT_FALSE(apply(open_tool(3), s, view, &why)) << "page 2 holds three tools";
  // A page beyond the end is read as the last page.
  view.tools_page = 9;
  EXPECT_TRUE(apply(open_tool(0), s, view));
  EXPECT_EQ(view.open_tool, "pkg/Tool12");
}

TEST(ArControlPanelView, TheViewOfAToolIsCheckedAgainstTheTool)
{
  const ControlPanelSnapshot s = snapshot_with(0, 8);
  ArControlPanelView view;
  std::string why;
  EXPECT_FALSE(apply(tool_view(ToolView::Text), s, view, &why));
  EXPECT_EQ(why, "no tool is open");
  EXPECT_TRUE(apply(open_tool(2), s, view));  // Select
  EXPECT_FALSE(apply(tool_view(ToolView::Controls), s, view, &why));
  EXPECT_EQ(why, "this tool has no controls");
  EXPECT_EQ(view.tool_view, ToolView::Animation) << "the view stays as the refusal found it";
  EXPECT_TRUE(apply(tool_view(ToolView::Text), s, view));
  EXPECT_EQ(view.tool_view, ToolView::Text);
}

TEST(ArControlPanelView, AnotherFilterStartsTheListsAgain)
{
  ArControlPanelView view;
  view.groups_page = 2;
  view.list_page = 3;
  view.group_path = {"/robot1"};
  ControlPanelCommand c = command(Kind::SetTopicsFilter);
  c.filter = TopicsFilter::Chosen;
  EXPECT_TRUE(apply(c, ControlPanelSnapshot{}, view));
  EXPECT_EQ(view.filter, TopicsFilter::Chosen);
  EXPECT_EQ(view.groups_page, 0u);
  EXPECT_EQ(view.list_page, 0u);
}

TEST(ArControlPanelView, AGroupOpensFromTheGroupsAndASubGroupFromTheList)
{
  ControlPanelSnapshot s = snapshot_with(0, 0);
  s.connection = ConnectionState::Live;
  s.topic_entries = entries(10, 0);
  ArControlPanelView view;
  view.groups_page = 1;  // groups 8 and 9
  EXPECT_TRUE(apply(open_group(1, false), s, view));
  EXPECT_EQ(view.group_path, std::vector<std::string>{"g9"});
  EXPECT_EQ(view.groups_page, 0u);

  // Inside the group: two sub-groups and three topics.
  s.topic_entries = entries(2, 3);
  view.list_page = 0;
  EXPECT_TRUE(apply(open_group(1, true), s, view));
  EXPECT_EQ(view.group_path, (std::vector<std::string>{"g9", "g1"}));
  EXPECT_EQ(view.list_page, 0u);
}

TEST(ArControlPanelView, ASlotThatIsNoGroupIsRefused)
{
  ControlPanelSnapshot s;
  s.connection = ConnectionState::Live;
  s.topic_entries = entries(1, 3);
  ArControlPanelView view;
  view.group_path = {"g0"};
  std::string why;
  EXPECT_FALSE(apply(open_group(1, true), s, view, &why)) << "a topic is no group";
  EXPECT_EQ(why, "no group in this slot");
  EXPECT_FALSE(apply(open_group(4, true), s, view, &why));
  EXPECT_EQ(view.group_path, std::vector<std::string>{"g0"});
}

TEST(ArControlPanelView, GroupBackGoesUpOneLevelAndStaysAtTheTop)
{
  ArControlPanelView view;
  view.group_path = {"/robot1", "sensors"};
  view.list_page = 2;
  EXPECT_TRUE(apply(command(Kind::GroupBack), ControlPanelSnapshot{}, view));
  EXPECT_EQ(view.group_path, std::vector<std::string>{"/robot1"});
  EXPECT_EQ(view.list_page, 0u);
  EXPECT_TRUE(apply(command(Kind::GroupBack), ControlPanelSnapshot{}, view));
  EXPECT_TRUE(view.group_path.empty());
  EXPECT_TRUE(apply(command(Kind::GroupBack), ControlPanelSnapshot{}, view));
  EXPECT_TRUE(view.group_path.empty());
}

TEST(ArControlPanelView, TheChosenFilterShowsTheFlatListAtTheFirstLevel)
{
  ArControlPanelView view;
  EXPECT_TRUE(view.topics_at_groups());
  view.filter = TopicsFilter::Chosen;
  EXPECT_FALSE(view.topics_at_groups());
  EXPECT_STREQ(view.topics_level(), "list");
  view.group_path = {"/robot1"};
  EXPECT_STREQ(view.topics_level(), "list");
  view.group_path.clear();
  view.filter = TopicsFilter::WithView;
  EXPECT_STREQ(view.topics_level(), "groups");
}

TEST(ArControlPanelView, TheFlatChosenListIsPagedLikeAnyListOfEntries)
{
  ControlPanelSnapshot s = snapshot_with(0, 0);
  s.topic_entries = entries(0, 12);
  ArControlPanelView view;
  view.tab = ControlTab::Topics;
  view.filter = TopicsFilter::Chosen;
  EXPECT_TRUE(apply(step(+1), s, view));
  EXPECT_EQ(view.list_page, 1u);
  EXPECT_EQ(view.groups_page, 0u);
  EXPECT_TRUE(apply(step(+1), s, view));
  EXPECT_EQ(view.list_page, 2u);
  EXPECT_TRUE(apply(step(+1), s, view));
  EXPECT_EQ(view.list_page, 2u) << "12 entries at 5 a page are 3 pages";
  std::string why;
  EXPECT_FALSE(apply(open_group(0, true), s, view, &why)) << "the flat list holds no group";
  EXPECT_EQ(why, "no group in this slot");
}

TEST(ArControlPanelView, GroupBackOfTheFlatChosenListLeavesTheFilter)
{
  ArControlPanelView view;
  view.filter = TopicsFilter::Chosen;
  view.list_page = 2;
  EXPECT_TRUE(apply(command(Kind::GroupBack), ControlPanelSnapshot{}, view));
  EXPECT_EQ(view.filter, TopicsFilter::All);
  EXPECT_EQ(view.list_page, 0u);
  EXPECT_STREQ(view.topics_level(), "groups");
  view.filter = TopicsFilter::WithView;
  EXPECT_TRUE(apply(command(Kind::GroupBack), ControlPanelSnapshot{}, view));
  EXPECT_EQ(view.filter, TopicsFilter::WithView) << "only the flat list gives its filter up";
}

TEST(ArControlPanelView, OnlyTheViewCommandsAreViewCommands)
{
  using qar_rviz_streaming::is_view_command;
  for (const Kind kind : {Kind::SetTab, Kind::PageStep, Kind::OpenTool, Kind::ToolBack,
      Kind::SetToolView, Kind::SetTopicsFilter, Kind::OpenGroup, Kind::GroupBack})
  {
    EXPECT_TRUE(is_view_command(command(kind))) << qar_rviz_streaming::to_string(kind);
  }
  for (const Kind kind : {Kind::None, Kind::SetPickMode, Kind::ConfirmPick, Kind::CancelPick,
      Kind::SetPanelOn, Kind::SetToolOn, Kind::SetPickTopic, Kind::SetArCopySize, Kind::ArmTool,
      Kind::SetTfOn, Kind::SetTopicsPanelShown, Kind::SetTopicOn})
  {
    EXPECT_FALSE(is_view_command(command(kind))) << qar_rviz_streaming::to_string(kind);
    ArControlPanelView view;
    std::string why = "x";
    EXPECT_FALSE(apply(command(kind), ControlPanelSnapshot{}, view, &why));
    EXPECT_TRUE(why.empty()) << "not a refusal, only not a view command";
  }
}
