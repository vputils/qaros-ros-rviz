// Copyright 2026 QuaternAR
// SPDX-License-Identifier: MIT
//
// What the AR control page shows: the snapshot of the desktop and the view of one person become
// the data document of the page, and only the paths that changed are sent.

#include "qar_rviz_streaming/ar_control_panel_state.hpp"

#include <chrono>
#include <set>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "qar_ui_model/type_description.hpp"

namespace
{

using qar_rviz_streaming::ArControlPanelState;
using qar_rviz_streaming::ArControlPanelView;
using qar_rviz_streaming::ArPickMode;
using qar_rviz_streaming::ConnectionState;
using qar_rviz_streaming::ControlList;
using qar_rviz_streaming::ControlPanelListEntry;
using qar_rviz_streaming::ControlPanelPanelEntry;
using qar_rviz_streaming::ControlPanelRvizToolEntry;
using qar_rviz_streaming::ControlPanelSnapshot;
using qar_rviz_streaming::ControlTab;
using qar_rviz_streaming::PanelArState;
using qar_rviz_streaming::ToolView;
using qar_rviz_streaming::TopicsFilter;
using qar_ui_model::PatchEntry;
using qar_ui_model::UiValue;
namespace ac = qar_rviz_streaming::ar_control;
using Clock = std::chrono::steady_clock;

const Clock::time_point kT0 = Clock::time_point{} + std::chrono::seconds(100);

Clock::time_point after(int ms)
{
  return kT0 + std::chrono::milliseconds(ms);
}

ControlPanelSnapshot live()
{
  ControlPanelSnapshot s;
  s.connection = ConnectionState::Live;
  return s;
}

ControlPanelPanelEntry panel(const std::string & key, const std::string & name,
  PanelArState state = PanelArState::Streaming, const std::string & size = "")
{
  ControlPanelPanelEntry entry;
  entry.key = key;
  entry.name = name;
  entry.state = state;
  entry.size_text = size;
  return entry;
}

std::vector<ControlPanelRvizToolEntry> default_tools()
{
  return {
    {"rviz_default_plugins/Interact", "Interact"},
    {"rviz_default_plugins/MoveCamera", "Move Camera"},
    {"rviz_default_plugins/Select", "Select"},
    {"rviz_default_plugins/FocusCamera", "Focus Camera"},
    {"rviz_default_plugins/Measure", "Measure"},
    {"rviz_default_plugins/SetInitialPose", "2D Pose Estimate"},
    {"rviz_default_plugins/SetGoal", "2D Goal Pose"},
    {"rviz_default_plugins/PublishPoint", "Publish Point"}};
}

const UiValue * at(const UiValue & document, const std::string & path)
{
  qar_ui_model::FieldPath parsed;
  std::string error;
  EXPECT_TRUE(qar_ui_model::FieldPath::parse(path, parsed, error)) << path << ": " << error;
  return qar_ui_model::get_path(document, parsed);
}

/// The value of @p path in @p document, or null when it is absent.
UiValue value_of(const ArControlPanelState & state, const std::string & path)
{
  const UiValue * v = at(state.document(), path);
  EXPECT_NE(v, nullptr) << path;
  return v != nullptr ? *v : UiValue();
}

bool changed(const std::vector<PatchEntry> & patch, const std::string & path)
{
  for (const PatchEntry & entry : patch) {
    if (entry.path == path) {
      return true;
    }
  }
  return false;
}

std::size_t leaf_count(const UiValue & value)
{
  if (!value.is_object()) {
    return 1;
  }
  std::size_t n = 0;
  for (const qar_ui_model::UiObjectEntry & entry : value.entries()) {
    n += leaf_count(entry.value);
  }
  return n;
}

}  // namespace

TEST(ArControlPanelState, TheFirstUpdatePublishesEveryPathOnceAndAnUnchangedOneNothing)
{
  ArControlPanelState state;
  const std::vector<PatchEntry> first = state.update(live(), ArControlPanelView{}, kT0);
  EXPECT_EQ(first.size(), leaf_count(state.document()));
  EXPECT_GT(first.size(), 150u);
  std::set<std::string> unique;
  for (const PatchEntry & entry : first) {
    EXPECT_TRUE(unique.insert(entry.path).second) << entry.path << " twice";
  }
  EXPECT_TRUE(state.update(live(), ArControlPanelView{}, after(250)).empty());
  EXPECT_TRUE(state.update(live(), ArControlPanelView{}, after(500)).empty());
}

TEST(ArControlPanelState, AResyncPatchReplacesTheWholeDocument)
{
  ArControlPanelState state;
  EXPECT_TRUE(state.resync_patch().empty()) << "nothing to send before the first update";
  state.update(live(), ArControlPanelView{}, kT0);
  const std::vector<PatchEntry> resync = state.resync_patch();
  ASSERT_EQ(resync.size(), 1u);
  EXPECT_TRUE(resync[0].path.empty());
  EXPECT_EQ(resync[0].value, state.document());
}

TEST(ArControlPanelState, TheWrapperUpdatesTheDefaultViewForTheHost)
{
  ArControlPanelState state;
  ControlPanelSnapshot s = live();
  s.panels = {panel("dock:A", "A")};
  const std::vector<PatchEntry> patch = state.update(s);
  EXPECT_FALSE(patch.empty());
  EXPECT_EQ(value_of(state, ac::kPathViewTab), UiValue("panels"));
  EXPECT_EQ(state.panel_key(0), "dock:A");
}

TEST(ArControlPanelState, TheViewIsWrittenIntoTheDocument)
{
  ArControlPanelState state;
  ArControlPanelView view;
  view.tab = ControlTab::Topics;
  view.filter = TopicsFilter::Chosen;
  view.group_path = {"/robot1"};
  state.update(live(), view, kT0);
  EXPECT_EQ(value_of(state, ac::kPathViewTab), UiValue("topics"));
  EXPECT_EQ(value_of(state, ac::kPathViewTopicsLevel), UiValue("list"));
  EXPECT_EQ(value_of(state, ac::kPathViewTopicsFilter), UiValue("chosen"));
  EXPECT_EQ(value_of(state, ac::kPathViewToolsLevel), UiValue("grid"));

  view.tab = ControlTab::Tools;
  const std::vector<PatchEntry> patch = state.update(live(), view, after(50));
  EXPECT_TRUE(changed(patch, ac::kPathViewTab));
  EXPECT_FALSE(changed(patch, ac::kPathViewTopicsLevel));
  EXPECT_EQ(patch.size(), 1u) << "only the tab moved";
}

TEST(ArControlPanelState, ThePanelsFillTheSlotsOfThePageOnShowInListOrder)
{
  ControlPanelSnapshot s = live();
  for (int i = 0; i < 16; ++i) {
    s.panels.push_back(panel("dock:P" + std::to_string(i), "Panel " + std::to_string(i)));
  }
  ArControlPanelState state;
  ArControlPanelView view;
  state.update(s, view, kT0);
  for (std::size_t slot = 0; slot < ac::kPanelSlots; ++slot) {
    EXPECT_EQ(state.panel_key(slot), "dock:P" + std::to_string(slot));
    EXPECT_EQ(value_of(state, ac::panel_path(slot, "show")), UiValue(true));
    EXPECT_EQ(
      value_of(state, ac::panel_path(slot, "title")), UiValue("Panel " + std::to_string(slot)));
  }
  view.panels_page = 1;
  state.update(s, view, after(50));
  for (std::size_t slot = 0; slot < 6; ++slot) {
    EXPECT_EQ(state.panel_key(slot), "dock:P" + std::to_string(10 + slot));
    EXPECT_EQ(value_of(state, ac::panel_path(slot, "show")), UiValue(true));
  }
  for (std::size_t slot = 6; slot < ac::kPanelSlots; ++slot) {
    EXPECT_TRUE(state.panel_key(slot).empty());
    EXPECT_EQ(value_of(state, ac::panel_path(slot, "show")), UiValue(false));
    EXPECT_TRUE(value_of(state, ac::panel_path(slot, "title")).is_null());
  }
  EXPECT_TRUE(state.panel_key(ac::kPanelSlots).empty()) << "a slot beyond the last is free";
  EXPECT_EQ(state.panel_title(0), "Panel 10");
}

TEST(ArControlPanelState, APageBeyondTheEndIsReadAsTheLastPage)
{
  ControlPanelSnapshot s = live();
  for (int i = 0; i < 12; ++i) {
    s.panels.push_back(panel("dock:P" + std::to_string(i), "Panel " + std::to_string(i)));
  }
  ArControlPanelState state;
  ArControlPanelView view;
  view.panels_page = 7;
  state.update(s, view, kT0);
  EXPECT_EQ(state.panel_key(0), "dock:P10");
  EXPECT_EQ(value_of(state, ac::kPathFooterText), UiValue("11-12 of 12"));
  EXPECT_EQ(value_of(state, ac::kPathFooterNextOn), UiValue(false));
  EXPECT_EQ(value_of(state, ac::kPathFooterPrevOn), UiValue(true));
}

TEST(ArControlPanelState, ATitleIsCutAtTwentyCharactersAndTheDetailHoldsTheSizeAndTheState)
{
  ControlPanelSnapshot s = live();
  s.panels = {
    panel("dock:A", "Tool Properties of the long kind", PanelArState::Streaming, "controls 2x"),
    panel("dock:B", "Views", PanelArState::Starting, "2x"),
    panel("dock:C", "Time", PanelArState::ClosedInAr, "native"),
    panel("dock:D", "Help", PanelArState::Hidden, ""),
    panel("dock:E", "Selection", PanelArState::Starting, ""),
    panel(
      "dock:F", "caf\xc3\xa9 caf\xc3\xa9 caf\xc3\xa9 caf\xc3\xa9 caf\xc3\xa9", PanelArState::Off,
      "")};
  ArControlPanelState state;
  state.update(s, ArControlPanelView{}, kT0);
  EXPECT_EQ(value_of(state, ac::panel_path(0, "title")), UiValue("Tool Properties of t..."));
  EXPECT_EQ(value_of(state, ac::panel_path(0, "detail")), UiValue("controls 2x"));
  EXPECT_EQ(value_of(state, ac::panel_path(1, "detail")), UiValue("2x - starting"));
  EXPECT_EQ(value_of(state, ac::panel_path(2, "detail")), UiValue("native - closed in AR"));
  EXPECT_EQ(value_of(state, ac::panel_path(3, "detail")), UiValue(""));
  EXPECT_EQ(value_of(state, ac::panel_path(4, "detail")), UiValue("starting"));
  // The cut counts characters and never splits one.
  EXPECT_EQ(
    value_of(state, ac::panel_path(5, "title")).as_string(),
    "caf\xc3\xa9 caf\xc3\xa9 caf\xc3\xa9 caf\xc3\xa9 ...");
  // The plain name, for the texts of answers, is not cut at twenty.
  EXPECT_EQ(state.panel_title(0), "Tool Properties of the long kind");
}

TEST(ArControlPanelState, OnFollowsTheArStateOfThePanel)
{
  ControlPanelSnapshot s = live();
  s.panels = {panel("a", "A", PanelArState::Off), panel("b", "B", PanelArState::Starting),
    panel("c", "C", PanelArState::Streaming), panel("d", "D", PanelArState::Hidden),
    panel("e", "E", PanelArState::ClosedInAr)};
  ArControlPanelState state;
  state.update(s, ArControlPanelView{}, kT0);
  const bool expected[] = {false, true, true, false, false};
  for (std::size_t slot = 0; slot < 5; ++slot) {
    EXPECT_EQ(value_of(state, ac::panel_path(slot, "on")), UiValue(expected[slot])) << slot;
  }
  EXPECT_STREQ(qar_rviz_streaming::to_string(PanelArState::ClosedInAr), "closed_in_ar");
  EXPECT_TRUE(qar_rviz_streaming::panel_state_is_on(PanelArState::Starting));
  EXPECT_FALSE(qar_rviz_streaming::panel_state_is_on(PanelArState::Hidden));
}

TEST(ArControlPanelState, ThePanelsTabListsFortyPanelsAndCountsTheRest)
{
  ControlPanelSnapshot s = live();
  for (int i = 0; i < 43; ++i) {
    s.panels.push_back(panel("dock:P" + std::to_string(i), "P" + std::to_string(i)));
  }
  ArControlPanelState state;
  ArControlPanelView view;
  view.panels_page = 3;
  state.update(s, view, kT0);
  EXPECT_EQ(state.panel_key(0), "dock:P30");
  EXPECT_EQ(state.panel_key(9), "dock:P39");
  EXPECT_EQ(value_of(state, ac::kPathFooterShow), UiValue(true));
  EXPECT_EQ(value_of(state, ac::kPathFooterText), UiValue("31-40 of 40 (3 more on the desktop)"));
  EXPECT_EQ(value_of(state, ac::kPathFooterNextOn), UiValue(false));
  view.panels_page = 9;
  state.update(s, view, after(50));
  EXPECT_EQ(state.panel_key(0), "dock:P30") << "the page beyond the list is the last one";
}

TEST(ArControlPanelState, TheStandardDisplaysDockHasNoSwitchAndIsNotCounted)
{
  ControlPanelSnapshot s = live();
  s.panels = {panel("dock:Displays", "Displays"), panel("dock:A", "A"),
    panel("hidden_displays", "Displays (AR)")};
  ArControlPanelState state;
  state.update(s, ArControlPanelView{}, kT0);
  EXPECT_EQ(state.panel_key(0), "dock:A");
  EXPECT_EQ(state.panel_key(1), "hidden_displays");
  EXPECT_TRUE(state.panel_key(2).empty());
  EXPECT_EQ(value_of(state, ac::kPathFooterShow), UiValue(false)) << "two entries: one page";
}

TEST(ArControlPanelState, ADuplicateAndAnEntryWithoutAKeyTakeNoSlot)
{
  ControlPanelSnapshot s = live();
  s.panels = {panel("a", "A"), panel("a", "A again"), panel("", "nameless"), panel("b", "B")};
  ArControlPanelState state;
  state.update(s, ArControlPanelView{}, kT0);
  EXPECT_EQ(state.panel_key(0), "a");
  EXPECT_EQ(state.panel_key(1), "b");
  EXPECT_TRUE(state.panel_key(2).empty());
  EXPECT_EQ(state.panel_title(0), "A");
}

TEST(ArControlPanelState, WithoutAQarosSessionNoListHasASlotAndTheNoticeSaysWhy)
{
  for (const ConnectionState connection : {ConnectionState::Offline, ConnectionState::Preview}) {
    ControlPanelSnapshot s;
    s.connection = connection;
    s.panels = {panel("dock:A", "A")};
    s.rviz_tools = default_tools();
    s.topic_entries = {ControlPanelListEntry{"/g", "/g (1)", "", true, false}};
    ArControlPanelState state;
    state.update(s, ArControlPanelView{}, kT0);
    EXPECT_EQ(value_of(state, ac::panel_path(0, "show")), UiValue(false));
    EXPECT_TRUE(state.panel_key(0).empty());
    EXPECT_EQ(value_of(state, ac::tool_path(0, "show")), UiValue(false));
    EXPECT_TRUE(state.tool_class_id(0).empty());
    EXPECT_EQ(value_of(state, ac::group_path(0, "show")), UiValue(false));
    EXPECT_EQ(value_of(state, ac::kPathFooterShow), UiValue(false));
    EXPECT_EQ(value_of(state, ac::kPathNoticeShow), UiValue(true));
    EXPECT_EQ(value_of(state, ac::kPathNoticeText), UiValue(ac::kNoticeNoLiveSession));
    EXPECT_EQ(value_of(state, ac::kPathNoticeLevel), UiValue("neutral"));
  }
}

TEST(ArControlPanelState, ConnectingPausedAndHubLostStillListTheDesktop)
{
  struct Case
  {
    ConnectionState state;
    const char * word;
    const char * notice;
    const char * level;
  };
  const Case cases[] = {
    {ConnectionState::Connecting, "connecting", ac::kNoticeConnecting, "warning"},
    {ConnectionState::Paused, "paused", ac::kNoticePaused, "warning"},
    {ConnectionState::HubLost, "hub_lost", ac::kNoticeHubLost, "warning"}};
  for (const Case & c : cases) {
    ControlPanelSnapshot s;
    s.connection = c.state;
    s.panels = {panel("dock:A", "A")};
    ArControlPanelState state;
    state.update(s, ArControlPanelView{}, kT0);
    EXPECT_EQ(value_of(state, ac::kPathConnection), UiValue(c.word));
    EXPECT_EQ(state.panel_key(0), "dock:A") << c.word;
    EXPECT_EQ(value_of(state, ac::kPathNoticeText), UiValue(c.notice)) << c.word;
    EXPECT_EQ(value_of(state, ac::kPathNoticeLevel), UiValue(c.level)) << c.word;
  }
  ControlPanelSnapshot s = live();
  ArControlPanelState state;
  state.update(s, ArControlPanelView{}, kT0);
  EXPECT_EQ(value_of(state, ac::kPathNoticeShow), UiValue(false))
    << "a connected QarOS session needs no words";
  EXPECT_STREQ(qar_rviz_streaming::to_string(ConnectionState::HubLost), "hub_lost");
}

TEST(ArControlPanelState, TheNoticeRowFollowsItsPriorities)
{
  ControlPanelSnapshot s = live();
  ArControlPanelState state;
  state.update(s, ArControlPanelView{}, kT0);
  EXPECT_EQ(value_of(state, ac::kPathNoticeShow), UiValue(false));

  s.last_error = "QarOS refused the panel";
  state.update(s, ArControlPanelView{}, after(50));
  EXPECT_EQ(value_of(state, ac::kPathNoticeShow), UiValue(true));
  EXPECT_EQ(value_of(state, ac::kPathNoticeLevel), UiValue("error"));
  EXPECT_EQ(value_of(state, ac::kPathNoticeText), UiValue("QarOS refused the panel"));

  // A refusal comes before the last error, the standing text comes last.
  s.refusal = "Not connected yet";
  state.update(s, ArControlPanelView{}, after(100));
  EXPECT_EQ(value_of(state, ac::kPathNoticeText), UiValue("Refused: Not connected yet"));
  s.connection = ConnectionState::Connecting;
  state.update(s, ArControlPanelView{}, after(150));
  EXPECT_EQ(value_of(state, ac::kPathNoticeText), UiValue("Refused: Not connected yet"));
  s.refusal.clear();
  state.update(s, ArControlPanelView{}, after(200));
  EXPECT_EQ(value_of(state, ac::kPathNoticeText), UiValue("QarOS refused the panel"));
  s.last_error.clear();
  state.update(s, ArControlPanelView{}, after(250));
  EXPECT_EQ(value_of(state, ac::kPathNoticeText), UiValue(ac::kNoticeConnecting));

  // While a mode is armed the pick strip stands in the row: no notice.
  s.refusal = "No pick is waiting";
  s.pick_mode = ArPickMode::Point;
  state.update(s, ArControlPanelView{}, after(300));
  EXPECT_EQ(value_of(state, ac::kPathNoticeShow), UiValue(false));
  EXPECT_EQ(value_of(state, ac::kPathPickArmed), UiValue(true));
}

TEST(ArControlPanelState, AnErrorTextIsCutAt200Bytes)
{
  ControlPanelSnapshot s = live();
  s.last_error = std::string(500, 'e');
  ArControlPanelState state;
  state.update(s, ArControlPanelView{}, kT0);
  const std::string text = value_of(state, ac::kPathNoticeText).as_string();
  EXPECT_EQ(text.size(), 200u);
  EXPECT_EQ(text.substr(197), "...");
  // A two-byte letter straddles the cut: the cut moves in front of it.
  s.last_error = std::string(196, 'a') + "\xc3\xa9" + std::string(10, 'b');
  state.update(s, ArControlPanelView{}, after(50));
  const std::string cut = value_of(state, ac::kPathNoticeText).as_string();
  EXPECT_EQ(cut, std::string(196, 'a') + "...");
}

TEST(ArControlPanelState, TheAnswerReplacesThePeers)
{
  ControlPanelSnapshot s = live();
  s.peers = 3;
  ArControlPanelState state;
  state.update(s, ArControlPanelView{}, kT0);
  EXPECT_EQ(value_of(state, ac::kPathAnswer), UiValue("Peers: 3"));
  s.answer = "Added /qar_demo/odom to Topics";
  state.update(s, ArControlPanelView{}, after(50));
  EXPECT_EQ(value_of(state, ac::kPathAnswer), UiValue("Added /qar_demo/odom to Topics"));
  s.answer.clear();
  state.update(s, ArControlPanelView{}, after(100));
  EXPECT_EQ(value_of(state, ac::kPathAnswer), UiValue("Peers: 3"));
}

TEST(ArControlPanelState, TheToolGridListsTheToolBarWithItsKindsAndTheArmedOne)
{
  ControlPanelSnapshot s = live();
  s.rviz_tools = default_tools();
  s.rviz_tools.push_back({"my_pkg/MyTool", "My own tool with a long name"});
  ArControlPanelState state;
  state.update(s, ArControlPanelView{}, kT0);
  const char * details[] = {"how to", "how to", "how to", "how to", "how to", "controls",
    "controls",
    "controls", "how to"};
  for (std::size_t slot = 0; slot < 9; ++slot) {
    EXPECT_EQ(value_of(state, ac::tool_path(slot, "show")), UiValue(true));
    EXPECT_EQ(value_of(state, ac::tool_path(slot, "detail")), UiValue(details[slot])) << slot;
    EXPECT_EQ(value_of(state, ac::tool_path(slot, "armed")), UiValue(false));
  }
  EXPECT_EQ(value_of(state, ac::tool_path(8, "title")), UiValue("My own tool with a l..."));
  EXPECT_EQ(state.tool_class_id(6), "rviz_default_plugins/SetGoal");
  EXPECT_EQ(state.tool_name(6), "2D Goal Pose");
  EXPECT_TRUE(state.tool_class_id(9).empty());
  EXPECT_EQ(value_of(state, ac::tool_path(9, "show")), UiValue(false));
  EXPECT_EQ(value_of(state, ac::kPathFooterShow), UiValue(false));

  // Arming a mode fills the button of its tool and says ARMED under its name.
  s.pick_mode = ArPickMode::NavGoal;
  const std::vector<PatchEntry> patch = state.update(s, ArControlPanelView{}, after(50));
  EXPECT_EQ(value_of(state, ac::tool_path(6, "armed")), UiValue(true));
  EXPECT_EQ(value_of(state, ac::tool_path(6, "detail")), UiValue("ARMED"));
  EXPECT_EQ(value_of(state, ac::tool_path(7, "armed")), UiValue(false));
  EXPECT_TRUE(changed(patch, ac::tool_path(6, "armed")));
  // A mode that only the desktop offers arms no button.
  s.pick_mode = ArPickMode::Off;
  s.pick_mode_other = true;
  s.pick_mode_other_name = "area (circle)";
  state.update(s, ArControlPanelView{}, after(100));
  for (std::size_t slot = 0; slot < 9; ++slot) {
    EXPECT_EQ(value_of(state, ac::tool_path(slot, "armed")), UiValue(false));
  }
}

TEST(ArControlPanelState, TheGridHoldsTwentyFourToolsAndSaysHowManyAreLeft)
{
  ControlPanelSnapshot s = live();
  for (int i = 0; i < 25; ++i) {
    s.rviz_tools.push_back({"pkg/T" + std::to_string(i), "T" + std::to_string(i)});
  }
  ArControlPanelState state;
  ArControlPanelView view;
  view.tab = ControlTab::Tools;
  state.update(s, view, kT0);
  EXPECT_EQ(value_of(state, ac::kPathFooterShow), UiValue(true));
  // The 25 tools of the bar and the 8 stock tools make 33; the grid keeps the first 24.
  EXPECT_EQ(value_of(state, ac::kPathFooterText), UiValue("1-12 of 24 (9 more on the desktop)"));
  view.tools_page = 1;
  state.update(s, view, after(50));
  EXPECT_EQ(state.tool_class_id(11), "pkg/T23");
  EXPECT_EQ(value_of(state, ac::kPathFooterText), UiValue("13-24 of 24 (9 more on the desktop)"));
  EXPECT_EQ(value_of(state, ac::kPathFooterNextOn), UiValue(false));
}

TEST(ArControlPanelState, TheStockToolsFollowTheToolBarAndAnEmptyBarStillListsThem)
{
  // A configuration lists the tools its bar holds (the demo scenes: Move Camera only): the grid
  // lists the bar first, then the stock tools it lacks, each once, in the order of RViz's own bar.
  ControlPanelSnapshot s = live();
  s.rviz_tools = {{"rviz_default_plugins/MoveCamera", "Move Camera"}, {"pkg/Mine", "Mine"}};
  ArControlPanelState state;
  state.update(s, ArControlPanelView{}, kT0);
  const std::vector<ControlPanelRvizToolEntry> listed = qar_rviz_streaming::listed_tools(s);
  ASSERT_EQ(listed.size(), 9u);
  EXPECT_EQ(listed[0].class_id, "rviz_default_plugins/MoveCamera");
  EXPECT_EQ(listed[1].class_id, "pkg/Mine");
  EXPECT_EQ(listed[2].class_id, "rviz_default_plugins/Interact");
  EXPECT_EQ(listed[3].class_id, "rviz_default_plugins/Select");
  EXPECT_EQ(listed[8].class_id, "rviz_default_plugins/PublishPoint");
  EXPECT_EQ(qar_rviz_streaming::listed_tool_count(s), 9u);
  for (std::size_t slot = 0; slot < 9; ++slot) {
    EXPECT_EQ(value_of(state, ac::tool_path(slot, "show")), UiValue(true)) << slot;
    EXPECT_EQ(state.tool_class_id(slot), listed[slot].class_id) << slot;
  }
  EXPECT_EQ(value_of(state, ac::tool_path(2, "title")), UiValue("Interact"));
  EXPECT_EQ(value_of(state, ac::tool_path(7, "title")), UiValue("2D Goal Pose"));
  EXPECT_EQ(value_of(state, ac::tool_path(9, "show")), UiValue(false));
  // Without a QarOS session nothing is listed, the stock tools included.
  ControlPanelSnapshot offline;
  EXPECT_TRUE(qar_rviz_streaming::listed_tools(offline).empty());
  EXPECT_EQ(qar_rviz_streaming::listed_tool_count(offline), 0u);
  // An empty bar: the eight stock tools.
  ControlPanelSnapshot bare = live();
  EXPECT_EQ(qar_rviz_streaming::listed_tool_count(bare), 8u);
  state.update(bare, ArControlPanelView{}, after(10));
  EXPECT_EQ(value_of(state, ac::kPathToolsEmptyShow), UiValue(false));
  EXPECT_EQ(value_of(state, ac::tool_path(0, "title")), UiValue("Interact"));
  EXPECT_EQ(value_of(state, ac::tool_path(7, "title")), UiValue("Publish Point"));
}

TEST(ArControlPanelState, ThePanelsAreEmptyWithoutADockAndFillWithOne)
{
  ArControlPanelState state;
  state.update(live(), ArControlPanelView{}, kT0);
  EXPECT_EQ(value_of(state, ac::kPathPanelsEmptyShow), UiValue(true));
  EXPECT_EQ(value_of(state, ac::kPathPanelsEmptyText), UiValue("No Qt panels"));
  ControlPanelSnapshot s = live();
  s.rviz_tools = default_tools();
  s.panels = {panel("dock:A", "A")};
  state.update(s, ArControlPanelView{}, after(50));
  EXPECT_EQ(value_of(state, ac::kPathToolsEmptyShow), UiValue(false));
  EXPECT_EQ(value_of(state, ac::kPathPanelsEmptyShow), UiValue(false));
}

TEST(ArControlPanelState, AnOpenToolWithControlsShowsItsNameItsControlsAndItsHelp)
{
  ControlPanelSnapshot s = live();
  s.rviz_tools = default_tools();
  ArControlPanelView view;
  view.tab = ControlTab::Tools;
  view.open_tool = "rviz_default_plugins/SetGoal";
  view.tool_view = ToolView::Controls;
  ArControlPanelState state;
  state.update(s, view, kT0);
  EXPECT_EQ(value_of(state, ac::kPathViewToolsLevel), UiValue("one"));
  EXPECT_EQ(value_of(state, ac::kPathViewToolView), UiValue("controls"));
  EXPECT_EQ(value_of(state, ac::kPathToolName), UiValue("2D Goal Pose"));
  EXPECT_EQ(value_of(state, ac::kPathToolHasControls), UiValue(true));
  EXPECT_EQ(value_of(state, ac::kPathToolHelpOnly), UiValue(false));
  EXPECT_EQ(value_of(state, ac::kPathToolArmed), UiValue("off"));
  EXPECT_EQ(value_of(state, ac::kPathToolAnim), UiValue("pose"));
  EXPECT_EQ(
    value_of(state, ac::help_path('l', 0)),
    UiValue("1. Choose Armed and aim the hand ray at the floor."));
  EXPECT_EQ(
    value_of(state, ac::help_path('l', 3)),
    UiValue("4. Release, then press Confirm to publish the pose."));
  for (std::size_t line = 0; line < 4; ++line) {
    EXPECT_EQ(value_of(state, ac::help_path('s', line)), UiValue(true));
  }
  EXPECT_EQ(value_of(state, ac::kPathFooterShow), UiValue(false)) << "no pager inside a tool";

  s.pick_mode = ArPickMode::NavGoal;
  state.update(s, view, after(50));
  EXPECT_EQ(value_of(state, ac::kPathToolArmed), UiValue("armed"));
  // Another mode armed: this tool reads off.
  s.pick_mode = ArPickMode::Point;
  state.update(s, view, after(100));
  EXPECT_EQ(value_of(state, ac::kPathToolArmed), UiValue("off"));
}

TEST(ArControlPanelState, AHelpToolOpenedOnTheDefaultViewShowsItsAnimationFirst)
{
  ControlPanelSnapshot s = live();
  s.rviz_tools = default_tools();
  ArControlPanelView view;
  view.open_tool = "rviz_default_plugins/Select";
  ArControlPanelState state;
  state.update(s, view, kT0);
  EXPECT_EQ(value_of(state, ac::kPathViewToolView), UiValue("animation"));
  EXPECT_EQ(value_of(state, ac::kPathToolAnim), UiValue("select"));
  // The text is one choice away, and a person who chose it keeps it.
  view.tool_view = ToolView::Text;
  view.last_help_view = ToolView::Text;
  state.update(s, view, after(50));
  EXPECT_EQ(value_of(state, ac::kPathViewToolView), UiValue("text"));
}

TEST(ArControlPanelState, AnOpenHelpToolShowsOnlyTextAndAnimationAndItsLines)
{
  ControlPanelSnapshot s = live();
  s.rviz_tools = default_tools();
  ArControlPanelView view;
  view.open_tool = "rviz_default_plugins/FocusCamera";
  view.tool_view = ToolView::Animation;
  ArControlPanelState state;
  state.update(s, view, kT0);
  EXPECT_EQ(value_of(state, ac::kPathToolHasControls), UiValue(false));
  EXPECT_EQ(value_of(state, ac::kPathToolHelpOnly), UiValue(true));
  EXPECT_EQ(value_of(state, ac::kPathViewToolView), UiValue("animation"));
  EXPECT_EQ(value_of(state, ac::kPathToolAnim), UiValue("focus"));
  EXPECT_EQ(value_of(state, ac::help_path('s', 0)), UiValue(true));
  EXPECT_EQ(value_of(state, ac::help_path('s', 1)), UiValue(true));
  EXPECT_EQ(value_of(state, ac::help_path('s', 2)), UiValue(false)) << "two lines";
  EXPECT_TRUE(value_of(state, ac::help_path('l', 2)).is_null());

  // A view the tool cannot show falls back to the last help view.
  view.tool_view = ToolView::Controls;
  view.last_help_view = ToolView::Animation;
  state.update(s, view, after(50));
  EXPECT_EQ(value_of(state, ac::kPathViewToolView), UiValue("animation"));
  view.last_help_view = ToolView::Text;
  state.update(s, view, after(100));
  EXPECT_EQ(value_of(state, ac::kPathViewToolView), UiValue("text"));
}

TEST(ArControlPanelState, AToolOfAPluginHasItsNameInTheTextAndTheStillPicture)
{
  ControlPanelSnapshot s = live();
  s.rviz_tools = {{"my_pkg/MyTool", "My Tool"}};
  ArControlPanelView view;
  view.open_tool = "my_pkg/MyTool";
  ArControlPanelState state;
  state.update(s, view, kT0);
  EXPECT_EQ(value_of(state, ac::kPathToolHelpOnly), UiValue(true));
  EXPECT_EQ(value_of(state, ac::kPathToolAnim), UiValue("still"));
  EXPECT_EQ(value_of(state, ac::help_path('l', 0)).as_string().rfind("My Tool is a tool", 0), 0u);
}

TEST(ArControlPanelState, AToolThatLeftTheToolBarClosesTheOneToolPage)
{
  ControlPanelSnapshot s = live();
  s.rviz_tools = default_tools();
  s.rviz_tools.push_back({"my_pkg/MyTool", "My Tool"});
  ArControlPanelView view;
  view.open_tool = "my_pkg/MyTool";
  ArControlPanelState state;
  state.update(s, view, kT0);
  EXPECT_EQ(value_of(state, ac::kPathViewToolsLevel), UiValue("one"));
  s.rviz_tools.pop_back();
  state.update(s, view, after(50));
  EXPECT_EQ(value_of(state, ac::kPathViewToolsLevel), UiValue("grid"));
  EXPECT_EQ(value_of(state, ac::kPathToolHasControls), UiValue(false));
  EXPECT_EQ(value_of(state, ac::kPathToolHelpOnly), UiValue(false));
  EXPECT_EQ(value_of(state, ac::kPathToolName), UiValue(""));
}

TEST(ArControlPanelState, ThePickCaptionFollowsTheMode)
{
  using qar_rviz_streaming::pick_caption;
  ControlPanelSnapshot s = live();
  EXPECT_EQ(pick_caption(s), "Choose Armed, then aim in the scene");
  s.pick_mode = ArPickMode::Point;
  EXPECT_EQ(pick_caption(s), "Point: aim and tap in the scene");
  s.pick_mode = ArPickMode::NavGoal;
  EXPECT_EQ(pick_caption(s), "Nav goal: press, drag to set the heading, release");
  s.pick_mode = ArPickMode::InitialPose;
  EXPECT_EQ(pick_caption(s), "Pose estimate: press, drag for the heading, release");
  s.pick_auto_confirm = true;
  EXPECT_EQ(
    pick_caption(s),
    "Pose estimate: press, drag for the heading, release - publishes at once");
  s.pick_auto_confirm = false;
  s.pick_error = "no floor under the ray";
  EXPECT_EQ(pick_caption(s), "Refused: no floor under the ray");
  s.pick_topic_dropped = true;
  EXPECT_EQ(pick_caption(s), "Topic changed: the waiting pick was dropped");
  s.pick_pending = true;
  s.pick_summary = "(1.20, 3.40)";
  EXPECT_EQ(pick_caption(s), "Waiting: (1.20, 3.40) - Confirm or Cancel");
  s.pick_pending = false;
  s.pick_topic_dropped = false;
  s.pick_error.clear();
  s.pick_mode = ArPickMode::Off;
  s.pick_mode_other = true;
  s.pick_mode_other_name = "area (circle)";
  EXPECT_EQ(pick_caption(s), "Armed on the desktop: area (circle)");
  s.pick_mode_other_name.clear();
  EXPECT_EQ(pick_caption(s), "Armed on the desktop: another mode");
}

TEST(ArControlPanelState, ThePickStripNamesTheToolAndStaysShort)
{
  ControlPanelSnapshot s = live();
  s.rviz_tools = default_tools();
  ArControlPanelState state;
  state.update(s, ArControlPanelView{}, kT0);
  EXPECT_EQ(value_of(state, ac::kPathPickArmed), UiValue(false));
  EXPECT_EQ(value_of(state, ac::kPathPickPending), UiValue(false));
  EXPECT_EQ(value_of(state, ac::kPathPickMode), UiValue("off"));

  s.pick_mode = ArPickMode::NavGoal;
  s.pick_pending = true;
  s.pick_summary = "(1.20, 3.40)";
  state.update(s, ArControlPanelView{}, after(50));
  EXPECT_EQ(value_of(state, ac::kPathPickArmed), UiValue(true));
  EXPECT_EQ(value_of(state, ac::kPathPickPending), UiValue(true));
  EXPECT_EQ(value_of(state, ac::kPathPickMode), UiValue("nav_goal"));
  EXPECT_EQ(
    value_of(state, ac::kPathPickStripCaption),
    UiValue("2D Goal Pose - Waiting: (1.20, 3.40)"));
  EXPECT_EQ(
    value_of(state, ac::kPathPickCaption), UiValue("Waiting: (1.20, 3.40) - Confirm or Cancel"));

  // The strip is two lines of small text: a longer caption is cut.
  s.pick_summary = std::string(100, 's');
  state.update(s, ArControlPanelView{}, after(100));
  const std::string strip = value_of(state, ac::kPathPickStripCaption).as_string();
  EXPECT_EQ(strip.size(), 72u);
  EXPECT_EQ(strip.substr(69), "...");

  // A tool bar that does not list the tool: the name of the mode is the default one.
  s.rviz_tools.clear();
  s.pick_summary = "p";
  s.pick_mode = ArPickMode::Point;
  state.update(s, ArControlPanelView{}, after(150));
  EXPECT_EQ(
    value_of(state, ac::kPathPickStripCaption).as_string().rfind("Publish Point - ", 0), 0u);
  // A mode of the desktop has no tool of the page: the caption stands alone.
  s.pick_mode = ArPickMode::Off;
  s.pick_mode_other = true;
  s.pick_mode_other_name = "area";
  state.update(s, ArControlPanelView{}, after(200));
  EXPECT_EQ(value_of(state, ac::kPathPickMode), UiValue("other"));
  EXPECT_EQ(value_of(state, ac::kPathPickStripCaption).as_string().rfind("Waiting: p", 0), 0u);
}

TEST(ArControlPanelState, TheTopicLineShowsWhileAModeIsArmedAndNoSwitchNamesTheTopic)
{
  ControlPanelSnapshot s = live();
  ArControlPanelState state;
  state.update(s, ArControlPanelView{}, kT0);
  EXPECT_EQ(value_of(state, ac::kPathPickTopicShow), UiValue(false));
  for (std::size_t slot = 0; slot < 4; ++slot) {
    EXPECT_EQ(value_of(state, ac::pick_topic_path(slot, "show")), UiValue(false));
  }

  s.pick_mode = ArPickMode::Point;
  s.pick_topic = "/clicked_point";
  s.pick_type = "PointStamped";
  s.pick_topic_options = {"/clicked_point", "/other"};
  s.pick_topic_index = 0;
  state.update(s, ArControlPanelView{}, after(50));
  EXPECT_EQ(value_of(state, ac::kPathPickTopic), UiValue("/clicked_point (PointStamped)"));
  EXPECT_EQ(value_of(state, ac::kPathPickTopicShow), UiValue(false)) << "a switch names it";
  EXPECT_EQ(value_of(state, ac::pick_topic_path(0, "show")), UiValue(true));
  EXPECT_EQ(value_of(state, ac::pick_topic_path(0, "title")), UiValue("/clicked_point"));
  EXPECT_EQ(value_of(state, ac::pick_topic_path(0, "on")), UiValue(true));
  EXPECT_EQ(value_of(state, ac::pick_topic_path(1, "on")), UiValue(false));
  EXPECT_EQ(value_of(state, ac::pick_topic_path(2, "show")), UiValue(false));

  // The topic in force is not among the offered ones: the line names it.
  s.pick_topic = "/elsewhere";
  s.pick_topic_index = 2;
  state.update(s, ArControlPanelView{}, after(100));
  EXPECT_EQ(value_of(state, ac::kPathPickTopicShow), UiValue(true));
  EXPECT_EQ(value_of(state, ac::pick_topic_path(0, "on")), UiValue(false));
}

TEST(ArControlPanelState, TheMoreTopicsLineShowsOnlyWithMoreThanFourOptions)
{
  ControlPanelSnapshot s = live();
  s.pick_mode = ArPickMode::NavGoal;
  s.pick_topic = "/a";
  s.pick_topic_options = {"/a", "/b", "/c", "/d", "/e", "/f"};
  ArControlPanelState state;
  state.update(s, ArControlPanelView{}, kT0);
  EXPECT_EQ(value_of(state, ac::kPathMoreTopicsShow), UiValue(true));
  EXPECT_EQ(value_of(state, ac::kPathMoreTopics), UiValue("2"));
  s.pick_topic_options = {"/a", "/b", "/c", "/d"};
  state.update(s, ArControlPanelView{}, after(50));
  EXPECT_EQ(value_of(state, ac::kPathMoreTopicsShow), UiValue(false));
  EXPECT_EQ(value_of(state, ac::kPathMoreTopics), UiValue(""));
}

TEST(ArControlPanelState, TheCopySizeChoiceReadsTheSettingInForce)
{
  ControlPanelSnapshot s = live();
  ArControlPanelState state;
  state.update(s, ArControlPanelView{}, kT0);
  EXPECT_EQ(value_of(state, ac::kPathArCopySize), UiValue("enlarged"));
  s.ar_copy_size = "native";
  state.update(s, ArControlPanelView{}, after(50));
  EXPECT_EQ(value_of(state, ac::kPathArCopySize), UiValue("native"));
  s.ar_copy_size = "nonsense";
  state.update(s, ArControlPanelView{}, after(100));
  EXPECT_EQ(value_of(state, ac::kPathArCopySize), UiValue("enlarged"))
    << "an unknown word is the default";
}

TEST(ArControlPanelState, TheTopicsTabShowsTheGroupsOfThePageAndTheStateOfThePanel)
{
  ControlPanelSnapshot s = live();
  for (int i = 0; i < 11; ++i) {
    s.topic_entries.push_back({"/g" + std::to_string(i), "/g" + std::to_string(i) + " (" +
        std::to_string(i + 1) + ")", "", true, false});
  }
  s.tf_on = true;
  s.topics_panel_shown = true;
  s.topics_tab_count = 2;
  s.topics_popped = 1;
  ArControlPanelState state;
  ArControlPanelView view;
  view.tab = ControlTab::Topics;
  state.update(s, view, kT0);
  EXPECT_EQ(value_of(state, ac::kPathTfOn), UiValue(true));
  EXPECT_EQ(value_of(state, ac::kPathTopicsPanelOn), UiValue(true));
  EXPECT_EQ(value_of(state, ac::kPathTopicsPanelDetail), UiValue("3 topics, 1 popped out"));
  for (std::size_t slot = 0; slot < 8; ++slot) {
    EXPECT_EQ(value_of(state, ac::group_path(slot, "show")), UiValue(true));
    EXPECT_EQ(state.group_key(slot), "/g" + std::to_string(slot));
  }
  EXPECT_EQ(value_of(state, ac::group_path(0, "title")), UiValue("/g0 (1)"));
  EXPECT_EQ(value_of(state, ac::kPathFooterText), UiValue("1-8 of 11"));
  view.groups_page = 1;
  state.update(s, view, after(50));
  EXPECT_EQ(state.group_key(0), "/g8");
  EXPECT_EQ(value_of(state, ac::group_path(3, "show")), UiValue(false));
  EXPECT_EQ(value_of(state, ac::kPathFooterText), UiValue("9-11 of 11"));

  s.topics_tab_count = 0;
  s.topics_popped = 0;
  s.topics_panel_shown = false;
  state.update(s, view, after(100));
  EXPECT_EQ(value_of(state, ac::kPathTopicsPanelDetail), UiValue("0 topics, 0 popped out"));
  s.topics_tab_count = 1;
  state.update(s, view, after(150));
  EXPECT_EQ(value_of(state, ac::kPathTopicsPanelDetail), UiValue("1 topic, 0 popped out"));
}

TEST(ArControlPanelState, InsideAGroupTheEntriesFillFiveSlotsAndGroupsKeepNoSlot)
{
  ControlPanelSnapshot s = live();
  s.topic_heading = "/robot1 (31)";
  s.topic_entries.push_back({"sensors", "sensors (14)", "", true, false});
  for (int i = 0; i < 7; ++i) {
    s.topic_entries.push_back({"/robot1/t" + std::to_string(i), "t" + std::to_string(i),
        "Odometry - odometry view", false, i == 2});
  }
  ArControlPanelState state;
  ArControlPanelView view;
  view.tab = ControlTab::Topics;
  view.group_path = {"/robot1"};
  state.update(s, view, kT0);
  EXPECT_EQ(value_of(state, ac::kPathViewTopicsLevel), UiValue("list"));
  EXPECT_EQ(value_of(state, ac::kPathListHeading), UiValue("/robot1 (31)"));
  EXPECT_EQ(value_of(state, ac::list_path(0, "is_group")), UiValue(true));
  EXPECT_EQ(value_of(state, ac::list_path(0, "is_topic")), UiValue(false));
  EXPECT_EQ(value_of(state, ac::list_path(1, "is_topic")), UiValue(true));
  EXPECT_EQ(value_of(state, ac::list_path(1, "detail")), UiValue("Odometry - odometry view"));
  EXPECT_EQ(value_of(state, ac::list_path(3, "on")), UiValue(true));
  EXPECT_EQ(state.entry_key(0), "sensors");
  EXPECT_EQ(state.entry_key(4), "/robot1/t3");
  // The groups of level one hold nothing while a group is open.
  EXPECT_EQ(value_of(state, ac::group_path(0, "show")), UiValue(false));
  EXPECT_TRUE(state.group_key(0).empty());
  EXPECT_EQ(value_of(state, ac::kPathFooterText), UiValue("1-5 of 8"));
  view.list_page = 1;
  state.update(s, view, after(50));
  EXPECT_EQ(state.entry_key(0), "/robot1/t4");
  EXPECT_TRUE(state.entry_key(3).empty());
  EXPECT_EQ(value_of(state, ac::kPathFooterText), UiValue("6-8 of 8"));
}

TEST(ArControlPanelState, TheEmptyStatesOfTheTopicsTabNameTheFilter)
{
  ControlPanelSnapshot s = live();
  ArControlPanelState state;
  ArControlPanelView view;
  view.tab = ControlTab::Topics;
  state.update(s, view, kT0);
  EXPECT_EQ(value_of(state, ac::kPathTopicsEmptyShow), UiValue(true));
  EXPECT_EQ(value_of(state, ac::kPathTopicsEmptyText), UiValue("No topics in the ROS graph yet"));
  EXPECT_EQ(value_of(state, ac::kPathTopicsEmptyDetail), UiValue(""));
  view.filter = TopicsFilter::Chosen;
  state.update(s, view, after(50));
  EXPECT_EQ(value_of(state, ac::kPathTopicsEmptyText), UiValue("No topics chosen yet"));
  EXPECT_EQ(
    value_of(state, ac::kPathTopicsEmptyDetail), UiValue("Open a group and switch a topic on"));
  view.filter = TopicsFilter::WithView;
  state.update(s, view, after(100));
  EXPECT_EQ(
    value_of(state, ac::kPathTopicsEmptyText),
    UiValue("No topic has a view of its own: choose All"));
  s.topic_entries.push_back({"/g", "/g (1)", "", true, false});
  state.update(s, view, after(150));
  EXPECT_EQ(value_of(state, ac::kPathTopicsEmptyShow), UiValue(false));
  // Inside a group there is no empty state of the groups.
  s.topic_entries.clear();
  view.group_path = {"/g"};
  state.update(s, view, after(200));
  EXPECT_EQ(value_of(state, ac::kPathTopicsEmptyShow), UiValue(false));
}

TEST(ArControlPanelState, TheChosenFilterFillsTheEntrySlotsAtTheFirstLevel)
{
  ControlPanelSnapshot s = live();
  for (int i = 0; i < 7; ++i) {
    s.topic_entries.push_back(
      {"/t" + std::to_string(i), "t" + std::to_string(i), "Odometry - odometry view", false, true});
  }
  s.topic_heading = "Chosen (7)";
  ArControlPanelState state;
  ArControlPanelView view;
  view.tab = ControlTab::Topics;
  view.filter = TopicsFilter::Chosen;
  state.update(s, view, kT0);
  EXPECT_EQ(value_of(state, ac::kPathViewTopicsLevel), UiValue("list"));
  EXPECT_EQ(value_of(state, ac::kPathListHeading), UiValue("Chosen (7)"));
  EXPECT_EQ(state.entry_key(0), "/t0");
  EXPECT_EQ(state.entry_key(4), "/t4");
  EXPECT_EQ(value_of(state, ac::list_path(0, "is_topic")), UiValue(true));
  EXPECT_EQ(value_of(state, ac::list_path(0, "on")), UiValue(true));
  EXPECT_TRUE(state.group_key(0).empty()) << "the group slots are free";
  EXPECT_EQ(value_of(state, ac::kPathFooterShow), UiValue(true));
  EXPECT_EQ(value_of(state, ac::kPathFooterText), UiValue("1-5 of 7"));
  view.list_page = 1;
  state.update(s, view, after(50));
  EXPECT_EQ(state.entry_key(0), "/t5");
  EXPECT_EQ(value_of(state, ac::list_path(2, "is_topic")), UiValue(false));
}

ControlPanelListEntry list_topic(
  const std::string & name, bool on, bool can_write, bool writable)
{
  ControlPanelListEntry entry;
  entry.key = name;
  entry.title = name;
  entry.on = on;
  entry.can_write = can_write;
  entry.writable = writable;
  return entry;
}

TEST(ArControlPanelState, ATopicThatHasAWritableViewShowsItsSwitchAndWhetherItIsOn)
{
  ControlPanelSnapshot s = live();
  s.topic_heading = "/g (4)";
  s.topic_entries.push_back({"sub", "sub (2)", "", true, false});
  s.topic_entries.push_back(list_topic("/g/cmd", true, true, true));
  s.topic_entries.push_back(list_topic("/g/odom", true, true, false));
  s.topic_entries.push_back(list_topic("/g/scan", false, true, false));
  s.topic_entries.push_back(list_topic("/g/svc", true, false, false));
  ArControlPanelState state;
  ArControlPanelView view;
  view.tab = ControlTab::Topics;
  view.group_path = {"/g"};
  state.update(s, view, kT0);

  // A group: the row is shown, neither switch of a topic is.
  EXPECT_EQ(value_of(state, ac::list_path(0, "show")), UiValue(true));
  EXPECT_EQ(value_of(state, ac::list_path(0, "can_write")), UiValue(false));
  EXPECT_EQ(value_of(state, ac::list_path(0, "writable")), UiValue(false));
  // In the panel with its writable view.
  EXPECT_EQ(value_of(state, ac::list_path(1, "can_write")), UiValue(true));
  EXPECT_EQ(value_of(state, ac::list_path(1, "writable")), UiValue(true));
  // In the panel read-only: the switch is shown and reads off.
  EXPECT_EQ(value_of(state, ac::list_path(2, "can_write")), UiValue(true));
  EXPECT_EQ(value_of(state, ac::list_path(2, "writable")), UiValue(false));
  // Not in the panel: the switch is shown and reads off.
  EXPECT_EQ(value_of(state, ac::list_path(3, "can_write")), UiValue(true));
  EXPECT_EQ(value_of(state, ac::list_path(3, "writable")), UiValue(false));
  // A topic without a writable view has no switch.
  EXPECT_EQ(value_of(state, ac::list_path(4, "can_write")), UiValue(false));
  // A slot beyond the list holds nothing and its row is hidden.
  EXPECT_EQ(value_of(state, ac::list_path(0, "show")), UiValue(true));
  s.topic_entries.resize(2);
  const std::vector<PatchEntry> patch = state.update(s, view, after(50));
  EXPECT_TRUE(changed(patch, ac::list_path(2, "show")));
  EXPECT_EQ(value_of(state, ac::list_path(2, "show")), UiValue(false));
  EXPECT_EQ(value_of(state, ac::list_path(2, "can_write")), UiValue(false));
  EXPECT_EQ(value_of(state, ac::list_path(2, "writable")), UiValue(false));
}

TEST(ArControlPanelState, TheDetailOfATopicThatSharesItsRowIsKeptToOneLine)
{
  ControlPanelSnapshot s = live();
  ControlPanelListEntry short_one = list_topic("/a", true, true, false);
  short_one.detail = "Odometry - odometry view";
  ControlPanelListEntry long_one = list_topic("/b", true, true, false);
  long_one.detail = "PoseWithCovarianceStamped - pose-with-covariance view";
  ControlPanelListEntry gone = list_topic("/c", true, true, false);
  gone.detail = "TransformStamped - transform-stamped view - not in the graph";
  ControlPanelListEntry no_switch = list_topic("/d", true, false, false);
  no_switch.detail = "PoseWithCovarianceStamped - pose-with-covariance view";
  s.topic_entries = {short_one, long_one, gone, no_switch};
  ArControlPanelState state;
  ArControlPanelView view;
  view.tab = ControlTab::Topics;
  view.filter = TopicsFilter::Chosen;
  state.update(s, view, kT0);
  EXPECT_EQ(value_of(state, ac::list_path(0, "detail")), UiValue("Odometry - odometry view"));
  const std::string cut_long = value_of(state, ac::list_path(1, "detail")).as_string();
  EXPECT_EQ(cut_long.size(), 32u);
  EXPECT_EQ(cut_long.substr(29), "...");
  EXPECT_EQ(cut_long.rfind("PoseWithCovarianceStamped", 0), 0u);
  // The words that matter more than the name of the view stay.
  const std::string kept = value_of(state, ac::list_path(2, "detail")).as_string();
  EXPECT_EQ(kept, "TransformSt... - not in the graph");
  // A topic without the switch has the whole width: the line is as it was.
  EXPECT_EQ(
    value_of(state, ac::list_path(3, "detail")),
    UiValue("PoseWithCovarianceStamped - pose-with-covariance view"));
}

TEST(ArControlPanelState, AWritableFlagWithoutTheTopicBeingInThePanelReadsOff)
{
  // A flag left over from a topic that was taken out must not light the switch.
  ControlPanelSnapshot s = live();
  s.topic_entries.push_back(list_topic("/cmd", false, true, true));
  ArControlPanelState state;
  ArControlPanelView view;
  view.tab = ControlTab::Topics;
  view.filter = TopicsFilter::Chosen;
  state.update(s, view, kT0);
  EXPECT_EQ(value_of(state, ac::list_path(0, "writable")), UiValue(false));
  EXPECT_FALSE(state.topic_writable_facts(0).writable);
}

TEST(ArControlPanelState, TheHostGetsTheFactsOfTheEntryOfASlotForThePlanOfTheWritableSwitch)
{
  using qar_rviz_streaming::plan_topic_writable;
  using qar_rviz_streaming::TopicWritableAction;
  ControlPanelSnapshot s = live();
  s.topic_entries.push_back({"sub", "sub (2)", "", true, false});
  s.topic_entries.push_back(list_topic("/cmd", true, true, true));
  s.topic_entries.push_back(list_topic("/odom", true, true, false));
  s.topic_entries.push_back(list_topic("/scan", false, true, false));
  s.topic_entries.push_back(list_topic("/svc", true, false, false));
  ArControlPanelState state;
  ArControlPanelView view;
  view.tab = ControlTab::Topics;
  view.group_path = {"/g"};
  state.update(s, view, kT0);

  EXPECT_FALSE(state.topic_writable_facts(0).is_topic) << "a group";
  const auto cmd = state.topic_writable_facts(1);
  EXPECT_TRUE(cmd.is_topic && cmd.can_write && cmd.chosen && cmd.writable);
  const auto odom = state.topic_writable_facts(2);
  EXPECT_TRUE(odom.is_topic && odom.can_write && odom.chosen && !odom.writable);
  const auto scan = state.topic_writable_facts(3);
  EXPECT_TRUE(scan.is_topic && scan.can_write && !scan.chosen && !scan.writable);
  EXPECT_FALSE(state.topic_writable_facts(4).can_write);
  EXPECT_FALSE(state.topic_writable_facts(5).is_topic) << "beyond the last slot";

  EXPECT_EQ(plan_topic_writable(cmd, false).action, TopicWritableAction::MakeReadOnly);
  EXPECT_EQ(plan_topic_writable(odom, true).action, TopicWritableAction::MakeWritable);
  EXPECT_EQ(plan_topic_writable(scan, true).action, TopicWritableAction::AddWritable);
  EXPECT_FALSE(plan_topic_writable(state.topic_writable_facts(4), true).ok);
  EXPECT_FALSE(plan_topic_writable(state.topic_writable_facts(0), true).ok);
}

TEST(ArControlPanelState, TheAutoConfirmSwitchFollowsTheSnapshot)
{
  ControlPanelSnapshot s = live();
  s.rviz_tools = default_tools();
  ArControlPanelState state;
  state.update(s, ArControlPanelView{}, kT0);
  EXPECT_EQ(value_of(state, ac::kPathPickAutoConfirm), UiValue(false));
  s.pick_auto_confirm = true;
  const std::vector<PatchEntry> patch = state.update(s, ArControlPanelView{}, after(50));
  EXPECT_TRUE(changed(patch, ac::kPathPickAutoConfirm));
  EXPECT_EQ(value_of(state, ac::kPathPickAutoConfirm), UiValue(true));
  // The switch reads on while no mode is armed: it is a rule for the next pick.
  EXPECT_EQ(value_of(state, ac::kPathPickArmed), UiValue(false));
}

TEST(ArControlPanelState, TheStripAndTheCaptionSayThatAPickIsPublishedAtOnce)
{
  using qar_rviz_streaming::pick_caption;
  ControlPanelSnapshot s = live();
  s.rviz_tools = default_tools();
  s.pick_auto_confirm = true;
  // Nothing armed: no mention.
  EXPECT_EQ(pick_caption(s), "Choose Armed, then aim in the scene");

  ArControlPanelState state;
  s.pick_mode = ArPickMode::Point;
  state.update(s, ArControlPanelView{}, kT0);
  EXPECT_EQ(
    value_of(state, ac::kPathPickStripCaption),
    UiValue("Publish Point - Point: aim and tap in the scene - publishes at once"));
  EXPECT_EQ(
    value_of(state, ac::kPathPickCaption).as_string(),
    "Point: aim and tap in the scene - publishes at once");

  // A longer caption is cut before the words, which are always there, within 72 bytes.
  s.pick_mode = ArPickMode::NavGoal;
  state.update(s, ArControlPanelView{}, after(50));
  const std::string strip = value_of(state, ac::kPathPickStripCaption).as_string();
  EXPECT_LE(strip.size(), 72u);
  EXPECT_EQ(strip.substr(strip.size() - 20), " - publishes at once");
  EXPECT_EQ(strip.rfind("2D Goal Pose - Nav goal", 0), 0u);

  // Off: the old strip.
  s.pick_auto_confirm = false;
  state.update(s, ArControlPanelView{}, after(100));
  EXPECT_EQ(
    value_of(state, ac::kPathPickStripCaption).as_string().find("publishes"), std::string::npos);
}

TEST(ArControlPanelState, TheFooterIsOnlyThereWhenThereIsMoreThanOnePage)
{
  ControlPanelSnapshot s = live();
  for (int i = 0; i < 10; ++i) {
    s.panels.push_back(panel("dock:P" + std::to_string(i), "P"));
  }
  ArControlPanelState state;
  state.update(s, ArControlPanelView{}, kT0);
  EXPECT_EQ(value_of(state, ac::kPathFooterShow), UiValue(false));
  EXPECT_EQ(value_of(state, ac::kPathFooterText), UiValue(""));
  s.panels.push_back(panel("dock:P10", "P"));
  state.update(s, ArControlPanelView{}, after(50));
  EXPECT_EQ(value_of(state, ac::kPathFooterShow), UiValue(true));
  EXPECT_EQ(value_of(state, ac::kPathFooterText), UiValue("1-10 of 11"));
  EXPECT_EQ(value_of(state, ac::kPathFooterPrevOn), UiValue(false));
  EXPECT_EQ(value_of(state, ac::kPathFooterNextOn), UiValue(true));
  EXPECT_EQ(
    qar_rviz_streaming::footer_text(1, 10, 11, 0), "11-11 of 11");
  EXPECT_EQ(qar_rviz_streaming::footer_text(0, 10, 0, 0), "0-0 of 0");
}

TEST(ArControlPanelState, ASlotThatChangedItsContentIsGuardedForHalfASecond)
{
  ControlPanelSnapshot s = live();
  s.panels = {panel("dock:A", "A"), panel("dock:B", "B"), panel("dock:C", "C")};
  ArControlPanelState state;
  state.update(s, ArControlPanelView{}, kT0);
  // The first content of a slot is not a change: nothing was on screen before it.
  EXPECT_FALSE(state.slot_changed_within(ControlList::Panels, 0, kT0));
  EXPECT_FALSE(state.slot_changed_within(ControlList::Panels, 1, kT0));

  // B leaves: C moves up into slot 1, and slot 2 is freed.
  s.panels = {panel("dock:A", "A"), panel("dock:C", "C")};
  state.update(s, ArControlPanelView{}, after(1000));
  EXPECT_FALSE(state.slot_changed_within(ControlList::Panels, 0, after(1100)));
  EXPECT_TRUE(state.slot_changed_within(ControlList::Panels, 1, after(1100)));
  EXPECT_TRUE(state.slot_changed_within(ControlList::Panels, 2, after(1100)));
  EXPECT_TRUE(state.slot_changed_within(ControlList::Panels, 1, after(1499)));
  EXPECT_FALSE(state.slot_changed_within(ControlList::Panels, 1, after(1500)));
  EXPECT_FALSE(state.slot_changed_within(ControlList::Panels, 1, after(5000)));
  // Another window, and a slot that does not exist.
  EXPECT_TRUE(state.slot_changed_within(
      ControlList::Panels, 1, after(1900), std::chrono::milliseconds(1000)));
  EXPECT_FALSE(state.slot_changed_within(ControlList::Panels, 99, after(1100)));
  EXPECT_FALSE(state.slot_changed_within(ControlList::Tools, 0, after(1100)));
}

TEST(ArControlPanelState, ChangingThePageMovesTheKeysAndSoStartsTheGuard)
{
  ControlPanelSnapshot s = live();
  for (int i = 0; i < 15; ++i) {
    s.panels.push_back(panel("dock:P" + std::to_string(i), "P"));
    s.rviz_tools.push_back({"pkg/T" + std::to_string(i), "T"});
  }
  ArControlPanelState state;
  ArControlPanelView view;
  state.update(s, view, kT0);
  view.panels_page = 1;
  state.update(s, view, after(2000));
  EXPECT_TRUE(state.slot_changed_within(ControlList::Panels, 0, after(2100)));
  EXPECT_FALSE(state.slot_changed_within(ControlList::Tools, 0, after(2100)));
  view.tools_page = 1;
  state.update(s, view, after(3000));
  EXPECT_TRUE(state.slot_changed_within(ControlList::Tools, 0, after(3100)));
  EXPECT_FALSE(state.slot_changed_within(ControlList::Panels, 0, after(3100)));
}

TEST(ArControlPanelState, TheAccessorsOfTheOldToolSwitchesAreEmpty)
{
  ControlPanelSnapshot s = live();
  qar_rviz_streaming::ControlPanelToolEntry tool;
  tool.panel_id = "tool_1";
  tool.name = "odom";
  tool.in_ar = true;
  tool.on = true;
  s.tools = {tool};
  ArControlPanelState state;
  state.update(s, ArControlPanelView{}, kT0);
  EXPECT_TRUE(state.tool_panel_id(0).empty());
  EXPECT_TRUE(state.tool_title(0).empty());
  // The AR tools are not on the page: they change no path.
  EXPECT_TRUE(state.update(live(), ArControlPanelView{}, after(50)).empty());
}


// --- The page of a pick tool while another pick tool is armed ------------------------------------

using qar_rviz_streaming::ControlPanelPickTopics;
using qar_rviz_streaming::PickNotice;

const char * const kPointTool = "rviz_default_plugins/PublishPoint";
const char * const kGoalTool = "rviz_default_plugins/SetGoal";

/// A live snapshot whose host filled the topics of every pick mode (Point, NavGoal, InitialPose).
ControlPanelSnapshot picks()
{
  ControlPanelSnapshot s = live();
  s.rviz_tools = default_tools();
  s.pick_modes[0] = ControlPanelPickTopics{
    "/clicked_point", "PointStamped", {"/clicked_point", "/robot1/clicked_point"}, 0};
  s.pick_modes[1] = ControlPanelPickTopics{
    "/goal_pose", "PoseStamped", {"/goal_pose", "/move_base_simple/goal"}, 0};
  s.pick_modes[2] = ControlPanelPickTopics{
    "/initialpose", "PoseWithCovarianceStamped", {"/initialpose"}, 0};
  return s;
}

/// Arms @p mode the way the host reports it: the mode and the topic fields of its topics.
void arm(ControlPanelSnapshot & s, ArPickMode mode)
{
  s.pick_mode = mode;
  const ControlPanelPickTopics & own = s.pick_modes[qar_rviz_streaming::pick_mode_slot(mode)];
  s.pick_topic = own.topic;
  s.pick_type = own.type;
  s.pick_topic_options = own.options;
  s.pick_topic_index = own.index;
}

ArControlPanelView opened(const char * class_id)
{
  ArControlPanelView view;
  view.tab = ControlTab::Tools;
  view.open_tool = class_id;
  view.tool_view = ToolView::Controls;
  return view;
}

TEST(ArControlPanelStatePickNotice, NothingArmedTheOpenedToolHasItsOwnCaptionAndSwitchesAllOff)
{
  ArControlPanelState state;
  state.update(picks(), opened(kPointTool), kT0);
  EXPECT_EQ(value_of(state, ac::kPathPickOtherShow), UiValue(false));
  EXPECT_EQ(value_of(state, ac::kPathToolArmed), UiValue("off"));
  EXPECT_EQ(
    value_of(state, ac::kPathPickCaption),
    UiValue("Publish Point is off. Choose Armed, then aim in the scene."));
  EXPECT_EQ(value_of(state, ac::pick_topic_path(0, "show")), UiValue(true));
  EXPECT_EQ(value_of(state, ac::pick_topic_path(0, "title")), UiValue("/clicked_point"));
  EXPECT_EQ(value_of(state, ac::pick_topic_path(1, "show")), UiValue(true));
  EXPECT_EQ(value_of(state, ac::pick_topic_path(2, "show")), UiValue(false));
  // Turning a switch on is what arms the tool: while it is not armed no switch reads on.
  EXPECT_EQ(value_of(state, ac::pick_topic_path(0, "on")), UiValue(false));
  EXPECT_EQ(value_of(state, ac::pick_topic_path(1, "on")), UiValue(false));
  EXPECT_EQ(value_of(state, ac::kPathPickTopicShow), UiValue(false));
}

TEST(ArControlPanelStatePickNotice, TheSameToolArmedHasNoNoticeAndItsSwitchReadsOn)
{
  ControlPanelSnapshot s = picks();
  arm(s, ArPickMode::Point);
  ArControlPanelState state;
  state.update(s, opened(kPointTool), kT0);
  EXPECT_EQ(value_of(state, ac::kPathPickOtherShow), UiValue(false));
  EXPECT_EQ(value_of(state, ac::kPathToolArmed), UiValue("armed"));
  EXPECT_EQ(value_of(state, ac::kPathPickCaption), UiValue("Point: aim and tap in the scene"));
  EXPECT_EQ(value_of(state, ac::pick_topic_path(0, "on")), UiValue(true));
  EXPECT_EQ(value_of(state, ac::pick_topic_path(1, "on")), UiValue(false));

  // The topic in force is the second: its switch is the one that reads on.
  s.pick_modes[0].index = 1;
  s.pick_modes[0].topic = "/robot1/clicked_point";
  arm(s, ArPickMode::Point);
  state.update(s, opened(kPointTool), after(50));
  EXPECT_EQ(value_of(state, ac::pick_topic_path(0, "on")), UiValue(false));
  EXPECT_EQ(value_of(state, ac::pick_topic_path(1, "on")), UiValue(true));
}

TEST(ArControlPanelStatePickNotice, TheSameToolWaitingKeepsItsCaptionAndTheStripHasNoHint)
{
  ControlPanelSnapshot s = picks();
  arm(s, ArPickMode::NavGoal);
  s.pick_pending = true;
  s.pick_summary = "goal x 1.20 y 0.40 yaw 30 deg";
  ArControlPanelState state;
  state.update(s, opened(kGoalTool), kT0);
  EXPECT_EQ(value_of(state, ac::kPathPickOtherShow), UiValue(false));
  EXPECT_EQ(
    value_of(state, ac::kPathPickCaption),
    UiValue("Waiting: goal x 1.20 y 0.40 yaw 30 deg - Confirm or Cancel"));
  // The strip has the buttons next to it: the hint is left out and the name leads.
  EXPECT_EQ(
    value_of(state, ac::kPathPickStripCaption),
    UiValue("2D Goal Pose - Waiting: goal x 1.20 y 0.40 yaw 30 deg"));
  EXPECT_EQ(
    qar_rviz_streaming::pick_caption(s, true), "Waiting: goal x 1.20 y 0.40 yaw 30 deg");
}

TEST(ArControlPanelStatePickNotice, AnotherToolArmedTheNoticeNamesItAndItsTopic)
{
  ControlPanelSnapshot s = picks();
  arm(s, ArPickMode::NavGoal);
  ArControlPanelState state;
  state.update(s, opened(kPointTool), kT0);
  EXPECT_EQ(value_of(state, ac::kPathPickOtherShow), UiValue(true));
  EXPECT_EQ(value_of(state, ac::kPathPickOtherTitle), UiValue("2D Goal Pose is armed"));
  EXPECT_EQ(
    value_of(state, ac::kPathPickOtherLine),
    UiValue("Your hand ray publishes goals to /goal_pose."));
  EXPECT_EQ(
    value_of(state, ac::kPathPickOtherHint),
    UiValue("Choose Armed below to use Publish Point instead."));
  // The opened tool is off, and its own topics are on offer: the armed tool's are not.
  EXPECT_EQ(value_of(state, ac::kPathToolArmed), UiValue("off"));
  EXPECT_EQ(
    value_of(state, ac::kPathPickCaption),
    UiValue("Publish Point is off. Choose Armed, then aim in the scene."));
  EXPECT_EQ(value_of(state, ac::pick_topic_path(0, "title")), UiValue("/clicked_point"));
  EXPECT_EQ(value_of(state, ac::pick_topic_path(1, "title")), UiValue("...licked_point"));
  EXPECT_EQ(value_of(state, ac::pick_topic_path(0, "on")), UiValue(false));
  EXPECT_EQ(value_of(state, ac::pick_topic_path(1, "on")), UiValue(false));
  // The strip still names the armed tool.
  EXPECT_EQ(
    value_of(state, ac::kPathPickStripCaption),
    UiValue("2D Goal Pose - Nav goal: press, drag to set the heading, release"));
}

// The idle strip of the longest tool name is whole: the cut of the strip (72 bytes) never takes
// the end of the hint of an armed tool.
TEST(ArControlPanelStatePickNotice, TheStripOfAnArmedPoseEstimateIsNotCut)
{
  ControlPanelSnapshot s = picks();
  arm(s, ArPickMode::InitialPose);
  ArControlPanelState state;
  state.update(s, opened(kGoalTool), kT0);
  const std::string strip = value_of(state, ac::kPathPickStripCaption).as_string();
  EXPECT_EQ(strip, "2D Pose Estimate - Pose estimate: press, drag for the heading, release");
  EXPECT_LE(strip.size(), 72u);
  EXPECT_EQ(strip.find("..."), std::string::npos) << "not cut";
}

TEST(ArControlPanelStatePickNotice, TheWordsOfTheNoticeFollowTheArmedMode)
{
  ControlPanelSnapshot s = picks();
  arm(s, ArPickMode::Point);
  PickNotice notice = qar_rviz_streaming::pick_notice(s, ArPickMode::NavGoal);
  EXPECT_TRUE(notice.show);
  EXPECT_EQ(notice.title, "Publish Point is armed");
  EXPECT_EQ(notice.line, "Your hand ray publishes points to /clicked_point.");
  EXPECT_EQ(notice.hint, "Choose Armed below to use 2D Goal Pose instead.");
  arm(s, ArPickMode::InitialPose);
  notice = qar_rviz_streaming::pick_notice(s, ArPickMode::Point);
  EXPECT_EQ(notice.title, "2D Pose Estimate is armed");
  EXPECT_EQ(notice.line, "Your hand ray publishes pose estimates to /initialpose.");
  EXPECT_EQ(notice.hint, "Choose Armed below to use Publish Point instead.");
  // A topic longer than 28 characters is cut at its left.
  s.pick_topic = "/a_very_long_namespace/robot_1/goal_pose";
  notice = qar_rviz_streaming::pick_notice(s, ArPickMode::Point);
  EXPECT_EQ(
    notice.line, "Your hand ray publishes pose estimates to ...mespace/robot_1/goal_pose.");
  // No topic known: the line names none.
  s.pick_topic.clear();
  s.pick_modes[2].topic.clear();
  s.pick_modes[2].options.clear();
  notice = qar_rviz_streaming::pick_notice(s, ArPickMode::Point);
  EXPECT_EQ(notice.line, "Your hand ray publishes pose estimates.");
  // The longest of the three titles fits the 34 characters the page has room for.
  s.pick_pending = true;
  notice = qar_rviz_streaming::pick_notice(s, ArPickMode::Point);
  EXPECT_EQ(notice.title, "2D Pose Estimate waits for Confirm");
  EXPECT_LE(notice.title.size(), 34u);
}

TEST(ArControlPanelStatePickNotice, AnotherToolHoldingAPickSaysItWaitsForConfirm)
{
  ControlPanelSnapshot s = picks();
  arm(s, ArPickMode::NavGoal);
  s.pick_pending = true;
  s.pick_summary = "goal x 1.20 y 0.40 yaw 30 deg";
  ArControlPanelState state;
  state.update(s, opened(kPointTool), kT0);
  EXPECT_EQ(value_of(state, ac::kPathPickOtherShow), UiValue(true));
  EXPECT_EQ(value_of(state, ac::kPathPickOtherTitle), UiValue("2D Goal Pose waits for Confirm"));
  EXPECT_EQ(
    value_of(state, ac::kPathPickOtherLine),
    UiValue("goal x 1.20 y 0.40 yaw 30 deg to /goal_pose"));
  EXPECT_EQ(
    value_of(state, ac::kPathPickOtherHint), UiValue("Press Confirm or Cancel at the top first."));
  EXPECT_EQ(
    value_of(state, ac::kPathPickStripCaption),
    UiValue("2D Goal Pose - Waiting: goal x 1.20 y 0.40 yaw 30 deg"));
  // An empty summary does not leave the line blank.
  s.pick_summary.clear();
  EXPECT_EQ(qar_rviz_streaming::pick_notice(s, ArPickMode::Point).line, "pick to /goal_pose");
}

TEST(ArControlPanelStatePickNotice, AModeOfTheDesktopHasItsOwnWords)
{
  ControlPanelSnapshot s = picks();
  s.pick_mode_other = true;
  s.pick_mode_other_name = "area (circle)";
  ArControlPanelState state;
  state.update(s, opened(kGoalTool), kT0);
  EXPECT_EQ(value_of(state, ac::kPathPickOtherShow), UiValue(true));
  EXPECT_EQ(
    value_of(state, ac::kPathPickOtherTitle), UiValue("area (circle) is armed on the desktop"));
  EXPECT_EQ(
    value_of(state, ac::kPathPickOtherLine),
    UiValue("The hand ray does not pick while it is armed."));
  EXPECT_EQ(
    value_of(state, ac::kPathPickOtherHint), UiValue("Choose Off at the top to end it."));
  EXPECT_EQ(value_of(state, ac::kPathToolArmed), UiValue("off"));
  EXPECT_EQ(value_of(state, ac::pick_topic_path(0, "title")), UiValue("/goal_pose"));
  EXPECT_EQ(value_of(state, ac::pick_topic_path(0, "on")), UiValue(false));
  s.pick_mode_other_name.clear();
  EXPECT_EQ(
    qar_rviz_streaming::pick_notice(s, ArPickMode::Point).title,
    "Another mode is armed on the desktop");
}

TEST(ArControlPanelStatePickNotice, NoPickToolOpenNoNoticeAndTheBlockFollowsTheArmedMode)
{
  ControlPanelSnapshot s = picks();
  arm(s, ArPickMode::NavGoal);
  ArControlPanelState state;
  // The grid of tools, and a tool with help only: no notice.
  state.update(s, ArControlPanelView{}, kT0);
  EXPECT_EQ(value_of(state, ac::kPathPickOtherShow), UiValue(false));
  EXPECT_EQ(value_of(state, ac::pick_topic_path(0, "title")), UiValue("/goal_pose"));
  EXPECT_EQ(value_of(state, ac::pick_topic_path(0, "on")), UiValue(true));
  state.update(s, opened("rviz_default_plugins/Interact"), after(50));
  EXPECT_EQ(value_of(state, ac::kPathPickOtherShow), UiValue(false));
  EXPECT_FALSE(qar_rviz_streaming::pick_notice(s, ArPickMode::Off).show);
}

TEST(ArControlPanelStatePickNotice, AHostThatFillsOnlyTheArmedModeStillShowsTheArmedToolsSwitches)
{
  // The flat fields of the snapshot are the armed mode's topics: a host that has not filled
  // ControlPanelSnapshot::pick_modes yet keeps the armed tool's page as it was.
  ControlPanelSnapshot s = live();
  s.rviz_tools = default_tools();
  s.pick_mode = ArPickMode::Point;
  s.pick_topic = "/clicked_point";
  s.pick_type = "PointStamped";
  s.pick_topic_options = {"/clicked_point", "/other"};
  ArControlPanelState state;
  state.update(s, opened(kPointTool), kT0);
  EXPECT_EQ(value_of(state, ac::pick_topic_path(0, "title")), UiValue("/clicked_point"));
  EXPECT_EQ(value_of(state, ac::pick_topic_path(0, "on")), UiValue(true));
  EXPECT_EQ(value_of(state, ac::kPathPickOtherShow), UiValue(false));
  // The page of a tool that is not armed has nothing of its own to show then.
  state.update(s, opened(kGoalTool), after(50));
  EXPECT_EQ(value_of(state, ac::kPathPickOtherShow), UiValue(true));
  EXPECT_EQ(value_of(state, ac::pick_topic_path(0, "show")), UiValue(false));
}

TEST(ArControlPanelStatePickNotice, ASwitchLabelIsCutAtItsLeftToFifteenCharacters)
{
  ControlPanelSnapshot s = picks();
  s.pick_modes[0].options = {"/clicked_point", "/a_much_longer_topic_name", "/short"};
  ArControlPanelState state;
  state.update(s, opened(kPointTool), kT0);
  EXPECT_EQ(value_of(state, ac::pick_topic_path(0, "title")), UiValue("/clicked_point"));
  const std::string cut = value_of(state, ac::pick_topic_path(1, "title")).as_string();
  EXPECT_EQ(cut, "...r_topic_name");
  EXPECT_EQ(cut.size(), 15u);
  EXPECT_EQ(value_of(state, ac::pick_topic_path(2, "title")), UiValue("/short"));
}

TEST(ArControlPanelStatePickNotice, NamesThatWouldReadAlikeKeepTheirNamespace)
{
  ControlPanelSnapshot s = picks();
  s.pick_modes[0].options = {
    "/clicked_point", "/robot1/clicked_point", "/robot2/clicked_point", "/a/b/c/d/clicked_point"};
  ArControlPanelState state;
  state.update(s, opened(kPointTool), kT0);
  EXPECT_EQ(value_of(state, ac::pick_topic_path(0, "title")), UiValue("/clicked_point"));
  EXPECT_EQ(value_of(state, ac::pick_topic_path(1, "title")), UiValue("/robot1...point"));
  EXPECT_EQ(value_of(state, ac::pick_topic_path(2, "title")), UiValue("/robot2...point"));
  EXPECT_EQ(value_of(state, ac::pick_topic_path(3, "title")), UiValue("/a...cked_point"));
  // No namespace short enough to keep: the cut at the left stays, alike or not.
  s.pick_modes[0].options = {
    "/a_long_namespace/one/clicked_point", "/a_long_namespace/two/clicked_point"};
  state.update(s, opened(kPointTool), after(50));
  EXPECT_EQ(value_of(state, ac::pick_topic_path(0, "title")), UiValue("...licked_point"));
  EXPECT_EQ(value_of(state, ac::pick_topic_path(1, "title")), UiValue("...licked_point"));
  // The full topic is still the one that is published to: the line names it when no switch does.
  EXPECT_EQ(s.pick_modes[0].options[1], "/a_long_namespace/two/clicked_point");
}

TEST(ArControlPanelStatePickNotice, TheTopicLineNamesATopicNoSwitchHoldsAlsoForAToolThatIsOff)
{
  ControlPanelSnapshot s = picks();
  s.pick_modes[0].topic = "/typed/elsewhere";
  s.pick_modes[0].index = 5;
  ArControlPanelState state;
  state.update(s, opened(kPointTool), kT0);
  EXPECT_EQ(value_of(state, ac::kPathPickTopicShow), UiValue(true));
  EXPECT_EQ(value_of(state, ac::kPathPickTopic), UiValue("/typed/elsewhere (PointStamped)"));
}

TEST(ArControlPanelStatePickNotice, EveryNoticePathChangesOnlyWhenItsTextDoes)
{
  ControlPanelSnapshot s = picks();
  arm(s, ArPickMode::NavGoal);
  ArControlPanelState state;
  state.update(s, opened(kPointTool), kT0);
  const std::vector<PatchEntry> again = state.update(s, opened(kPointTool), after(50));
  EXPECT_TRUE(again.empty());
  s.pick_pending = true;
  s.pick_summary = "s";
  const std::vector<PatchEntry> held = state.update(s, opened(kPointTool), after(100));
  EXPECT_TRUE(changed(held, ac::kPathPickOtherTitle));
  EXPECT_TRUE(changed(held, ac::kPathPickOtherLine));
  EXPECT_TRUE(changed(held, ac::kPathPickOtherHint));
  EXPECT_FALSE(changed(held, ac::kPathPickOtherShow));
}

TEST(ArControlPanelStatePickNotice, TheFactsOfATopicSwitchPressComeFromTheOpenedTool)
{
  ControlPanelSnapshot s = picks();
  arm(s, ArPickMode::NavGoal);
  s.pick_pending = true;
  qar_rviz_streaming::PickTopicSwitchFacts facts =
    qar_rviz_streaming::pick_topic_switch_facts(s, kPointTool);
  EXPECT_EQ(facts.tool_mode, ArPickMode::Point);
  EXPECT_EQ(facts.armed_mode, ArPickMode::NavGoal);
  EXPECT_FALSE(facts.armed_other);
  EXPECT_TRUE(facts.pick_pending);
  EXPECT_EQ(facts.option_count, 2u);
  EXPECT_EQ(facts.chosen_index, 0u);

  // No pick tool open: the armed mode is meant.
  facts = qar_rviz_streaming::pick_topic_switch_facts(s, "");
  EXPECT_EQ(facts.tool_mode, ArPickMode::Off);
  EXPECT_EQ(facts.option_count, 2u);
  facts = qar_rviz_streaming::pick_topic_switch_facts(s, "rviz_default_plugins/Interact");
  EXPECT_EQ(facts.tool_mode, ArPickMode::Off);

  // A host that fills only the armed mode: the other mode holds no option.
  ControlPanelSnapshot flat = live();
  flat.pick_mode = ArPickMode::Point;
  flat.pick_topic = "/p";
  flat.pick_topic_options = {"/p", "/q", "/r"};
  flat.pick_topic_index = 2;
  facts = qar_rviz_streaming::pick_topic_switch_facts(flat, kPointTool);
  EXPECT_EQ(facts.option_count, 3u);
  EXPECT_EQ(facts.chosen_index, 2u);
  EXPECT_EQ(qar_rviz_streaming::pick_topic_switch_facts(flat, kGoalTool).option_count, 0u);
}
