// Copyright 2026 QuaternAR
// SPDX-License-Identifier: MIT
//
// The AR state kept in the RViz configuration: reading and writing the record as text, the
// checks of each field, what is started after the first connect, the rule for the copy of
// Displays, and the copy between the configuration tree and the text. Standard library only.

#include "qar_rviz_streaming/ar_restore_state.hpp"

#include <map>
#include <string>
#include <vector>

#include <gtest/gtest.h>

namespace
{

using qar_rviz_streaming::ArCopySize;
using qar_rviz_streaming::ArPanelState;
using qar_rviz_streaming::ArRestorePlan;
using qar_rviz_streaming::ArStateConfigIo;
using qar_rviz_streaming::ArStateText;
using qar_rviz_streaming::ArToolState;
using qar_rviz_streaming::ConfigNode;
using qar_rviz_streaming::ConfigRecord;
using qar_rviz_streaming::RosEntityKind;
using qar_rviz_streaming::WatchedTopicState;

ArRestorePlan sample_plan()
{
  ArRestorePlan plan;
  plan.panels.push_back({"dock:Views", true, ArCopySize::Native});
  plan.panels.push_back({"qar_streaming_panel", true, std::nullopt});
  plan.panels.push_back({"hidden:Displays", false, std::nullopt});
  plan.panels.push_back({"dock:Time", false, ArCopySize::Enlarged});
  ArToolState twist;
  twist.kind = RosEntityKind::Topic;
  twist.name = "/cmd_vel";
  twist.type = "geometry_msgs/msg/Twist";
  twist.writable = true;
  twist.shown = false;
  twist.auto_send = false;
  plan.tools.push_back(twist);
  ArToolState service;
  service.kind = RosEntityKind::Service;
  service.name = "/qar_demo/trigger";
  service.type = "std_srvs/srv/Trigger";
  plan.tools.push_back(service);
  plan.watched.push_back({"/scan", "sensor_msgs/msg/LaserScan"});
  plan.watched.push_back({"/odom", "nav_msgs/msg/Odometry"});
  return plan;
}

void expect_same_plan(const ArRestorePlan & a, const ArRestorePlan & b)
{
  ASSERT_EQ(a.panels.size(), b.panels.size());
  for (std::size_t i = 0; i < a.panels.size(); ++i) {
    EXPECT_EQ(a.panels[i].key, b.panels[i].key);
    EXPECT_EQ(a.panels[i].on, b.panels[i].on) << a.panels[i].key;
    EXPECT_EQ(a.panels[i].size.has_value(), b.panels[i].size.has_value()) << a.panels[i].key;
    if (a.panels[i].size.has_value() && b.panels[i].size.has_value()) {
      EXPECT_EQ(*a.panels[i].size, *b.panels[i].size) << a.panels[i].key;
    }
  }
  ASSERT_EQ(a.tools.size(), b.tools.size());
  for (std::size_t i = 0; i < a.tools.size(); ++i) {
    EXPECT_EQ(a.tools[i].kind, b.tools[i].kind);
    EXPECT_EQ(a.tools[i].name, b.tools[i].name);
    EXPECT_EQ(a.tools[i].type, b.tools[i].type);
    EXPECT_EQ(a.tools[i].writable, b.tools[i].writable) << a.tools[i].name;
    EXPECT_EQ(a.tools[i].shown, b.tools[i].shown) << a.tools[i].name;
    EXPECT_EQ(a.tools[i].auto_send, b.tools[i].auto_send) << a.tools[i].name;
  }
  ASSERT_EQ(a.watched.size(), b.watched.size());
  for (std::size_t i = 0; i < a.watched.size(); ++i) {
    EXPECT_EQ(a.watched[i].name, b.watched[i].name);
    EXPECT_EQ(a.watched[i].type, b.watched[i].type);
  }
}

bool mentions(const std::vector<std::string> & warnings, const std::string & word)
{
  for (const std::string & warning : warnings) {
    if (warning.find(word) != std::string::npos) {
      return true;
    }
  }
  return false;
}

}  // namespace

TEST(ArRestoreState, RoundTripsPanelsToolsAndWatchedTopics)
{
  const ArRestorePlan plan = sample_plan();
  const ArStateText text = qar_rviz_streaming::make_ar_state(plan);
  EXPECT_EQ(text.version, "2");
  ASSERT_EQ(text.panels.size(), 4u);
  ASSERT_EQ(text.tools.size(), 2u);
  ASSERT_EQ(text.watched.size(), 2u);
  EXPECT_EQ(text.tools[0].at("Kind"), "topic");
  EXPECT_EQ(text.tools[0].at("Writable"), "true");
  EXPECT_EQ(text.tools[0].at("Shown"), "false");
  EXPECT_EQ(text.tools[0].at("Auto Send"), "false");
  EXPECT_EQ(text.tools[1].at("Kind"), "service");
  EXPECT_EQ(text.tools[1].count("Auto Send"), 0u) << "a tool without the switch writes none";

  std::vector<std::string> warnings;
  const ArRestorePlan read = qar_rviz_streaming::parse_ar_state(text, warnings);
  EXPECT_TRUE(warnings.empty()) << (warnings.empty() ? "" : warnings.front());
  expect_same_plan(plan, read);
  EXPECT_FALSE(read.empty());
  EXPECT_TRUE(ArRestorePlan().empty());
}

TEST(ArRestoreState, TheAutoSendSwitchOfAToolRoundTripsAndAnOldRecordHasNone)
{
  ArRestorePlan plan;
  ArToolState on;
  on.name = "/cmd_vel";
  on.type = "geometry_msgs/msg/Twist";
  on.writable = true;
  on.auto_send = true;
  ArToolState off = on;
  off.name = "/cmd_vel_b";
  off.auto_send = false;
  ArToolState none = on;
  none.name = "/cmd_vel_c";
  none.auto_send = std::nullopt;
  plan.tools = {on, off, none};
  const ArStateText text = qar_rviz_streaming::make_ar_state(plan);
  ASSERT_EQ(text.tools.size(), 3u);
  EXPECT_EQ(text.tools[0].at("Auto Send"), "true");
  EXPECT_EQ(text.tools[1].at("Auto Send"), "false");
  EXPECT_EQ(text.tools[2].count("Auto Send"), 0u);

  // Through the configuration tree and back: the switch survives a save and a load.
  ConfigNode tree;
  const ArStateConfigIo io{[&tree]() { return tree; }, [&tree](const ConfigNode & node) {
      tree = node;
    }};
  qar_rviz_streaming::store_ar_state_text(io, text);
  std::vector<std::string> warnings;
  const std::optional<ArStateText> loaded = qar_rviz_streaming::load_ar_state_text(io, warnings);
  ASSERT_TRUE(loaded.has_value());
  const ArRestorePlan read = qar_rviz_streaming::parse_ar_state(*loaded, warnings);
  EXPECT_TRUE(warnings.empty()) << (warnings.empty() ? "" : warnings.front());
  ASSERT_EQ(read.tools.size(), 3u);
  EXPECT_EQ(read.tools[0].auto_send, std::optional<bool>(true));
  EXPECT_EQ(read.tools[1].auto_send, std::optional<bool>(false));
  EXPECT_FALSE(read.tools[2].auto_send.has_value());

  // A record of an older config has no such field: the tool reads without a warning, and its page
  // starts with the global setting.
  ArStateText old_text;
  old_text.version = "2";
  old_text.tools.push_back(
    {{"Kind", "topic"}, {"Name", "/cmd_vel"}, {"Type", "geometry_msgs/msg/Twist"},
      {"Writable", "true"}, {"Shown", "true"}});
  warnings.clear();
  const ArRestorePlan old_plan = qar_rviz_streaming::parse_ar_state(old_text, warnings);
  EXPECT_TRUE(warnings.empty());
  ASSERT_EQ(old_plan.tools.size(), 1u);
  EXPECT_FALSE(old_plan.tools[0].auto_send.has_value());

  // A value that is no bool is named once and ignored; the tool itself is kept.
  ArStateText bad_text = old_text;
  bad_text.tools[0]["Auto Send"] = "maybe";
  warnings.clear();
  const ArRestorePlan bad = qar_rviz_streaming::parse_ar_state(bad_text, warnings);
  ASSERT_EQ(bad.tools.size(), 1u);
  EXPECT_FALSE(bad.tools[0].auto_send.has_value());
  EXPECT_TRUE(mentions(warnings, "Auto Send"));
  EXPECT_TRUE(bad.tools[0].writable);
}

TEST(ArRestoreState, SizeChoicesRoundTrip)
{
  ArRestorePlan plan;
  plan.panels.push_back({"dock:A", true, ArCopySize::Native});
  plan.panels.push_back({"dock:B", true, ArCopySize::Enlarged});
  plan.panels.push_back({"dock:C", true, std::nullopt});
  const ArStateText text = qar_rviz_streaming::make_ar_state(plan);
  EXPECT_EQ(text.panels[0].at("Size"), "native");
  EXPECT_EQ(text.panels[1].at("Size"), "enlarged");
  EXPECT_EQ(text.panels[2].count("Size"), 0u);  // absent = the global choice

  std::vector<std::string> warnings;
  const ArRestorePlan read = qar_rviz_streaming::parse_ar_state(text, warnings);
  EXPECT_TRUE(warnings.empty());
  ASSERT_EQ(read.panels.size(), 3u);
  ASSERT_TRUE(read.panels[0].size.has_value());
  EXPECT_EQ(*read.panels[0].size, ArCopySize::Native);
  ASSERT_TRUE(read.panels[1].size.has_value());
  EXPECT_EQ(*read.panels[1].size, ArCopySize::Enlarged);
  EXPECT_FALSE(read.panels[2].size.has_value());

  // A size with no On field is a choice for a panel that is off.
  ArStateText only_size;
  only_size.panels.push_back({{"Key", "dock:D"}, {"Size", " Native "}});
  const ArRestorePlan sized = qar_rviz_streaming::parse_ar_state(only_size, warnings);
  EXPECT_TRUE(warnings.empty());
  ASSERT_EQ(sized.panels.size(), 1u);
  EXPECT_FALSE(sized.panels[0].on);
  ASSERT_TRUE(sized.panels[0].size.has_value());
  EXPECT_EQ(*sized.panels[0].size, ArCopySize::Native);
}

TEST(ArRestoreState, ABadRecordIsSkippedWithAWarning)
{
  ArStateText text;
  text.version = "1";
  text.panels = {
    {{"Key", "dock:Views"}, {"On", "true"}},
    {{"On", "true"}},                                   // no Key
    {{"Key", "dock:Time"}, {"On", "maybe"}},            // bad On
    {{"Key", "dock:Tool Properties"}, {"Size", "huge"}},  // bad Size
    {{"Key", "video:/camera"}, {"On", "true"}},         // not an RViz panel
    {{"Key", "dock:Views"}, {"On", "false"}},           // listed before
    {{"Key", "dock:Selection"}, {"On", "1"}}};
  text.tools = {
    {{"Kind", "topic"}, {"Name", "/a"}, {"Type", "std_msgs/msg/Bool"}},
    {{"Kind", "stream"}, {"Name", "/b"}, {"Type", "std_msgs/msg/Bool"}},  // bad Kind
    {{"Kind", "topic"}, {"Name", "/c"}},                                  // no Type
    {{"Kind", "topic"}, {"Name", "/d e"}, {"Type", "std_msgs/msg/Bool"}},  // space in the name
    {{"Kind", "topic"}, {"Name", "/e"}, {"Type", "Bool"}},                // not a type name
    {{"Kind", "topic"}, {"Name", "/f"}, {"Type", "std_msgs/msg/Bool"}, {"Writable", "x"}},
    {{"Kind", "topic"}, {"Name", "/a"}, {"Type", "std_msgs/msg/Bool"}}};  // listed before
  text.watched = {
    {{"Name", "/scan"}, {"Type", "sensor_msgs/msg/LaserScan"}},
    {{"Name", "/scan"}},
    {{"Type", "sensor_msgs/msg/LaserScan"}}};

  std::vector<std::string> warnings;
  const ArRestorePlan plan = qar_rviz_streaming::parse_ar_state(text, warnings);

  ASSERT_EQ(plan.panels.size(), 2u);
  EXPECT_EQ(plan.panels[0].key, "dock:Views");
  EXPECT_TRUE(plan.panels[0].on);
  EXPECT_EQ(plan.panels[1].key, "dock:Selection");
  EXPECT_TRUE(plan.panels[1].on);
  ASSERT_EQ(plan.tools.size(), 1u);
  EXPECT_EQ(plan.tools[0].name, "/a");
  EXPECT_FALSE(plan.tools[0].writable);  // missing = read-only
  EXPECT_TRUE(plan.tools[0].shown);      // missing = shown
  ASSERT_EQ(plan.watched.size(), 1u);
  // One sentence per skipped record: 5 panels, 6 tools, 2 watched topics.
  EXPECT_EQ(warnings.size(), 13u);
  EXPECT_TRUE(mentions(warnings, "Panels record 2 skipped: it has no Key"));
  EXPECT_TRUE(mentions(warnings, "Panels record 3 skipped: On 'maybe'"));
  EXPECT_TRUE(mentions(warnings, "Panels record 4 skipped: Size 'huge'"));
  EXPECT_TRUE(mentions(warnings, "'video:/camera' is not an RViz panel"));
  EXPECT_TRUE(mentions(warnings, "Tools record 2 skipped: Kind 'stream'"));
  EXPECT_TRUE(mentions(warnings, "Watched Topics record 3 skipped"));
}

TEST(ArRestoreState, ANewerVersionIsReadWithAWarning)
{
  ArStateText text;
  text.version = "3";
  text.panels = {{{"Key", "dock:Views"}, {"On", "true"}, {"Opacity", "0.5"}}};
  std::vector<std::string> warnings;
  const ArRestorePlan plan = qar_rviz_streaming::parse_ar_state(text, warnings);
  ASSERT_EQ(plan.panels.size(), 1u);
  ASSERT_EQ(warnings.size(), 1u);  // the version; the new field is not judged
  EXPECT_NE(warnings[0].find("newer plugin (version 3)"), std::string::npos);

  // A version that is not a number is read as version 1.
  text.version = "two";
  warnings.clear();
  const ArRestorePlan odd = qar_rviz_streaming::parse_ar_state(text, warnings);
  EXPECT_EQ(odd.panels.size(), 1u);
  EXPECT_TRUE(mentions(warnings, "Version 'two' is not a version number"));
  EXPECT_TRUE(mentions(warnings, "field 'Opacity' is not known"));

  // No Version is read as an older record, silently.
  text.version.clear();
  text.panels = {{{"Key", "dock:Views"}}};
  warnings.clear();
  qar_rviz_streaming::parse_ar_state(text, warnings);
  EXPECT_TRUE(warnings.empty());
}

TEST(ArRestoreState, PanelsToStartKeepTheSavedOrder)
{
  ArRestorePlan plan;
  plan.panels.push_back({"dock:Views", true, std::nullopt});
  plan.panels.push_back({"dock:Time", false, ArCopySize::Native});
  plan.panels.push_back({"qar_streaming_panel", true, std::nullopt});
  plan.panels.push_back({"dock:Displays", true, std::nullopt});
  const std::vector<std::string> keys = qar_rviz_streaming::panels_to_start(plan, {});
  EXPECT_EQ(
    keys, (std::vector<std::string>{"dock:Views", "qar_streaming_panel", "dock:Displays"}));
}

TEST(ArRestoreState, PanelsToStartSkipQueuedStreamingAndTheDisplaysCopy)
{
  ArRestorePlan plan;
  plan.panels.push_back({"hidden:Displays", true, std::nullopt});
  plan.panels.push_back({"dock:Views", true, std::nullopt});
  plan.panels.push_back({"dock:Time", true, std::nullopt});
  plan.panels.push_back({"dock:Selection", true, std::nullopt});
  const std::vector<std::string> keys =
    qar_rviz_streaming::panels_to_start(plan, {"dock:Time", "dock:Other"});
  EXPECT_EQ(keys, (std::vector<std::string>{"dock:Views", "dock:Selection"}));
  EXPECT_TRUE(qar_rviz_streaming::panels_to_start(ArRestorePlan(), {}).empty());
}

TEST(ArRestoreState, AnExplicitOffOfTheDisplaysCopyWinsOverTheSetting)
{
  ArRestorePlan plan;
  plan.panels.push_back({"hidden:Displays", false, std::nullopt});
  EXPECT_FALSE(qar_rviz_streaming::hidden_displays_starts(plan, true));
  EXPECT_FALSE(qar_rviz_streaming::hidden_displays_starts(plan, false));
  plan.panels[0].on = true;
  EXPECT_TRUE(qar_rviz_streaming::hidden_displays_starts(plan, false));
}

TEST(ArRestoreState, NoEntryFollowsTheSetting)
{
  ArRestorePlan plan;
  plan.panels.push_back({"dock:Views", true, std::nullopt});
  EXPECT_TRUE(qar_rviz_streaming::hidden_displays_starts(plan, true));
  EXPECT_FALSE(qar_rviz_streaming::hidden_displays_starts(plan, false));
  EXPECT_TRUE(qar_rviz_streaming::hidden_displays_starts(ArRestorePlan(), true));
  EXPECT_EQ(qar_rviz_streaming::find_ar_panel_state(plan, "hidden:Displays"), nullptr);
  ASSERT_NE(qar_rviz_streaming::find_ar_panel_state(plan, "dock:Views"), nullptr);
}

TEST(ArRestoreState, NothingOfThePickIsInTheState)
{
  // The plan has no field for the pick mode, a waiting pick, the confirmation, the priming or
  // the selected tab; the text a plan makes names none of them.
  const ArStateText text = qar_rviz_streaming::make_ar_state(sample_plan());
  const auto has_field = [&text](const std::string & field) {
      for (const auto * list : {&text.panels, &text.tools, &text.watched}) {
        for (const ConfigRecord & record : *list) {
          if (record.count(field) != 0) {
            return true;
          }
        }
      }
      return false;
    };
  for (const char * field :
    {"Pick Mode", "Pick Target", "Publish without confirming", "Prime next frame",
      "Show advanced options", "Selected Tab"})
  {
    EXPECT_FALSE(has_field(field)) << field;
  }

  // A record that carries such a field is read without it, and says so.
  ArStateText hand_made;
  hand_made.version = "1";
  hand_made.panels = {{{"Key", "dock:Views"}, {"On", "true"}, {"Pick Mode", "point"}}};
  std::vector<std::string> warnings;
  const ArRestorePlan plan = qar_rviz_streaming::parse_ar_state(hand_made, warnings);
  ASSERT_EQ(plan.panels.size(), 1u);
  ASSERT_EQ(warnings.size(), 1u);
  EXPECT_NE(warnings[0].find("field 'Pick Mode' is not known and is ignored"), std::string::npos);
}

TEST(ArRestoreState, OnlyRvizPanelsHaveAKey)
{
  for (const char * key :
    {"qar_streaming_panel", "hidden:Displays", "dock:Views", "dock:Views#2"})
  {
    EXPECT_TRUE(qar_rviz_streaming::ar_state_panel_key(key)) << key;
  }
  for (const char * key :
    {"", "dock:", "video:/camera", "dialog:Add", "control:everybody", "tool:/cmd_vel", "Views"})
  {
    EXPECT_FALSE(qar_rviz_streaming::ar_state_panel_key(key)) << key;
  }
}

TEST(ArRestoreState, TooManyRecordsAreCutWithOneWarning)
{
  ArStateText text;
  for (std::size_t i = 0; i < qar_rviz_streaming::kArStateMaxRecords + 5; ++i) {
    text.panels.push_back({{"Key", "dock:P" + std::to_string(i)}, {"On", "true"}});
  }
  std::vector<std::string> warnings;
  const ArRestorePlan plan = qar_rviz_streaming::parse_ar_state(text, warnings);
  EXPECT_EQ(plan.panels.size(), qar_rviz_streaming::kArStateMaxRecords);
  EXPECT_EQ(warnings.size(), 1u);
}

TEST(ArRestoreState, TheRecordKeepsWhatIsOnAndTheSizeChoices)
{
  const std::map<std::string, ArCopySize> choices = {{"dock:Time", ArCopySize::Native}};
  const std::vector<qar_rviz_streaming::ArPanelLive> streams = {
    {"dock:Views", true}, {"dock:Tool Properties", false}, {"qar_streaming_panel", true},
    {"dialog:Add", true}, {"video:/cam", true}};
  const std::vector<ArPanelState> panels =
    qar_rviz_streaming::merge_ar_panels({}, streams, {"dock:Selection", "video:/x"}, choices, true);
  // On: Views, this panel and the queued Selection; Time only for its size; the dialog and the
  // video panel are not part of the record; a panel that is off is not listed.
  ASSERT_EQ(panels.size(), 4u);
  EXPECT_EQ(panels[0].key, "dock:Views");
  EXPECT_EQ(panels[1].key, "qar_streaming_panel");
  EXPECT_EQ(panels[2].key, "dock:Selection");
  EXPECT_TRUE(panels[2].on);
  EXPECT_EQ(panels[3].key, "dock:Time");
  EXPECT_FALSE(panels[3].on);
  ASSERT_TRUE(panels[3].size.has_value());
  EXPECT_EQ(*panels[3].size, ArCopySize::Native);
}

TEST(ArRestoreState, TheBaseIsKeptWhileNothingStreams)
{
  // No session: the plan of the configuration stays whole, with the size choices of the moment.
  std::vector<ArPanelState> base;
  base.push_back({"dock:Views", true, ArCopySize::Native});
  base.push_back({"dock:Time", true, std::nullopt});
  const std::map<std::string, ArCopySize> choices = {{"dock:Time", ArCopySize::Native}};
  const std::vector<ArPanelState> panels =
    qar_rviz_streaming::merge_ar_panels(base, {}, {}, choices, true);
  ASSERT_EQ(panels.size(), 2u);
  // Views lost its choice (the person went back to the global size); Time gained one.
  EXPECT_EQ(panels[0].key, "dock:Views");
  EXPECT_TRUE(panels[0].on);
  EXPECT_FALSE(panels[0].size.has_value());
  EXPECT_EQ(panels[1].key, "dock:Time");
  EXPECT_TRUE(panels[1].on);
  ASSERT_TRUE(panels[1].size.has_value());
  EXPECT_EQ(*panels[1].size, ArCopySize::Native);
}

TEST(ArRestoreState, ABaseIsOnlyGivenWhileThePlanWaitsAndKeepsItsPanels)
{
  // The plan of the configuration waits for the first connect: a panel that is off at the moment
  // (not streamed yet) does not clear its entry, and a panel that streams is on whatever the
  // plan said.
  std::vector<ArPanelState> base;
  base.push_back({"dock:Views", true, std::nullopt});
  base.push_back({"dock:Time", false, ArCopySize::Native});
  const std::vector<qar_rviz_streaming::ArPanelLive> streams = {
    {"dock:Views", false}, {"dock:Time", true}};
  const std::map<std::string, ArCopySize> choices = {{"dock:Time", ArCopySize::Native}};
  const std::vector<ArPanelState> panels =
    qar_rviz_streaming::merge_ar_panels(base, streams, {}, choices, true);
  ASSERT_EQ(panels.size(), 2u);
  EXPECT_EQ(panels[0].key, "dock:Views");
  EXPECT_TRUE(panels[0].on);
  EXPECT_EQ(panels[1].key, "dock:Time");
  EXPECT_TRUE(panels[1].on);
}

TEST(ArRestoreState, TheDisplaysCopyIsListedOnlyAgainstTheSetting)
{
  using qar_rviz_streaming::ArPanelLive;
  // The setting starts it: streaming is the default and not listed, a hidden copy is an off.
  EXPECT_TRUE(
    qar_rviz_streaming::merge_ar_panels({}, {ArPanelLive{"hidden:Displays", true}}, {}, {}, true)
    .empty());
  const std::vector<ArPanelState> off =
    qar_rviz_streaming::merge_ar_panels({}, {ArPanelLive{"hidden:Displays", false}}, {}, {}, true);
  ASSERT_EQ(off.size(), 1u);
  EXPECT_EQ(off[0].key, "hidden:Displays");
  EXPECT_FALSE(off[0].on);
  // The setting does not start it: off is the default, a copy the person started is an on.
  EXPECT_TRUE(
    qar_rviz_streaming::merge_ar_panels({}, {ArPanelLive{"hidden:Displays", false}}, {}, {}, false)
    .empty());
  const std::vector<ArPanelState> on =
    qar_rviz_streaming::merge_ar_panels({}, {ArPanelLive{"hidden:Displays", true}}, {}, {}, false);
  ASSERT_EQ(on.size(), 1u);
  EXPECT_TRUE(on[0].on);
  // A copy the person switched on again after an off that the plan had is not an entry any more.
  std::vector<ArPanelState> base;
  base.push_back({"hidden:Displays", false, std::nullopt});
  EXPECT_TRUE(
    qar_rviz_streaming::merge_ar_panels(base, {ArPanelLive{"hidden:Displays", true}}, {}, {}, true)
    .empty());
}

TEST(ArStateConfig, SaveThenLoadGivesTheSamePlan)
{
  // A fake tree that stands for the configuration of the panel: the flat settings are in it.
  ConfigNode tree;
  tree.set("Class", ConfigNode::make_value("qar_rviz_streaming/QarStreamingPanel"));
  tree.set("Settings Version", ConfigNode::make_value("4"));
  const ArStateConfigIo io{[&tree]() { return tree; }, [&tree](const ConfigNode & node) {
      tree = node;
    }};

  const ArRestorePlan plan = sample_plan();
  qar_rviz_streaming::store_ar_state_text(io, qar_rviz_streaming::make_ar_state(plan));

  // The flat keys stay, the record is a map with the three lists in the order of the example.
  ASSERT_NE(tree.find("Class"), nullptr);
  const ConfigNode * state = tree.find(qar_rviz_streaming::kArStateKey);
  ASSERT_NE(state, nullptr);
  EXPECT_EQ(state->kind, ConfigNode::Kind::Map);
  EXPECT_EQ(
    state->map_keys, (std::vector<std::string>{"Version", "Panels", "Tools", "Watched Topics"}));
  const ConfigNode * panels = state->find("Panels");
  ASSERT_NE(panels, nullptr);
  ASSERT_EQ(panels->list.size(), 4u);
  EXPECT_EQ(panels->list[0].map_keys, (std::vector<std::string>{"Key", "On", "Size"}));
  EXPECT_EQ(
    state->find("Tools")->list[0].map_keys,
    (std::vector<std::string>{"Kind", "Name", "Type", "Writable", "Shown", "Auto Send"}));
  EXPECT_EQ(
    state->find("Tools")->list[1].map_keys,
    (std::vector<std::string>{"Kind", "Name", "Type", "Writable", "Shown"}));

  std::vector<std::string> warnings;
  const std::optional<ArStateText> text = qar_rviz_streaming::load_ar_state_text(io, warnings);
  ASSERT_TRUE(text.has_value());
  EXPECT_TRUE(warnings.empty());
  const ArRestorePlan read = qar_rviz_streaming::parse_ar_state(*text, warnings);
  EXPECT_TRUE(warnings.empty());
  expect_same_plan(plan, read);

  // Saving again replaces the record and keeps one copy of it.
  qar_rviz_streaming::store_ar_state_text(io, qar_rviz_streaming::make_ar_state(ArRestorePlan()));
  int copies = 0;
  for (const std::string & key : tree.map_keys) {
    copies += key == qar_rviz_streaming::kArStateKey ? 1 : 0;
  }
  EXPECT_EQ(copies, 1);
  const ConfigNode * empty = tree.find(qar_rviz_streaming::kArStateKey);
  ASSERT_NE(empty, nullptr);
  EXPECT_EQ(empty->map_keys, (std::vector<std::string>{"Version"}));
}

TEST(ArStateConfig, NonValueChildrenAreSkipped)
{
  ConfigNode record;
  record.set("Key", ConfigNode::make_value("dock:Views"));
  record.set("On", ConfigNode::make_value("true"));
  ConfigNode nested;
  nested.set("Deep", ConfigNode::make_value("x"));
  record.set("Nested", nested);
  ConfigNode inner_list;
  inner_list.kind = ConfigNode::Kind::List;
  record.set("Inner", inner_list);

  ConfigNode panels;
  panels.kind = ConfigNode::Kind::List;
  panels.list.push_back(record);
  panels.list.push_back(ConfigNode::make_value("stray"));  // a list element that is no map

  ConfigNode state;
  state.set("Version", ConfigNode::make_value("1"));
  state.set("Panels", panels);
  state.set("Tools", ConfigNode::make_value("not a list"));
  ConfigNode tree;
  tree.set("AR State", state);

  std::vector<std::string> warnings;
  const std::optional<ArStateText> text = qar_rviz_streaming::read_ar_state_text(tree, warnings);
  ASSERT_TRUE(text.has_value());
  ASSERT_EQ(text->panels.size(), 2u);
  EXPECT_EQ(text->panels[0].size(), 2u);  // Key and On only
  EXPECT_EQ(text->panels[0].at("Key"), "dock:Views");
  EXPECT_TRUE(text->panels[1].empty());
  EXPECT_TRUE(text->tools.empty());
  EXPECT_TRUE(mentions(warnings, "field 'Nested' is not a plain value"));
  EXPECT_TRUE(mentions(warnings, "field 'Inner' is not a plain value"));
  EXPECT_TRUE(mentions(warnings, "Panels record 2 is not a map"));
  EXPECT_TRUE(mentions(warnings, "Tools is not a list"));

  // No record, an empty record node, a record that is not a map.
  warnings.clear();
  EXPECT_FALSE(qar_rviz_streaming::read_ar_state_text(ConfigNode(), warnings).has_value());
  ConfigNode empty_state;
  empty_state.set("AR State", ConfigNode());
  EXPECT_FALSE(qar_rviz_streaming::read_ar_state_text(empty_state, warnings).has_value());
  EXPECT_TRUE(warnings.empty());
  ConfigNode wrong;
  wrong.set("AR State", ConfigNode::make_value("on"));
  EXPECT_FALSE(qar_rviz_streaming::read_ar_state_text(wrong, warnings).has_value());
  EXPECT_TRUE(mentions(warnings, "AR State is not a map"));
}

// --- Version 2: the tab strip, the pop-outs and the layout of the Topics panel ---------------

namespace
{

using qar_rviz_streaming::ArLayoutState;
using qar_rviz_streaming::ArPlace;
using qar_rviz_streaming::ArTabRef;
using qar_rviz_streaming::ArTopicsLayoutInput;

ArToolState tool_of(
  RosEntityKind kind, const std::string & name, bool shown = true,
  const std::string & type = "pkg/msg/Type")
{
  ArToolState tool;
  tool.kind = kind;
  tool.name = name;
  tool.type = type;
  tool.shown = shown;
  return tool;
}

ConfigRecord tool_record(
  const std::string & name, const std::map<std::string, std::string> & extra = {})
{
  ConfigRecord record = {{"Kind", "topic"}, {"Name", name}, {"Type", "pkg/msg/Type"}};
  for (const auto & field : extra) {
    record[field.first] = field.second;
  }
  return record;
}

ArStateText v2_text()
{
  ArStateText text;
  text.version = "2";
  return text;
}

ArTabRef topic_tab(const std::string & name)
{
  ArTabRef ref;
  ref.name = name;
  return ref;
}

ArTabRef tf_tab()
{
  ArTabRef ref;
  ref.tf = true;
  return ref;
}

std::vector<std::string> strip_words(const qar_rviz_streaming::ArTopicsLayoutResult & result)
{
  std::vector<std::string> words;
  for (const auto & tab : result.strip) {
    words.push_back(qar_rviz_streaming::ar_tab_word(tab.ref));
  }
  return words;
}

}  // namespace

TEST(ArRestoreStateV2, TabAndPopOutRoundTripOnTheToolRecords)
{
  ArRestorePlan plan;
  ArToolState a = tool_of(RosEntityKind::Topic, "/a");
  a.tab = 1;
  ArToolState b = tool_of(RosEntityKind::Topic, "/b");
  b.pop_out = 3;
  ArToolState c = tool_of(RosEntityKind::Service, "/c", false);
  plan.tools = {a, b, c};
  const ArStateText text = qar_rviz_streaming::make_ar_state(plan);
  EXPECT_EQ(text.tools[0].at("Tab"), "1");
  EXPECT_EQ(text.tools[0].count("Pop Out"), 0u);
  EXPECT_EQ(text.tools[1].at("Pop Out"), "3");
  EXPECT_EQ(text.tools[1].count("Tab"), 0u);
  EXPECT_EQ(text.tools[2].count("Tab"), 0u);  // absent = after the tabs that have a position
  EXPECT_FALSE(plan.layout.has_value());
  EXPECT_TRUE(text.layout.empty());

  std::vector<std::string> warnings;
  const ArRestorePlan read = qar_rviz_streaming::parse_ar_state(text, warnings);
  EXPECT_TRUE(warnings.empty());
  ASSERT_EQ(read.tools.size(), 3u);
  EXPECT_EQ(read.tools[0].tab, std::optional<int>(1));
  EXPECT_EQ(read.tools[0].pop_out, 0);
  EXPECT_FALSE(read.tools[1].tab.has_value());
  EXPECT_EQ(read.tools[1].pop_out, 3);
  EXPECT_FALSE(read.tools[2].tab.has_value());
  EXPECT_FALSE(read.tools[2].shown);
  EXPECT_FALSE(read.layout.has_value());
}

TEST(ArRestoreStateV2, ALayoutWithEveryFieldRoundTrips)
{
  ArRestorePlan plan = sample_plan();
  ArLayoutState layout;
  layout.topics_shown = true;
  layout.active_tab = "topic:/cmd_vel";
  layout.main_tab = "topics";
  layout.topics_filter = "chosen";
  layout.help_view = "text";  // the saved choice wins over the default, the animation
  layout.tf_on = true;
  layout.tf_tab = 2;
  layout.tf_mode = "two";
  layout.tf_list = "az";
  layout.tf_rotation = "quat";
  layout.tf_a = "base_link";
  layout.tf_b = "map";
  layout.topics_place = ArPlace{-35.5, 0.12, 1.1};
  layout.ring_place[1] = ArPlace{60.0, 0.1, 1.06};
  layout.ring_place[3] = ArPlace{-100.0, -0.5, 2.25};
  plan.layout = layout;
  const ArStateText text = qar_rviz_streaming::make_ar_state(plan);
  ASSERT_EQ(text.layout.size(), 1u);
  const ConfigRecord & record = text.layout[0];
  EXPECT_EQ(record.at("Topics Shown"), "true");
  EXPECT_EQ(record.at("Active Tab"), "topic:/cmd_vel");
  EXPECT_EQ(record.at("TF Tab"), "2");
  EXPECT_EQ(record.count("TF Pop Out"), 0u);
  EXPECT_EQ(record.at("Topics Place"), "-35.5 0.12 1.10");
  EXPECT_EQ(record.at("Ring 2 Place"), "60.0 0.10 1.06");
  EXPECT_EQ(record.at("Ring 4 Place"), "-100.0 -0.50 2.25");
  EXPECT_EQ(record.count("Ring 1 Place"), 0u);
  EXPECT_EQ(record.count("Ring 3 Place"), 0u);

  // Through the configuration tree: the lists stand in the order of the example.
  ConfigNode tree;
  const ArStateConfigIo io{[&tree]() { return tree; }, [&tree](const ConfigNode & node) {
      tree = node;
    }};
  qar_rviz_streaming::store_ar_state_text(io, text);
  EXPECT_EQ(
    tree.find("AR State")->map_keys,
    (std::vector<std::string>{"Version", "Panels", "Tools", "Layout", "Watched Topics"}));
  std::vector<std::string> warnings;
  const std::optional<ArStateText> loaded = qar_rviz_streaming::load_ar_state_text(io, warnings);
  ASSERT_TRUE(loaded.has_value());
  const ArRestorePlan read = qar_rviz_streaming::parse_ar_state(*loaded, warnings);
  EXPECT_TRUE(warnings.empty()) << (warnings.empty() ? "" : warnings.front());
  expect_same_plan(plan, read);
  ASSERT_TRUE(read.layout.has_value());
  EXPECT_EQ(read.layout->active_tab, "topic:/cmd_vel");
  EXPECT_EQ(read.layout->main_tab, "topics");
  EXPECT_EQ(read.layout->topics_filter, "chosen");
  EXPECT_EQ(read.layout->help_view, "text");
  EXPECT_TRUE(read.layout->tf_on);
  EXPECT_EQ(read.layout->tf_tab, std::optional<int>(2));
  EXPECT_EQ(read.layout->tf_mode, "two");
  EXPECT_EQ(read.layout->tf_list, "az");
  EXPECT_EQ(read.layout->tf_rotation, "quat");
  EXPECT_EQ(read.layout->tf_a, "base_link");
  EXPECT_EQ(read.layout->tf_b, "map");
  EXPECT_EQ(read.layout->topics_place, std::optional<ArPlace>(ArPlace{-35.5, 0.12, 1.1}));
  EXPECT_FALSE(read.layout->ring_place[0].has_value());
  EXPECT_EQ(read.layout->ring_place[1], std::optional<ArPlace>(ArPlace{60.0, 0.1, 1.06}));
  EXPECT_EQ(read.layout->ring_place[3], std::optional<ArPlace>(ArPlace{-100.0, -0.5, 2.25}));
  EXPECT_FALSE(read.empty());
}

TEST(ArRestoreStateV2, AVersion1RecordBecomesTabsInRecordOrder)
{
  ArStateText text;
  text.version = "1";
  text.tools = {
    tool_record("/a", {{"Shown", "false"}}), tool_record("/b"),
    {{"Kind", "topic"}, {"Name", "/bad"}},  // skipped: no Type
    tool_record("/c")};
  std::vector<std::string> warnings;
  const ArRestorePlan plan = qar_rviz_streaming::parse_ar_state(text, warnings);
  EXPECT_EQ(warnings.size(), 1u);  // only the skipped record
  ASSERT_EQ(plan.tools.size(), 3u);
  EXPECT_EQ(plan.tools[0].tab, std::optional<int>(0));
  EXPECT_EQ(plan.tools[1].tab, std::optional<int>(1));
  EXPECT_EQ(plan.tools[2].tab, std::optional<int>(2));
  EXPECT_FALSE(plan.tools[0].shown);  // a hidden tab
  for (const ArToolState & tool : plan.tools) {
    EXPECT_EQ(tool.pop_out, 0);
  }
  // The Topics panel is shown because one tool was shown; the TF tree is off; the rest is default.
  ASSERT_TRUE(plan.layout.has_value());
  EXPECT_TRUE(plan.layout->topics_shown);
  EXPECT_FALSE(plan.layout->tf_on);
  EXPECT_EQ(plan.layout->main_tab, "panels");
  EXPECT_EQ(plan.layout->topics_filter, "all");
  EXPECT_EQ(plan.layout->help_view, "animation");
  EXPECT_TRUE(plan.layout->active_tab.empty());

  // The strip of that plan is the record order.
  const auto result = qar_rviz_streaming::apply_topics_layout(plan, nullptr);
  EXPECT_EQ(strip_words(result), (std::vector<std::string>{"topic:/a", "topic:/b", "topic:/c"}));
  EXPECT_TRUE(result.warnings.empty());

  // All tools hidden: the panel stays hidden. No tools: no layout at all.
  ArStateText hidden;
  hidden.version = "1";
  hidden.tools = {tool_record("/a", {{"Shown", "false"}})};
  warnings.clear();
  const ArRestorePlan hidden_plan = qar_rviz_streaming::parse_ar_state(hidden, warnings);
  ASSERT_TRUE(hidden_plan.layout.has_value());
  EXPECT_FALSE(hidden_plan.layout->topics_shown);
  ArStateText none;
  none.version = "1";
  none.panels = {{{"Key", "dock:Views"}, {"On", "true"}}};
  EXPECT_FALSE(qar_rviz_streaming::parse_ar_state(none, warnings).layout.has_value());
  EXPECT_TRUE(warnings.empty());
}

TEST(ArRestoreStateV2, ABadPopOutIsIgnoredAndTheToolStaysInTheStrip)
{
  ArStateText text = v2_text();
  text.tools = {
    tool_record("/zero", {{"Pop Out", "0"}}), tool_record("/thirteen", {{"Pop Out", "13"}}),
    tool_record("/word", {{"Pop Out", "x"}}), tool_record("/ok", {{"Pop Out", "4"}})};
  std::vector<std::string> warnings;
  const ArRestorePlan plan = qar_rviz_streaming::parse_ar_state(text, warnings);
  ASSERT_EQ(plan.tools.size(), 4u);  // the records are kept
  EXPECT_EQ(plan.tools[0].pop_out, 0);
  EXPECT_EQ(plan.tools[1].pop_out, 0);
  EXPECT_EQ(plan.tools[2].pop_out, 0);
  EXPECT_EQ(plan.tools[3].pop_out, 4);
  ASSERT_EQ(warnings.size(), 3u);
  EXPECT_TRUE(mentions(warnings, "Tools record 1: Pop Out '0' is not a slot from 1 to 12"));
  EXPECT_TRUE(mentions(warnings, "Tools record 2: Pop Out '13'"));
  EXPECT_TRUE(mentions(warnings, "Tools record 3: Pop Out 'x'"));
}

TEST(ArRestoreStateV2, EveryRingSlotUpToTheTabLimitIsAPopOutSlot)
{
  EXPECT_EQ(qar_rviz_streaming::kArRingSlots, 12);
  ArStateText text = v2_text();
  text.tools = {
    tool_record("/five", {{"Pop Out", "5"}}), tool_record("/eleven", {{"Pop Out", "11"}}),
    tool_record("/twelve", {{"Pop Out", "12"}}), tool_record("/strip", {})};
  text.layout = {{{"TF On", "true"}, {"TF Pop Out", "9"}}};
  std::vector<std::string> warnings;
  const ArRestorePlan plan = qar_rviz_streaming::parse_ar_state(text, warnings);
  EXPECT_TRUE(warnings.empty());
  ASSERT_EQ(plan.tools.size(), 4u);
  EXPECT_EQ(plan.tools[0].pop_out, 5);
  EXPECT_EQ(plan.tools[1].pop_out, 11);
  EXPECT_EQ(plan.tools[2].pop_out, 12);
  EXPECT_EQ(plan.tools[3].pop_out, 0);
  ASSERT_TRUE(plan.layout.has_value());
  EXPECT_EQ(plan.layout->tf_pop_out, 9);

  // The plan resolves into the slots as they are numbered: slot 12 is index 11 of the ring.
  const auto result = qar_rviz_streaming::apply_topics_layout(plan, nullptr);
  ASSERT_TRUE(result.ring[4].has_value());
  EXPECT_EQ(result.ring[4]->ref.name, "/five");
  ASSERT_TRUE(result.ring[8].has_value());
  EXPECT_TRUE(result.ring[8]->ref.tf);
  ASSERT_TRUE(result.ring[10].has_value());
  EXPECT_EQ(result.ring[10]->ref.name, "/eleven");
  ASSERT_TRUE(result.ring[11].has_value());
  EXPECT_EQ(result.ring[11]->ref.name, "/twelve");
  EXPECT_EQ(strip_words(result), (std::vector<std::string>{"topic:/strip"}));

  // Written again, the slots come back as they were; only the first four slots have a saved place.
  ArRestorePlan again;
  again.tools = plan.tools;
  again.layout = plan.layout;
  const ArStateText written = qar_rviz_streaming::make_ar_state(again);
  ASSERT_EQ(written.tools.size(), 4u);
  EXPECT_EQ(written.tools[0].at("Pop Out"), "5");
  EXPECT_EQ(written.tools[2].at("Pop Out"), "12");
  EXPECT_EQ(written.tools[3].count("Pop Out"), 0u);
  ASSERT_EQ(written.layout.size(), 1u);
  EXPECT_EQ(written.layout[0].at("TF Pop Out"), "9");
  EXPECT_EQ(qar_rviz_streaming::kArRingPlaces, 4);
}

TEST(ArRestoreStateV2, TwoToolsInOneSlotLeaveTheSecondInTheStrip)
{
  ArStateText text = v2_text();
  text.tools = {
    tool_record("/first", {{"Pop Out", "2"}}), tool_record("/second", {{"Pop Out", "2"}})};
  std::vector<std::string> warnings;
  const ArRestorePlan plan = qar_rviz_streaming::parse_ar_state(text, warnings);
  ASSERT_EQ(plan.tools.size(), 2u);
  EXPECT_EQ(plan.tools[0].pop_out, 2);
  EXPECT_EQ(plan.tools[1].pop_out, 0);
  ASSERT_EQ(warnings.size(), 1u);
  EXPECT_TRUE(mentions(warnings, "Tools record 2: slot 2 holds another tool"));

  // A plan made by hand with the same fault is resolved the same way.
  ArRestorePlan hand;
  ArToolState a = tool_of(RosEntityKind::Topic, "/a");
  a.pop_out = 1;
  ArToolState b = tool_of(RosEntityKind::Topic, "/b");
  b.pop_out = 1;
  hand.tools = {a, b};
  const auto result = qar_rviz_streaming::apply_topics_layout(hand, nullptr);
  ASSERT_TRUE(result.ring[0].has_value());
  EXPECT_EQ(result.ring[0]->ref.name, "/a");
  EXPECT_EQ(strip_words(result), (std::vector<std::string>{"topic:/b"}));
  EXPECT_EQ(result.warnings.size(), 1u);
}

TEST(ArRestoreStateV2, ABadTabIsIgnoredAndAnOutOfRangeTabGoesToTheEnd)
{
  ArStateText text = v2_text();
  text.tools = {
    tool_record("/neg", {{"Tab", "-1"}}), tool_record("/word", {{"Tab", "x"}}),
    tool_record("/huge", {{"Tab", "99999"}}), tool_record("/far", {{"Tab", "200"}}),
    tool_record("/zero", {{"Tab", "0"}})};
  std::vector<std::string> warnings;
  const ArRestorePlan plan = qar_rviz_streaming::parse_ar_state(text, warnings);
  ASSERT_EQ(plan.tools.size(), 5u);
  EXPECT_FALSE(plan.tools[0].tab.has_value());
  EXPECT_FALSE(plan.tools[1].tab.has_value());
  EXPECT_FALSE(plan.tools[2].tab.has_value());
  EXPECT_EQ(plan.tools[3].tab, std::optional<int>(200));
  EXPECT_EQ(plan.tools[4].tab, std::optional<int>(0));
  EXPECT_EQ(warnings.size(), 3u);
  EXPECT_TRUE(mentions(warnings, "Tools record 1: Tab '-1' is not a position from 0 to 256"));

  // The tabs with a position come first (a position beyond the end is the end), the others
  // follow in record order.
  const auto result = qar_rviz_streaming::apply_topics_layout(plan, nullptr);
  EXPECT_EQ(
    strip_words(result),
    (std::vector<std::string>{"topic:/zero", "topic:/far", "topic:/neg", "topic:/word",
      "topic:/huge"}));
}

TEST(ArRestoreStateV2, TheTabsGoInAtTheirPositions)
{
  ArRestorePlan plan;
  ArToolState a = tool_of(RosEntityKind::Topic, "/a");
  a.tab = 2;
  ArToolState b = tool_of(RosEntityKind::Topic, "/b");
  b.tab = 0;
  ArToolState c = tool_of(RosEntityKind::Topic, "/c");
  c.tab = 1;
  ArToolState d = tool_of(RosEntityKind::Action, "/d");
  ArToolState hidden = tool_of(RosEntityKind::Topic, "/h", false);
  hidden.tab = 4;
  plan.tools = {a, b, c, d, hidden};
  ArLayoutState layout;
  layout.tf_on = true;
  plan.layout = layout;
  const auto result = qar_rviz_streaming::apply_topics_layout(plan, nullptr);
  // The TF tree has no position: it follows the tools without one, after them.
  EXPECT_EQ(
    strip_words(result),
    (std::vector<std::string>{"topic:/b", "topic:/c", "topic:/a", "topic:/h", "action:/d", "tf"}));
  EXPECT_TRUE(result.strip[3].hidden);  // hidden tabs are in the strip
  EXPECT_EQ(result.strip[3].tool, 4u);
  EXPECT_TRUE(result.strip[5].ref.tf);
  ASSERT_TRUE(result.active.has_value());
  EXPECT_EQ(*result.active, 0u);  // no active tab saved: the first visible one

  // With a position the TF tree stands between the tools; in a slot it is not in the strip.
  plan.layout->tf_tab = 3;
  EXPECT_EQ(
    strip_words(qar_rviz_streaming::apply_topics_layout(plan, nullptr)),
    (std::vector<std::string>{"topic:/b", "topic:/c", "topic:/a", "tf", "topic:/h", "action:/d"}));
  plan.layout->tf_pop_out = 4;
  const auto popped = qar_rviz_streaming::apply_topics_layout(plan, nullptr);
  EXPECT_EQ(popped.strip.size(), 5u);
  ASSERT_TRUE(popped.ring[3].has_value());
  EXPECT_TRUE(popped.ring[3]->ref.tf);
}

TEST(ArRestoreStateV2, TheActiveTabOfAMissingToolIsTheFirstTab)
{
  ArRestorePlan plan;
  plan.tools = {
    tool_of(RosEntityKind::Topic, "/hidden", false), tool_of(RosEntityKind::Topic, "/a"),
    tool_of(RosEntityKind::Topic, "/b")};
  ArLayoutState layout;
  layout.active_tab = "topic:/b";
  plan.layout = layout;
  auto result = qar_rviz_streaming::apply_topics_layout(plan, nullptr);
  ASSERT_TRUE(result.active.has_value());
  EXPECT_EQ(*result.active, 2u);
  EXPECT_TRUE(result.warnings.empty());

  // A tool that is not in the record, a hidden tab and the TF tree that is off are not tabs to
  // show: the first visible tab is.
  for (const char * word : {"topic:/gone", "topic:/hidden", "tf", "service:/b"}) {
    plan.layout->active_tab = word;
    result = qar_rviz_streaming::apply_topics_layout(plan, nullptr);
    ASSERT_TRUE(result.active.has_value()) << word;
    EXPECT_EQ(*result.active, 1u) << word;
    ASSERT_EQ(result.warnings.size(), 1u) << word;
    EXPECT_NE(result.warnings[0].find("is not a visible tab of the strip"), std::string::npos);
  }

  // No tool at all: no active tab.
  EXPECT_FALSE(
    qar_rviz_streaming::apply_topics_layout(ArRestorePlan(), nullptr).active.has_value());
}

TEST(ArRestoreStateV2, TfFieldsWithoutTfOnAreIgnoredWithOneWarning)
{
  ArStateText text = v2_text();
  text.layout = {{{"TF On", "false"}, {"TF A", "base_link"}, {"TF B", "map"}, {"TF Tab", "1"},
      {"TF Mode", "two"}}};
  std::vector<std::string> warnings;
  ArRestorePlan plan = qar_rviz_streaming::parse_ar_state(text, warnings);
  ASSERT_TRUE(plan.layout.has_value());
  EXPECT_FALSE(plan.layout->tf_on);
  EXPECT_TRUE(plan.layout->tf_a.empty());
  EXPECT_TRUE(plan.layout->tf_b.empty());
  EXPECT_FALSE(plan.layout->tf_tab.has_value());
  EXPECT_EQ(plan.layout->tf_mode, "two");  // a view word, kept
  ASSERT_EQ(warnings.size(), 1u);
  EXPECT_TRUE(mentions(warnings, "the TF fields"));
  EXPECT_TRUE(mentions(warnings, "ignored while TF On is false"));

  // With TF On they are kept; a TF Pop Out in a slot of a tool leaves the TF tree in the strip.
  text.layout = {{{"TF On", "true"}, {"TF A", "base_link"}, {"TF Pop Out", "1"}}};
  text.tools = {tool_record("/a", {{"Pop Out", "1"}})};
  warnings.clear();
  plan = qar_rviz_streaming::parse_ar_state(text, warnings);
  EXPECT_EQ(plan.layout->tf_a, "base_link");
  EXPECT_EQ(plan.layout->tf_pop_out, 0);
  ASSERT_EQ(warnings.size(), 1u);
  EXPECT_TRUE(mentions(warnings, "TF Pop Out 1 is the slot of a tool"));
}

TEST(ArRestoreStateV2, ASecondLayoutRecordIsIgnoredWithOneWarning)
{
  ArStateText text = v2_text();
  text.layout = {{{"Topics Shown", "true"}}, {{"Topics Shown", "false"}, {"Main Tab", "tools"}}};
  std::vector<std::string> warnings;
  const ArRestorePlan plan = qar_rviz_streaming::parse_ar_state(text, warnings);
  ASSERT_TRUE(plan.layout.has_value());
  EXPECT_TRUE(plan.layout->topics_shown);
  EXPECT_EQ(plan.layout->main_tab, "panels");
  ASSERT_EQ(warnings.size(), 1u);
  EXPECT_TRUE(mentions(warnings, "Layout has 2 records; the first is used"));
}

TEST(ArRestoreStateV2, ALayoutValueThatIsNotAcceptableFallsBackToTheDefault)
{
  ArStateText text = v2_text();
  text.layout = {{{"Topics Shown", "maybe"}, {"Active Tab", "nonsense"}, {"Main Tab", "other"},
      {"Topics Filter", "most"}, {"Help View", "video"}, {"TF On", "yes please"},
      {"TF Mode", "three"}, {"TF List", "flat"}, {"TF Rotation", "euler"},
      {"Topics Place", "1 2"}, {"Ring 1 Place", "400 0.1 1"}, {"Ring 2 Place", "a b c"},
      {"Ring 3 Place", "10 0.1 9"}}};
  std::vector<std::string> warnings;
  const ArRestorePlan plan = qar_rviz_streaming::parse_ar_state(text, warnings);
  ASSERT_TRUE(plan.layout.has_value());
  const ArLayoutState & layout = *plan.layout;
  EXPECT_FALSE(layout.topics_shown);
  EXPECT_TRUE(layout.active_tab.empty());
  EXPECT_EQ(layout.main_tab, "panels");
  EXPECT_EQ(layout.topics_filter, "all");
  EXPECT_EQ(layout.help_view, "animation");
  EXPECT_FALSE(layout.tf_on);
  EXPECT_EQ(layout.tf_mode, "one");
  EXPECT_EQ(layout.tf_list, "tree");
  EXPECT_EQ(layout.tf_rotation, "rpy");
  EXPECT_FALSE(layout.topics_place.has_value());
  for (const auto & place : layout.ring_place) {
    EXPECT_FALSE(place.has_value());
  }
  EXPECT_EQ(warnings.size(), 13u);  // one sentence for each value
  EXPECT_TRUE(mentions(warnings, "Layout: Main Tab 'other' is not panels, tools or topics"));
  EXPECT_TRUE(mentions(warnings, "Layout: Topics Place '1 2'"));
  EXPECT_TRUE(mentions(warnings, "Layout: Ring 1 Place '400 0.1 1'"));

  // The words are read without regard to case and white space.
  text.layout = {{{"Main Tab", " Topics "}, {"TF Rotation", "QUAT"}}};
  warnings.clear();
  const ArRestorePlan loose = qar_rviz_streaming::parse_ar_state(text, warnings);
  EXPECT_TRUE(warnings.empty());
  EXPECT_EQ(loose.layout->main_tab, "topics");
  EXPECT_EQ(loose.layout->tf_rotation, "quat");
}

TEST(ArRestoreStateV2, AVersion2RecordWithNoLayoutHasNoLayoutAndKeepsItsTools)
{
  ArStateText text = v2_text();
  text.tools = {tool_record("/a"), tool_record("/b", {{"Tab", "0"}})};
  std::vector<std::string> warnings;
  const ArRestorePlan plan = qar_rviz_streaming::parse_ar_state(text, warnings);
  EXPECT_TRUE(warnings.empty());
  EXPECT_FALSE(plan.layout.has_value());  // nothing is migrated: the record is current
  EXPECT_FALSE(plan.tools[0].tab.has_value());
  EXPECT_EQ(plan.tools[1].tab, std::optional<int>(0));
  const auto result = qar_rviz_streaming::apply_topics_layout(plan, nullptr);
  EXPECT_EQ(strip_words(result), (std::vector<std::string>{"topic:/b", "topic:/a"}));
  EXPECT_FALSE(result.layout.topics_shown);  // the defaults
}

TEST(ArRestoreStateV2, ANewerRecordIsReadForTheFieldsThatAreKnown)
{
  ArStateText text;
  text.version = "3";
  text.tools = {tool_record("/a", {{"Pop Out", "2"}, {"Glow", "1"}})};
  text.layout = {{{"Topics Shown", "true"}, {"Future Field", "x"}}};
  std::vector<std::string> warnings;
  const ArRestorePlan plan = qar_rviz_streaming::parse_ar_state(text, warnings);
  ASSERT_EQ(warnings.size(), 1u);  // the version; the fields of the future are not judged
  EXPECT_TRUE(mentions(warnings, "newer plugin (version 3)"));
  EXPECT_EQ(plan.tools[0].pop_out, 2);
  EXPECT_TRUE(plan.layout->topics_shown);
}

TEST(ArRestoreStateV2, NothingOfThePickTheDialogsOrThePagesIsInTheLayout)
{
  // The plan has no field for the pick mode, a dialog or a page of a list; the text makes none.
  ArRestorePlan plan = sample_plan();
  plan.layout = ArLayoutState();
  const ArStateText text = qar_rviz_streaming::make_ar_state(plan);
  ASSERT_EQ(text.layout.size(), 1u);
  for (const auto & field : text.layout[0]) {
    for (const char * never :
      {"Pick", "Dialog", "Page", "Scroll", "Anchor", "Shuffle", "Expanded"})
    {
      EXPECT_EQ(field.first.find(never), std::string::npos) << field.first;
    }
  }
  // A record that carries such a field is read without it, and says so.
  ArStateText hand_made = text;
  hand_made.layout[0]["Pick Mode"] = "point";
  hand_made.layout[0]["Open Dialog"] = "x";
  std::vector<std::string> warnings;
  const ArRestorePlan read = qar_rviz_streaming::parse_ar_state(hand_made, warnings);
  ASSERT_EQ(warnings.size(), 2u);
  EXPECT_TRUE(mentions(warnings, "Layout record 1: field 'Pick Mode' is not known"));
  EXPECT_TRUE(mentions(warnings, "field 'Open Dialog' is not known"));
  EXPECT_TRUE(read.layout.has_value());
}

TEST(ArRestoreStateV2, MakeTopicsLayoutNumbersTheStripAndTheRing)
{
  ArTopicsLayoutInput input;
  input.tools = {
    tool_of(RosEntityKind::Topic, "/a"), tool_of(RosEntityKind::Topic, "/b", false),
    tool_of(RosEntityKind::Service, "/c"), tool_of(RosEntityKind::Topic, "/d")};
  input.strip = {topic_tab("/d"), tf_tab(), topic_tab("/a"), topic_tab("/b")};
  ArTabRef service;
  service.kind = RosEntityKind::Service;
  service.name = "/c";
  input.ring[1] = service;
  input.active = topic_tab("/a");
  input.layout.tf_on = true;
  input.layout.topics_shown = true;
  input.layout.main_tab = "topics";
  input.layout.tf_a = "base_link";
  ArRestorePlan plan = sample_plan();
  qar_rviz_streaming::make_topics_layout(input, plan);

  ASSERT_EQ(plan.tools.size(), 4u);
  EXPECT_EQ(plan.tools[0].tab, std::optional<int>(2));   // /a
  EXPECT_EQ(plan.tools[1].tab, std::optional<int>(3));   // /b, hidden
  EXPECT_FALSE(plan.tools[1].shown);
  EXPECT_FALSE(plan.tools[2].tab.has_value());           // /c is in slot 2
  EXPECT_EQ(plan.tools[2].pop_out, 2);
  EXPECT_EQ(plan.tools[3].tab, std::optional<int>(0));   // /d
  ASSERT_TRUE(plan.layout.has_value());
  EXPECT_EQ(plan.layout->tf_tab, std::optional<int>(1));
  EXPECT_EQ(plan.layout->tf_pop_out, 0);
  EXPECT_EQ(plan.layout->active_tab, "topic:/a");
  EXPECT_EQ(plan.layout->main_tab, "topics");
  EXPECT_EQ(plan.layout->tf_a, "base_link");
  EXPECT_EQ(plan.panels.size(), 4u);   // the panels and the watched topics are not touched
  EXPECT_EQ(plan.watched.size(), 2u);

  // What it wrote is what the resolution gives back.
  const auto result = qar_rviz_streaming::apply_topics_layout(plan, nullptr);
  EXPECT_EQ(
    strip_words(result), (std::vector<std::string>{"topic:/d", "tf", "topic:/a", "topic:/b"}));
  ASSERT_TRUE(result.ring[1].has_value());
  EXPECT_EQ(result.ring[1]->ref.name, "/c");
  ASSERT_TRUE(result.active.has_value());
  EXPECT_EQ(*result.active, 2u);

  // It survives the text.
  std::vector<std::string> warnings;
  const ArRestorePlan read = qar_rviz_streaming::parse_ar_state(
    qar_rviz_streaming::make_ar_state(plan), warnings);
  EXPECT_TRUE(warnings.empty());
  EXPECT_EQ(
    strip_words(qar_rviz_streaming::apply_topics_layout(read, nullptr)), strip_words(result));
}

TEST(ArRestoreStateV2, MakeTopicsLayoutFixesWhatTheHostGaveItBadly)
{
  ArTopicsLayoutInput input;
  input.tools = {tool_of(RosEntityKind::Topic, "/a"), tool_of(RosEntityKind::Topic, "/b")};
  // /a is in a slot and in the strip; /b is in two slots; /ghost (not chosen) is in the ring, and
  // so is a tab of the strip that is not chosen.
  input.strip = {topic_tab("/a"), topic_tab("/nobody")};
  input.ring[0] = topic_tab("/a");
  input.ring[1] = topic_tab("/b");
  input.ring[2] = topic_tab("/b");
  input.ring[3] = topic_tab("/ghost");
  input.active = topic_tab("/nobody");
  input.layout.tf_a = "map";   // the TF tree is off: the frames are not written
  input.layout.tf_tab = 7;
  input.layout.tf_pop_out = 2;
  input.layout.main_tab = "nonsense";
  input.layout.tf_mode = "three";
  ArRestorePlan plan;
  qar_rviz_streaming::make_topics_layout(input, plan);
  EXPECT_EQ(plan.tools[0].pop_out, 1);
  EXPECT_FALSE(plan.tools[0].tab.has_value());
  EXPECT_EQ(plan.tools[1].pop_out, 2);   // the first slot of /b
  EXPECT_FALSE(plan.tools[1].tab.has_value());
  ASSERT_TRUE(plan.layout.has_value());
  EXPECT_TRUE(plan.layout->active_tab.empty());
  EXPECT_TRUE(plan.layout->tf_a.empty());
  EXPECT_FALSE(plan.layout->tf_tab.has_value());
  EXPECT_EQ(plan.layout->tf_pop_out, 0);
  EXPECT_EQ(plan.layout->main_tab, "panels");
  EXPECT_EQ(plan.layout->tf_mode, "one");

  // A tool that is in no list goes to the end of the strip; the TF tree, chosen and in no list,
  // after the tools.
  ArTopicsLayoutInput late;
  late.tools = {tool_of(RosEntityKind::Topic, "/x"), tool_of(RosEntityKind::Topic, "/y")};
  late.strip = {topic_tab("/y")};
  late.layout.tf_on = true;
  ArRestorePlan late_plan;
  qar_rviz_streaming::make_topics_layout(late, late_plan);
  EXPECT_EQ(late_plan.tools[1].tab, std::optional<int>(0));
  EXPECT_EQ(late_plan.tools[0].tab, std::optional<int>(1));
  EXPECT_EQ(late_plan.layout->tf_tab, std::optional<int>(2));
}

TEST(ArRestoreStateV2, MakeTopicsLayoutWritesOnlyThePlacesThatDifferFromTheCircle)
{
  // The circle slots: the Topics panel at -30, the ring at -62, 52, -94, 84; radius 1.06, the top
  // 0.10 below the eyes.
  EXPECT_EQ(qar_rviz_streaming::default_ar_place(0), (ArPlace{-30.0, 0.10, 1.06}));
  EXPECT_EQ(qar_rviz_streaming::default_ar_place(1), (ArPlace{-62.0, 0.10, 1.06}));
  EXPECT_EQ(qar_rviz_streaming::default_ar_place(2), (ArPlace{52.0, 0.10, 1.06}));
  EXPECT_EQ(qar_rviz_streaming::default_ar_place(3), (ArPlace{-94.0, 0.10, 1.06}));
  EXPECT_EQ(qar_rviz_streaming::default_ar_place(4), (ArPlace{84.0, 0.10, 1.06}));
  EXPECT_EQ(qar_rviz_streaming::default_ar_place(9), qar_rviz_streaming::default_ar_place(0));

  ArTopicsLayoutInput input;
  input.layout.topics_place = ArPlace{-30.0, 0.10, 1.06};        // the slot itself
  input.layout.ring_place[0] = ArPlace{-62.04, 0.1, 1.0600001};  // the slot, to the text grid
  input.layout.ring_place[1] = ArPlace{50.0, 0.10, 1.06};        // moved
  input.layout.ring_place[2] = ArPlace{-94.0, 0.10, 99.0};       // out of range: dropped
  input.layout.ring_place[3] = ArPlace{84.0, 0.10, 1.06};        // the slot
  ArRestorePlan plan;
  qar_rviz_streaming::make_topics_layout(input, plan);
  ASSERT_TRUE(plan.layout.has_value());
  EXPECT_FALSE(plan.layout->topics_place.has_value());
  EXPECT_FALSE(plan.layout->ring_place[0].has_value());
  EXPECT_EQ(plan.layout->ring_place[1], std::optional<ArPlace>(ArPlace{50.0, 0.10, 1.06}));
  EXPECT_FALSE(plan.layout->ring_place[2].has_value());
  EXPECT_FALSE(plan.layout->ring_place[3].has_value());
  const ArStateText text = qar_rviz_streaming::make_ar_state(plan);
  EXPECT_EQ(text.layout[0].count("Topics Place"), 0u);
  EXPECT_EQ(text.layout[0].at("Ring 2 Place"), "50.0 0.10 1.06");
}

TEST(ArRestoreStateV2, ASavedTopicThatIsNotInTheGraphIsKeptAndReportedAsMissing)
{
  ArRestorePlan plan;
  ArToolState here = tool_of(RosEntityKind::Topic, "/here");
  ArToolState gone = tool_of(RosEntityKind::Topic, "/gone");
  ArToolState popped = tool_of(RosEntityKind::Service, "/popped");
  popped.pop_out = 2;
  plan.tools = {here, gone, popped};
  const auto in_graph = [](RosEntityKind kind, const std::string & name) {
      return kind == RosEntityKind::Topic && name == "/here";
    };
  const auto result = qar_rviz_streaming::apply_topics_layout(plan, in_graph);
  // Both stay where they were saved and wait; the strip and the ring are as without the graph.
  EXPECT_EQ(strip_words(result), (std::vector<std::string>{"topic:/here", "topic:/gone"}));
  EXPECT_TRUE(result.strip[0].in_graph);
  EXPECT_FALSE(result.strip[1].in_graph);
  ASSERT_TRUE(result.ring[1].has_value());
  EXPECT_FALSE(result.ring[1]->in_graph);
  EXPECT_EQ(result.missing, (std::vector<std::string>{"topic:/gone", "service:/popped"}));
  EXPECT_EQ(plan.tools.size(), 3u);  // the plan itself keeps the tools (they stay in the config)

  // No graph function: everything is there.
  const auto all = qar_rviz_streaming::apply_topics_layout(plan, nullptr);
  EXPECT_TRUE(all.missing.empty());
  EXPECT_EQ(strip_words(all), strip_words(result));
}

TEST(ArRestoreStateV2, TheTabWordsRoundTrip)
{
  ArTabRef out;
  ASSERT_TRUE(qar_rviz_streaming::ar_tab_from_word("tf", out));
  EXPECT_TRUE(out.tf);
  EXPECT_EQ(qar_rviz_streaming::ar_tab_word(out), "tf");
  ASSERT_TRUE(qar_rviz_streaming::ar_tab_from_word("action:/fibonacci", out));
  EXPECT_FALSE(out.tf);
  EXPECT_EQ(out.kind, RosEntityKind::Action);
  EXPECT_EQ(out.name, "/fibonacci");
  EXPECT_EQ(qar_rviz_streaming::ar_tab_word(out), "action:/fibonacci");
  for (const char * bad : {"", "topic", "topic:", ":/a", "node:/a", "topic:/a b", "TF"}) {
    ArTabRef untouched = topic_tab("/keep");
    EXPECT_FALSE(qar_rviz_streaming::ar_tab_from_word(bad, untouched)) << bad;
    EXPECT_EQ(untouched.name, "/keep") << bad;
  }
}
