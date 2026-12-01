// Copyright 2026 QuaternAR
// SPDX-License-Identifier: MIT
//
// The topics of the ROS graph as the lists of the Topics tab: groups, sub-groups, filters, the
// limits and the cut of long names. Pure C++17.

#include "qar_rviz_streaming/ar_topic_chooser.hpp"

#include <algorithm>
#include <string>
#include <vector>

#include <gtest/gtest.h>

namespace
{

using qar_rviz_streaming::chooser_count;
using qar_rviz_streaming::chooser_entries;
using qar_rviz_streaming::chooser_topic_detail;
using qar_rviz_streaming::ChooserTopic;
using qar_rviz_streaming::chosen_entries;
using qar_rviz_streaming::ControlPanelListEntry;
using qar_rviz_streaming::cut_left;
using qar_rviz_streaming::make_chooser_topic;
using qar_rviz_streaming::topic_segments;
using qar_rviz_streaming::TopicsFilter;

using Entries = std::vector<ControlPanelListEntry>;
using Path = std::vector<std::string>;

ChooserTopic topic(
  const std::string & name, const std::string & type = "std_msgs/msg/Foo",
  const std::string & view = "", bool chosen = false, bool in_graph = true)
{
  ChooserTopic t;
  t.name = name;
  t.type = type;
  t.view_name = view;
  t.chosen = chosen;
  t.in_graph = in_graph;
  return t;
}

Entries entries_of(
  const std::vector<ChooserTopic> & topics, const Path & path = {},
  TopicsFilter filter = TopicsFilter::All)
{
  std::string heading;
  return chooser_entries(topics, filter, path, heading);
}

std::vector<std::string> keys(const Entries & entries)
{
  std::vector<std::string> out;
  for (const ControlPanelListEntry & entry : entries) {
    out.push_back(entry.key);
  }
  return out;
}

/// @p count topics /<group>/s<k>/t<i> with @p seconds different second segments s<k>.
std::vector<ChooserTopic> deep_group(
  const std::string & group, std::size_t count, std::size_t seconds)
{
  std::vector<ChooserTopic> out;
  for (std::size_t i = 0; i < count; ++i) {
    out.push_back(
      topic("/" + group + "/s" + std::to_string(i % seconds) + "/t" + std::to_string(i)));
  }
  return out;
}

}  // namespace

TEST(ArTopicChooser, TheFirstLevelHasOneGroupPerFirstSegmentAndARootGroup)
{
  const std::vector<ChooserTopic> topics = {
    topic("/robot1/odom"), topic("/robot1/imu"), topic("/clock"), topic("/camera/image"),
    topic("/robot1/sensors/lidar"), topic("/tf"), topic("/camera/info")};
  const Entries groups = entries_of(topics);
  ASSERT_EQ(groups.size(), 3u);
  EXPECT_EQ(keys(groups), (std::vector<std::string>{"/", "/camera", "/robot1"}));
  EXPECT_EQ(groups[0].title, "/ (2)");
  EXPECT_EQ(groups[1].title, "/camera (2)");
  EXPECT_EQ(groups[2].title, "/robot1 (3)");
  for (const ControlPanelListEntry & group : groups) {
    EXPECT_TRUE(group.is_group);
    EXPECT_TRUE(group.detail.empty());
    EXPECT_FALSE(group.on);
  }
}

TEST(ArTopicChooser, ATopicRowHasTheNameTheDetailAndTheSwitch)
{
  const std::vector<ChooserTopic> topics = {
    topic("/qar_demo/odom", "nav_msgs/msg/Odometry", "odometry", true),
    topic("/qar_demo/foo", "my_pkg/msg/Foo"),
    topic("/qar_demo/gone", "sensor_msgs/msg/Imu", "imu", true, false),
    topic("/qar_demo/untyped", "")};
  std::string heading;
  const Entries list = chooser_entries(topics, TopicsFilter::All, {"/qar_demo"}, heading);
  ASSERT_EQ(list.size(), 4u);
  EXPECT_EQ(heading, "/qar_demo (4)");
  EXPECT_EQ(list[0].key, "/qar_demo/odom");
  EXPECT_EQ(list[0].title, "/qar_demo/odom");
  EXPECT_EQ(list[0].detail, "Odometry - odometry view");
  EXPECT_TRUE(list[0].on);
  EXPECT_FALSE(list[0].is_group);
  EXPECT_EQ(list[1].detail, "Foo - generic view");
  EXPECT_FALSE(list[1].on);
  EXPECT_EQ(list[2].detail, "Imu - imu view - not in the graph");
  EXPECT_EQ(list[3].detail, "generic view");
}

TEST(ArTopicChooser, ANameThatIsTooLongIsCutAtTheLeftWithThreeDots)
{
  EXPECT_EQ(cut_left("/short", 30), "/short");
  EXPECT_EQ(cut_left("/exactly_ten", 12), "/exactly_ten");
  EXPECT_EQ(cut_left("/robot1/sensors/imu", 12), "...nsors/imu");
  EXPECT_EQ(cut_left("abcdefghij", 6), "...hij");
  EXPECT_EQ(cut_left("abcdefghij", 3), "abcdefghij") << "a limit below 4 cuts nothing";
  EXPECT_EQ(cut_left("", 5), "");

  const std::string name = "/a_very_long_namespace/with/many/parts/and_a_long_topic_name";
  const Entries list = entries_of({topic(name)}, {"/a_very_long_namespace"});
  ASSERT_EQ(list.size(), 1u);
  EXPECT_EQ(list[0].key, name);
  EXPECT_EQ(list[0].title.size(), 30u);
  EXPECT_EQ(list[0].title.substr(0, 3), "...");
  EXPECT_EQ(list[0].title.substr(3), name.substr(name.size() - 27));

  const Entries groups = entries_of({topic("/robot_with_a_long_namespace_name/x")});
  ASSERT_EQ(groups.size(), 1u);
  EXPECT_EQ(groups[0].key, "/robot_with_a_long_namespace_name");
  EXPECT_EQ(groups[0].title, "...ng_namespace_name (1)");
}

TEST(ArTopicChooser, TheSegmentsOfANameDropEmptyParts)
{
  EXPECT_EQ(topic_segments("/robot1/odom"), (std::vector<std::string>{"robot1", "odom"}));
  EXPECT_EQ(topic_segments("//a///b/"), (std::vector<std::string>{"a", "b"}));
  EXPECT_EQ(topic_segments("clock"), (std::vector<std::string>{"clock"}));
  EXPECT_TRUE(topic_segments("").empty());
  EXPECT_TRUE(topic_segments("/").empty());
}

TEST(ArTopicChooser, TheFiltersLetTheRightTopicsThrough)
{
  const std::vector<ChooserTopic> topics = {
    topic("/a/odom", "nav_msgs/msg/Odometry", "odometry", true),
    topic("/a/foo"),
    topic("/b/imu", "sensor_msgs/msg/Imu", "imu"),
    topic("/c/gone", "sensor_msgs/msg/Imu", "imu", true, false)};
  EXPECT_EQ(chooser_count(topics, TopicsFilter::All), 4u);
  EXPECT_EQ(chooser_count(topics, TopicsFilter::WithView), 3u);
  EXPECT_EQ(chooser_count(topics, TopicsFilter::Chosen), 2u);

  EXPECT_EQ(
    keys(entries_of(topics, {}, TopicsFilter::All)), (std::vector<std::string>{"/a", "/b", "/c"}));
  const Entries with_view = entries_of(topics, {}, TopicsFilter::WithView);
  EXPECT_EQ(keys(with_view), (std::vector<std::string>{"/a", "/b", "/c"}));
  EXPECT_EQ(with_view[0].title, "/a (1)") << "the generic topic is not counted";

  const Entries chosen = entries_of(topics, {}, TopicsFilter::Chosen);
  EXPECT_EQ(keys(chosen), (std::vector<std::string>{"/a", "/c"}));
  std::string heading;
  const Entries inside = chooser_entries(topics, TopicsFilter::Chosen, {"/c"}, heading);
  ASSERT_EQ(inside.size(), 1u);
  EXPECT_EQ(inside[0].detail, "Imu - imu view - not in the graph")
    << "a chosen topic that left the graph stays on the list";
}

TEST(ArTopicChooser, TheChosenListIsFlatAndInTheOrderOfTheTabs)
{
  const std::vector<ChooserTopic> topics = {
    topic("/z/last", "t/msg/A", "", true), topic("/a/first", "t/msg/B", "", false),
    topic("/m/mid", "t/msg/C", "", true, false), topic("/b/odd", "t/msg/D", "", true)};
  const Entries list = chosen_entries(topics);
  EXPECT_EQ(keys(list), (std::vector<std::string>{"/z/last", "/m/mid", "/b/odd"}));
  for (const ControlPanelListEntry & entry : list) {
    EXPECT_FALSE(entry.is_group);
    EXPECT_TRUE(entry.on);
  }
  EXPECT_NE(list[1].detail.find("not in the graph"), std::string::npos);
  EXPECT_TRUE(chosen_entries({}).empty());
}

TEST(ArTopicChooser, AGroupOfTwentyTopicsIsFlatAndOneOfTwentyOneOpensIntoSubGroups)
{
  std::string heading;
  const std::vector<ChooserTopic> twenty = deep_group("robot", 20, 4);
  Entries list = chooser_entries(twenty, TopicsFilter::All, {"/robot"}, heading);
  EXPECT_EQ(list.size(), 20u);
  for (const ControlPanelListEntry & entry : list) {
    EXPECT_FALSE(entry.is_group);
  }
  EXPECT_EQ(heading, "/robot (20)");

  const std::vector<ChooserTopic> twenty_one = deep_group("robot", 21, 4);
  list = chooser_entries(twenty_one, TopicsFilter::All, {"/robot"}, heading);
  EXPECT_EQ(heading, "/robot (21)");
  ASSERT_EQ(list.size(), 4u);
  EXPECT_EQ(keys(list), (std::vector<std::string>{"s0", "s1", "s2", "s3"}));
  EXPECT_TRUE(list[0].is_group);
  EXPECT_EQ(list[0].title, "s0 (6)");
  EXPECT_EQ(list[1].title, "s1 (5)");

  // One second segment only: the group stays flat however many topics it holds.
  const std::vector<ChooserTopic> one_second = deep_group("robot", 30, 1);
  list = chooser_entries(one_second, TopicsFilter::All, {"/robot"}, heading);
  EXPECT_EQ(list.size(), 30u);
  EXPECT_FALSE(list[0].is_group);
}

TEST(ArTopicChooser, TheTopicsThatSitDirectlyInAGroupFollowItsSubGroups)
{
  std::vector<ChooserTopic> topics = deep_group("robot", 21, 3);
  topics.push_back(topic("/robot/status"));
  topics.push_back(topic("/robot/mode"));
  std::string heading;
  const Entries list = chooser_entries(topics, TopicsFilter::All, {"/robot"}, heading);
  ASSERT_EQ(list.size(), 5u);
  EXPECT_TRUE(list[0].is_group);
  EXPECT_TRUE(list[1].is_group);
  EXPECT_TRUE(list[2].is_group);
  EXPECT_FALSE(list[3].is_group);
  EXPECT_EQ(list[3].key, "/robot/status");
  EXPECT_EQ(list[4].key, "/robot/mode") << "topics keep the order of the census";
  EXPECT_EQ(heading, "/robot (23)");
}

TEST(ArTopicChooser, ASubGroupOpensIntoSubGroupsOnceMoreAndTheNextLevelIsFlat)
{
  // /r/a/{x,y}/t<i>, 25 topics, and /r/b/z/t: /r has the second segments a and b.
  std::vector<ChooserTopic> topics;
  for (std::size_t i = 0; i < 25; ++i) {
    const std::string third = i % 2 == 0 ? "x" : "y";
    topics.push_back(topic("/r/a/" + third + "/t" + std::to_string(i)));
  }
  topics.push_back(topic("/r/b/z/t"));
  std::string heading;
  Entries list = chooser_entries(topics, TopicsFilter::All, {"/r"}, heading);
  EXPECT_EQ(keys(list), (std::vector<std::string>{"a", "b"}));
  EXPECT_EQ(heading, "/r (26)");

  // /r/a holds 25 topics and two third segments: it opens into /r/a/x and /r/a/y.
  list = chooser_entries(topics, TopicsFilter::All, {"/r", "a"}, heading);
  EXPECT_EQ(keys(list), (std::vector<std::string>{"x", "y"}));
  EXPECT_EQ(list[0].title, "x (13)");
  EXPECT_EQ(heading, "/r/a (25)");

  // The third level is flat, whatever it holds.
  list = chooser_entries(topics, TopicsFilter::All, {"/r", "a", "x"}, heading);
  EXPECT_EQ(list.size(), 13u);
  EXPECT_FALSE(list[0].is_group);
  EXPECT_EQ(heading, "/r/a/x (13)");

  // A fourth key is beyond the depth limit; so is a key that names nothing.
  EXPECT_TRUE(chooser_entries(topics, TopicsFilter::All, {"/r", "a", "x", "t0"}, heading).empty());
  EXPECT_TRUE(chooser_entries(topics, TopicsFilter::All, {"/r", "nothing"}, heading).empty());
  EXPECT_TRUE(heading.empty());
  EXPECT_TRUE(chooser_entries(topics, TopicsFilter::All, {"/nothing"}, heading).empty());
}

TEST(ArTopicChooser, ASubGroupOfFewTopicsIsFlat)
{
  const std::vector<ChooserTopic> topics = deep_group("robot", 21, 3);
  std::string heading;
  const Entries list = chooser_entries(topics, TopicsFilter::All, {"/robot", "s0"}, heading);
  ASSERT_EQ(list.size(), 7u);
  for (const ControlPanelListEntry & entry : list) {
    EXPECT_FALSE(entry.is_group);
  }
  EXPECT_EQ(heading, "/robot/s0 (7)");
}

TEST(ArTopicChooser, MoreThanSixtyFourGroupsPutTheRestIntoTheLastOneCalledOther)
{
  std::vector<ChooserTopic> topics;
  for (int i = 0; i < 70; ++i) {
    topics.push_back(topic("/g" + std::to_string(100 + i) + "/t"));
  }
  std::string heading;
  const Entries groups = chooser_entries(topics, TopicsFilter::All, {}, heading);
  ASSERT_EQ(groups.size(), 64u);
  EXPECT_EQ(groups.front().key, "/g100");
  EXPECT_EQ(groups[62].key, "/g162");
  EXPECT_EQ(groups[63].key, "other");
  EXPECT_EQ(groups[63].title, "other (7)") << "g163 .. g169, one topic each";
  EXPECT_TRUE(groups[63].is_group);

  const Entries rest = chooser_entries(topics, TopicsFilter::All, {"other"}, heading);
  EXPECT_EQ(rest.size(), 7u);
  EXPECT_EQ(rest.front().key, "/g163/t");
  EXPECT_EQ(heading, "other (7)");
  for (const ControlPanelListEntry & entry : rest) {
    EXPECT_FALSE(entry.is_group);
  }

  // Exactly 64 groups need no overflow group, and "other" then names nothing.
  topics.resize(64);
  const Entries all = chooser_entries(topics, TopicsFilter::All, {}, heading);
  ASSERT_EQ(all.size(), 64u);
  EXPECT_EQ(all.back().key, "/g163");
  EXPECT_TRUE(chooser_entries(topics, TopicsFilter::All, {"other"}, heading).empty());
}

TEST(ArTopicChooser, AGroupListsAtMostTwoHundredTopics)
{
  std::vector<ChooserTopic> topics;
  for (int i = 0; i < 230; ++i) {
    topics.push_back(topic("/big/t" + std::to_string(1000 + i)));
  }
  std::string heading;
  const Entries list = chooser_entries(topics, TopicsFilter::All, {"/big"}, heading);
  EXPECT_EQ(list.size(), 200u);
  EXPECT_EQ(heading, "/big (230)") << "the heading counts every topic of the group";
  EXPECT_EQ(list.back().key, "/big/t1199");
  EXPECT_EQ(chooser_entries(topics, TopicsFilter::All, {}, heading)[0].title, "/big (230)");
}

TEST(ArTopicChooser, TheRootGroupIsAlwaysFlat)
{
  std::vector<ChooserTopic> topics;
  for (int i = 0; i < 25; ++i) {
    topics.push_back(topic("/r" + std::to_string(i)));
  }
  std::string heading;
  const Entries groups = chooser_entries(topics, TopicsFilter::All, {}, heading);
  ASSERT_EQ(groups.size(), 1u);
  EXPECT_EQ(groups[0].key, "/");
  EXPECT_EQ(groups[0].title, "/ (25)");
  const Entries list = chooser_entries(topics, TopicsFilter::All, {"/"}, heading);
  EXPECT_EQ(list.size(), 25u);
  EXPECT_EQ(heading, "/ (25)");
}

TEST(ArTopicChooser, ATopicIsBuiltWithTheViewThatClaimsItsType)
{
  const ChooserTopic odometry = make_chooser_topic("/odom", "nav_msgs/msg/Odometry", true, true);
  EXPECT_EQ(odometry.view_name, "odometry");
  EXPECT_TRUE(odometry.has_view());
  EXPECT_TRUE(odometry.chosen);
  const ChooserTopic foo = make_chooser_topic("/foo", "my_pkg/msg/Foo", false, false);
  EXPECT_TRUE(foo.view_name.empty());
  EXPECT_FALSE(foo.has_view());
  EXPECT_FALSE(foo.in_graph);
  EXPECT_TRUE(make_chooser_topic("/x", "", false, true).view_name.empty());
  EXPECT_EQ(chooser_topic_detail(odometry), "Odometry - odometry view");
  EXPECT_EQ(chooser_topic_detail(foo), "Foo - generic view - not in the graph");
}

// --- The writable view of a topic ----------------------------------------------------------------

TEST(ArTopicChooser, OnlyAKeyboardFreeTypeOffersTheWritableSwitch)
{
  using qar_rviz_streaming::RosEntityKind;
  using qar_rviz_streaming::topic_offers_writable_view;
  // The rule of the desktop's dialog: the box is there for a topic whose type can be set
  // without a keyboard, and it starts on only for the types the rule names.
  EXPECT_TRUE(topic_offers_writable_view(RosEntityKind::Topic, "std_msgs/msg/Bool"));
  EXPECT_TRUE(topic_offers_writable_view(RosEntityKind::Topic, "geometry_msgs/msg/Twist"));
  EXPECT_TRUE(topic_offers_writable_view(RosEntityKind::Topic, "geometry_msgs/msg/TwistStamped"));
  EXPECT_TRUE(topic_offers_writable_view(RosEntityKind::Topic, "geometry_msgs/msg/PoseStamped"));
  EXPECT_TRUE(topic_offers_writable_view(RosEntityKind::Topic, "std_msgs/msg/Float64"));
  EXPECT_FALSE(topic_offers_writable_view(RosEntityKind::Topic, "tf2_msgs/msg/TFMessage"));
  EXPECT_FALSE(topic_offers_writable_view(RosEntityKind::Topic, "rcl_interfaces/msg/Log"));
  EXPECT_FALSE(topic_offers_writable_view(RosEntityKind::Topic, "visualization_msgs/msg/Marker"));
  EXPECT_FALSE(topic_offers_writable_view(RosEntityKind::Topic, "nav_msgs/msg/Odometry"));
  EXPECT_FALSE(topic_offers_writable_view(RosEntityKind::Topic, "std_msgs/msg/String"));
  EXPECT_FALSE(
    topic_offers_writable_view(RosEntityKind::Topic, "geometry_msgs/msg/VelocityStamped"));
  // A type that no table row names is offered (it starts off; the gate with its message decides).
  EXPECT_TRUE(topic_offers_writable_view(RosEntityKind::Topic, "my_pkg/msg/Foo"));
  EXPECT_FALSE(topic_offers_writable_view(RosEntityKind::Topic, ""));
  EXPECT_FALSE(topic_offers_writable_view(RosEntityKind::Service, "std_srvs/srv/Trigger"));
  EXPECT_FALSE(topic_offers_writable_view(RosEntityKind::Action, "nav2_msgs/action/Navigate"));

  EXPECT_TRUE(make_chooser_topic("/cmd", "geometry_msgs/msg/Twist", false, true).can_write);
  EXPECT_FALSE(make_chooser_topic("/x", "", false, true).can_write);
  EXPECT_FALSE(
    make_chooser_topic("/s", "std_srvs/srv/Trigger", true, true, false, RosEntityKind::Service)
    .can_write);
  // The writable state is the host's to give; it defaults to read-only.
  EXPECT_FALSE(make_chooser_topic("/cmd", "geometry_msgs/msg/Twist", true, true).writable);
  EXPECT_TRUE(make_chooser_topic("/cmd", "geometry_msgs/msg/Twist", true, true, true).writable);
}

TEST(ArTopicChooser, TheEntryOfATopicCarriesTheSwitchAndTheWritableViewOfAChosenOne)
{
  std::vector<ChooserTopic> topics = {
    make_chooser_topic("/g/cmd", "geometry_msgs/msg/Twist", true, true, true),
    make_chooser_topic("/g/pose", "geometry_msgs/msg/PoseStamped", true, true, false),
    make_chooser_topic("/g/flag", "std_msgs/msg/Bool", false, true),
    make_chooser_topic("/g/untyped", "", false, true)};
  // A writable flag of a topic that is not in the panel is not a writable view.
  topics[2].writable = true;
  const Entries list = entries_of(topics, {"/g"});
  ASSERT_EQ(list.size(), 4u);
  EXPECT_TRUE(list[0].can_write);
  EXPECT_TRUE(list[0].on);
  EXPECT_TRUE(list[0].writable);
  EXPECT_TRUE(list[1].can_write);
  EXPECT_TRUE(list[1].on);
  EXPECT_FALSE(list[1].writable);
  EXPECT_TRUE(list[2].can_write);
  EXPECT_FALSE(list[2].on);
  EXPECT_FALSE(list[2].writable);
  EXPECT_FALSE(list[3].can_write);
  for (const ControlPanelListEntry & group : entries_of(topics)) {
    EXPECT_TRUE(group.is_group);
    EXPECT_FALSE(group.can_write);
    EXPECT_FALSE(group.writable);
  }

  // The flat list of the chosen topics carries the same facts.
  const Entries chosen = chosen_entries(topics);
  ASSERT_EQ(chosen.size(), 2u);
  EXPECT_TRUE(chosen[0].writable);
  EXPECT_FALSE(chosen[1].writable);
  EXPECT_TRUE(chosen[1].can_write);
}

TEST(ArTopicChooser, TheDetailLineDoesNotSayWritableBecauseTheSwitchOfTheEntryDoes)
{
  // The line stays as short as it was: the entry shares its row with the Writable switch.
  ChooserTopic cmd = make_chooser_topic("/cmd", "my_pkg/msg/Cmd", true, true, true);
  EXPECT_EQ(chooser_topic_detail(cmd), "Cmd - generic view");
  cmd.in_graph = false;
  EXPECT_EQ(chooser_topic_detail(cmd), "Cmd - generic view - not in the graph");
  cmd.chosen = false;
  EXPECT_EQ(chooser_topic_detail(cmd), "Cmd - generic view - not in the graph");
  const ChooserTopic odom = make_chooser_topic("/odom", "nav_msgs/msg/Odometry", true, true);
  EXPECT_EQ(chooser_topic_detail(odom), "Odometry - odometry view");
}
