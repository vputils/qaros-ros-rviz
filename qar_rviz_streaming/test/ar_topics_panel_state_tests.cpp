// Copyright 2026 QuaternAR
// SPDX-License-Identifier: MIT
//
// The state of the Topics panel: the strip of tabs, the active tab, the arrows, the pop-outs and
// the data document of the chrome. Pure C++17.

#include "qar_rviz_streaming/ar_topics_panel_state.hpp"

#include <algorithm>
#include <map>
#include <optional>
#include <string>
#include <vector>

#include <gtest/gtest.h>

namespace
{

using qar_rviz_streaming::ArTopicsPanelState;
using qar_rviz_streaming::TopicsTab;
using qar_ui_model::PatchEntry;
using qar_ui_model::UiValue;
namespace topics = qar_rviz_streaming::ar_topics;

TopicsTab tab(const std::string & cid, const std::string & name = "", int ring_slot = -1)
{
  TopicsTab t;
  t.content_id = cid;
  t.name = name.empty() ? "/qar_demo/" + cid : name;
  t.type = "nav_msgs/msg/Odometry";
  t.ring_slot = ring_slot;
  return t;
}

/// A panel with the tabs c1 .. c<n> in the strip.
ArTopicsPanelState with_tabs(std::size_t n)
{
  ArTopicsPanelState state;
  for (std::size_t i = 1; i <= n; ++i) {
    std::string why;
    EXPECT_TRUE(state.add(tab("c" + std::to_string(i)), why)) << why;
  }
  return state;
}

std::map<std::string, UiValue> as_map(const std::vector<PatchEntry> & patch)
{
  std::map<std::string, UiValue> out;
  for (const PatchEntry & entry : patch) {
    out[entry.path] = entry.value;
  }
  return out;
}

const UiValue & at(const std::map<std::string, UiValue> & map, const std::string & path)
{
  static const UiValue kMissing("<missing>");
  const auto it = map.find(path);
  return it == map.end() ? kMissing : it->second;
}

void flatten(
  const UiValue & value, const std::string & prefix, std::map<std::string, UiValue> & out)
{
  if (!value.is_object()) {
    out[prefix] = value;
    return;
  }
  for (const qar_ui_model::UiObjectEntry & member : value.entries()) {
    flatten(member.value, prefix.empty() ? member.key : prefix + "." + member.key, out);
  }
}

/// The whole document after an update, every path with its value (not only the changed ones).
std::map<std::string, UiValue> whole(ArTopicsPanelState & state)
{
  state.update();
  std::map<std::string, UiValue> out;
  flatten(state.full_document(), "", out);
  return out;
}

std::string text(const UiValue & value)
{
  return value.is_string() ? value.as_string() : "<not a string>";
}

std::vector<std::string> ids(std::initializer_list<const char *> list)
{
  return std::vector<std::string>(list.begin(), list.end());
}

}  // namespace

TEST(ArTopicsPanelState, AddAppendsMakesTheTabActiveAndScrollsToIt)
{
  ArTopicsPanelState state;
  std::string why;
  EXPECT_TRUE(state.add(tab("c1"), why));
  EXPECT_EQ(state.active(), "c1");
  EXPECT_TRUE(state.add(tab("c2"), why));
  EXPECT_TRUE(state.add(tab("c3"), why));
  EXPECT_TRUE(state.add(tab("c4"), why));
  EXPECT_EQ(state.strip(), ids({"c1", "c2", "c3", "c4"}));
  EXPECT_EQ(state.active(), "c4");
  EXPECT_EQ(state.first_visible(), 1u) << "the strip scrolled so that the new tab stands on it";
  EXPECT_EQ(state.tab_in_slot(0), "c2");
  EXPECT_EQ(state.tab_in_slot(2), "c4");
  EXPECT_EQ(state.tab_in_slot(3), "");
  EXPECT_EQ(state.count(), 4u);
}

TEST(ArTopicsPanelState, TheTwelfthTabIsTheLastAndAnythingElseIsRefused)
{
  ArTopicsPanelState state = with_tabs(12);
  EXPECT_EQ(state.count(), 12u);
  std::string why;
  EXPECT_FALSE(state.add(tab("c13"), why));
  EXPECT_EQ(why, "Topics panel is full (12): remove a topic first");
  EXPECT_EQ(state.count(), 12u);
  EXPECT_EQ(state.active(), "c12");

  // The limit counts popped-out and hidden tabs as well.
  ArTopicsPanelState mixed = with_tabs(10);
  EXPECT_GE(mixed.pop_out("c3", why), 0);
  EXPECT_TRUE(mixed.set_hidden("c4", true));
  EXPECT_TRUE(mixed.add(tab("c11"), why));
  EXPECT_TRUE(mixed.add(tab("c12"), why));
  EXPECT_FALSE(mixed.add(tab("c13"), why));

  // A removal makes room.
  state.remove("c5");
  EXPECT_TRUE(state.add(tab("c13"), why));
}

TEST(ArTopicsPanelState, AnEmptyOrKnownContentIdIsRefused)
{
  ArTopicsPanelState state = with_tabs(2);
  std::string why;
  EXPECT_FALSE(state.add(tab(""), why));
  EXPECT_FALSE(why.empty());
  EXPECT_FALSE(state.add(tab("c1"), why));
  EXPECT_EQ(why, "that topic is already in the panel");
  EXPECT_EQ(state.count(), 2u);
}

TEST(ArTopicsPanelState, ContentIdsAreNeverReused)
{
  ArTopicsPanelState state;
  EXPECT_EQ(state.next_content_id(), "c1");
  EXPECT_EQ(state.next_content_id(), "c2");
  std::string why;
  state.add(tab("c1"), why);
  state.remove("c1");
  EXPECT_EQ(state.next_content_id(), "c3");
}

TEST(ArTopicsPanelState, RemovingTheActiveTabPassesItToTheRightThenTheLeftThenNone)
{
  ArTopicsPanelState state = with_tabs(4);
  ASSERT_TRUE(state.set_active("c2"));
  state.remove("c2");
  EXPECT_EQ(state.active(), "c3") << "the right neighbour";
  state.remove("c3");
  EXPECT_EQ(state.active(), "c4");
  state.remove("c4");
  EXPECT_EQ(state.active(), "c1") << "no right neighbour: the left one";
  state.remove("c1");
  EXPECT_EQ(state.active(), "");
  EXPECT_EQ(state.count(), 0u);
  EXPECT_TRUE(state.strip().empty());
}

TEST(ArTopicsPanelState, RemovingATabThatIsNotActiveKeepsTheActiveOne)
{
  ArTopicsPanelState state = with_tabs(4);
  ASSERT_TRUE(state.set_active("c3"));
  state.remove("c1");
  EXPECT_EQ(state.active(), "c3");
  state.remove("nothing");
  EXPECT_EQ(state.count(), 3u);
  EXPECT_EQ(state.strip(), ids({"c2", "c3", "c4"}));
}

TEST(ArTopicsPanelState, SetActiveOnlyTakesTabsOfTheStrip)
{
  ArTopicsPanelState state = with_tabs(3);
  std::string why;
  ASSERT_GE(state.pop_out("c2", why), 0);
  ASSERT_TRUE(state.set_hidden("c3", true));
  EXPECT_FALSE(state.set_active("c2")) << "popped out";
  EXPECT_FALSE(state.set_active("c3")) << "hidden";
  EXPECT_FALSE(state.set_active("c9")) << "unknown";
  EXPECT_TRUE(state.set_active("c1"));
  EXPECT_EQ(state.active(), "c1");
}

TEST(ArTopicsPanelState, TheArrowsScrollByTwoAndNeverChangeTheActiveTab)
{
  ArTopicsPanelState state = with_tabs(8);
  EXPECT_EQ(state.active(), "c8");
  EXPECT_EQ(state.first_visible(), 5u);
  state.scroll(-1);
  EXPECT_EQ(state.first_visible(), 3u);
  state.scroll(-1);
  EXPECT_EQ(state.first_visible(), 1u);
  state.scroll(-1);
  EXPECT_EQ(state.first_visible(), 0u) << "no wrap and no overshoot";
  state.scroll(-1);
  EXPECT_EQ(state.first_visible(), 0u);
  state.scroll(1);
  EXPECT_EQ(state.first_visible(), 2u);
  state.scroll(1);
  state.scroll(1);
  EXPECT_EQ(state.first_visible(), 5u) << "the last tab stands on the strip, no further";
  state.scroll(1);
  EXPECT_EQ(state.first_visible(), 5u);
  EXPECT_EQ(state.active(), "c8") << "the arrows never change the active tab";
  state.scroll(0);
  EXPECT_EQ(state.first_visible(), 5u);
}

TEST(ArTopicsPanelState, WithThreeTabsOrFewerBothArrowsAreDimmedAndScrollDoesNothing)
{
  ArTopicsPanelState state = with_tabs(3);
  state.scroll(1);
  state.scroll(-1);
  EXPECT_EQ(state.first_visible(), 0u);
  const auto doc = as_map(state.update());
  EXPECT_EQ(at(doc, "strip.left_on"), UiValue(false));
  EXPECT_EQ(at(doc, "strip.right_on"), UiValue(false));
}

TEST(ArTopicsPanelState, TheArrowOnTheSideOfAnActiveTabThatIsOutOfViewCarriesADot)
{
  ArTopicsPanelState state = with_tabs(8);
  auto doc = whole(state);
  EXPECT_EQ(text(at(doc, "strip.left_text")), "<");
  EXPECT_EQ(text(at(doc, "strip.right_text")), ">");
  EXPECT_EQ(at(doc, "strip.left_on"), UiValue(true));
  EXPECT_EQ(at(doc, "strip.right_on"), UiValue(false)) << "the end of the strip";

  state.scroll(-1);
  state.scroll(-1);
  state.scroll(-1);
  doc = whole(state);
  EXPECT_EQ(text(at(doc, "strip.right_text")), "> *") << "c8 is out of view to the right";
  EXPECT_EQ(text(at(doc, "strip.left_text")), "<");
  EXPECT_EQ(at(doc, "strip.left_on"), UiValue(false));
  EXPECT_EQ(at(doc, "strip.right_on"), UiValue(true));

  ASSERT_TRUE(state.set_active("c1"));
  state.scroll(1);
  state.scroll(1);
  doc = whole(state);
  EXPECT_EQ(text(at(doc, "strip.left_text")), "< *") << "c1 is out of view to the left";
  EXPECT_EQ(text(at(doc, "strip.right_text")), ">");

  ASSERT_TRUE(state.set_active("c5"));
  doc = whole(state);
  EXPECT_EQ(text(at(doc, "strip.left_text")), "<") << "the strip follows a tab that is pressed";
  EXPECT_EQ(text(at(doc, "strip.right_text")), ">");
}

TEST(ArTopicsPanelState, PopOutTakesTheLowestFreeSlotAndEveryTabCanLeaveTheStrip)
{
  ArTopicsPanelState state = with_tabs(6);
  std::string why;
  EXPECT_EQ(state.pop_out("c2", why), 0);
  EXPECT_EQ(state.pop_out("c4", why), 1);
  EXPECT_EQ(state.ring_content(0), "c2");
  EXPECT_EQ(state.ring_content(1), "c4");
  EXPECT_EQ(state.ring_content(2), "");
  EXPECT_EQ(state.popped_count(), 2u);
  EXPECT_EQ(state.strip(), ids({"c1", "c3", "c5", "c6"}));

  state.back("c2");
  EXPECT_EQ(state.pop_out("c3", why), 0) << "the slot that was freed is the lowest one";
  EXPECT_EQ(state.pop_out("c1", why), 2);
  EXPECT_EQ(state.pop_out("c5", why), 3);
  EXPECT_EQ(state.popped_count(), 4u);
  EXPECT_EQ(state.pop_out("c6", why), 4) << "a fifth pop-out is taken";
  EXPECT_EQ(state.popped_count(), 5u);
  EXPECT_EQ(state.find("c6")->ring_slot, 4);
  EXPECT_EQ(state.strip(), ids({"c2"}));
}

TEST(ArTopicsPanelState, TheRingHasOneSlotPerTabAndTheRefusalTextNamesTheLimit)
{
  EXPECT_EQ(static_cast<std::size_t>(topics::kRingSlots), topics::kMaxTopics);
  ArTopicsPanelState state = with_tabs(static_cast<int>(topics::kMaxTopics));
  std::string why;
  for (int i = 1; i <= topics::kRingSlots; ++i) {
    EXPECT_EQ(state.pop_out("c" + std::to_string(i), why), i - 1) << why;
  }
  EXPECT_EQ(state.popped_count(), topics::kMaxTopics);
  EXPECT_EQ(state.strip().size(), 0u);
  // Nothing is left to pop out; a slot beyond the limit is refused by name.
  EXPECT_EQ(state.pop_out("c1", why, topics::kRingSlots), -1);
  EXPECT_EQ(why, "already popped out");
  state.back("c7");
  EXPECT_EQ(state.pop_out("c7", why, topics::kRingSlots), -1);
  EXPECT_EQ(why, "no such pop-out panel");
  EXPECT_EQ(std::string(topics::kRefusalRingFull),
    "All 12 pop-out panels are in use: return one first");
  EXPECT_EQ(state.pop_out("c7", why), 6) << "the freed slot is taken again";
}

TEST(ArTopicsPanelState, PopOutRefusesWhatCannotBePoppedOut)
{
  ArTopicsPanelState state = with_tabs(3);
  std::string why;
  EXPECT_EQ(state.pop_out("nothing", why), -1);
  EXPECT_EQ(why, "no such topic");
  EXPECT_EQ(state.pop_out("c1", why), 0);
  EXPECT_EQ(state.pop_out("c1", why), -1);
  EXPECT_EQ(why, "already popped out");
  EXPECT_EQ(state.pop_out("c2", why, 0), -1);
  EXPECT_EQ(why, "that panel is in use");
  EXPECT_EQ(state.pop_out("c2", why, topics::kRingSlots), -1);
  EXPECT_EQ(why, "no such pop-out panel");
  EXPECT_EQ(state.pop_out("c2", why, 7), 7) << "a restore names the slot";
  EXPECT_EQ(state.ring_content(7), "c2");
}

TEST(ArTopicsPanelState, PoppingOutTheActiveTabActivatesItsRightNeighbourThenTheLeftOne)
{
  ArTopicsPanelState state = with_tabs(3);
  std::string why;
  ASSERT_TRUE(state.set_active("c2"));
  ASSERT_EQ(state.pop_out("c2", why), 0);
  EXPECT_EQ(state.active(), "c3");
  ASSERT_EQ(state.pop_out("c3", why), 1);
  EXPECT_EQ(state.active(), "c1") << "no right neighbour: the left one";
  ASSERT_EQ(state.pop_out("c1", why), 2);
  EXPECT_EQ(state.active(), "") << "nothing is left in the strip";
  EXPECT_EQ(state.count(), 3u);

  // A tab that is not active leaves the active one as it is.
  ArTopicsPanelState other = with_tabs(3);
  ASSERT_TRUE(other.set_active("c3"));
  ASSERT_EQ(other.pop_out("c1", why), 0);
  EXPECT_EQ(other.active(), "c3");
}

TEST(ArTopicsPanelState, BackReturnsTheTabAtItsOldIndexAndMakesItActive)
{
  ArTopicsPanelState state = with_tabs(5);
  std::string why;
  ASSERT_EQ(state.pop_out("c3", why), 0);
  EXPECT_EQ(state.strip(), ids({"c1", "c2", "c4", "c5"}));
  state.back("c3");
  EXPECT_EQ(state.strip(), ids({"c1", "c2", "c3", "c4", "c5"}));
  EXPECT_EQ(state.active(), "c3");
  EXPECT_EQ(state.find("c3")->ring_slot, -1);
  EXPECT_EQ(state.ring_content(0), "");
  state.back("c3");
  EXPECT_EQ(state.strip().size(), 5u) << "a tab that is not popped out stays where it is";
  state.back("nothing");
}

TEST(ArTopicsPanelState, BackGoesToTheEndWhenTheStripBecameShorter)
{
  ArTopicsPanelState state = with_tabs(5);
  std::string why;
  ASSERT_EQ(state.pop_out("c5", why), 0);
  state.remove("c3");
  state.remove("c4");
  EXPECT_EQ(state.strip(), ids({"c1", "c2"}));
  state.back("c5");
  EXPECT_EQ(state.strip(), ids({"c1", "c2", "c5"}));
  EXPECT_EQ(state.active(), "c5");
}

TEST(ArTopicsPanelState, BackScrollsTheStripToTheReturnedTab)
{
  ArTopicsPanelState state = with_tabs(8);
  std::string why;
  ASSERT_EQ(state.pop_out("c1", why), 0);
  ASSERT_TRUE(state.set_active("c8"));
  state.scroll(1);
  state.back("c1");
  EXPECT_EQ(state.strip().front(), "c1");
  EXPECT_EQ(state.active(), "c1");
  EXPECT_EQ(state.first_visible(), 0u);
}

TEST(ArTopicsPanelState, AHiddenTabLeavesTheStripAndComesBackActive)
{
  ArTopicsPanelState state = with_tabs(4);
  ASSERT_TRUE(state.set_active("c2"));
  EXPECT_TRUE(state.set_hidden("c2", true));
  EXPECT_EQ(state.strip(), ids({"c1", "c3", "c4"}));
  EXPECT_EQ(state.active(), "c3");
  EXPECT_TRUE(state.find("c2")->hidden);
  EXPECT_EQ(state.count(), 4u) << "kept";
  EXPECT_TRUE(state.set_hidden("c2", true)) << "hiding twice is not an error";
  EXPECT_FALSE(state.set_hidden("nothing", true));

  EXPECT_TRUE(state.set_hidden("c2", false));
  EXPECT_EQ(state.strip(), ids({"c1", "c2", "c3", "c4"}));
  EXPECT_EQ(state.active(), "c2");
  EXPECT_FALSE(state.find("c2")->hidden);
}

TEST(ArTopicsPanelState, HidingAPoppedOutTabReturnsItFirstAndKeepsItOutOfTheStrip)
{
  ArTopicsPanelState state = with_tabs(3);
  std::string why;
  ASSERT_EQ(state.pop_out("c2", why), 0);
  EXPECT_TRUE(state.set_hidden("c2", true));
  EXPECT_EQ(state.ring_content(0), "");
  EXPECT_EQ(state.find("c2")->ring_slot, -1);
  EXPECT_EQ(state.strip(), ids({"c1", "c3"}));
  EXPECT_TRUE(state.set_hidden("c2", false));
  EXPECT_EQ(state.strip(), ids({"c1", "c2", "c3"})) << "its old index";
}

TEST(ArTopicsPanelState, TheCompositionHoldsEveryTabPoppedOutAndHiddenOnesAndTheTfTree)
{
  ArTopicsPanelState state = with_tabs(3);
  TopicsTab tf;
  tf.content_id = topics::kTfContentId;
  tf.name = "TF";
  std::string why;
  ASSERT_TRUE(state.add(tf, why));
  EXPECT_TRUE(state.find("tf")->is_tf);
  ASSERT_GE(state.pop_out("c1", why), 0);
  ASSERT_TRUE(state.set_hidden("c2", true));
  EXPECT_EQ(state.composition(), ids({"c1", "c2", "c3", "tf"}));
  state.remove("c3");
  EXPECT_EQ(state.composition(), ids({"c1", "c2", "tf"}));
}

TEST(ArTopicsPanelState, TheCompositionVersionRisesOnAnAddAndNotOnARemoval)
{
  ArTopicsPanelState state;
  const std::uint64_t empty = state.composition_version();
  std::string why;
  state.add(tab("c1"), why);
  const std::uint64_t one = state.composition_version();
  EXPECT_GT(one, empty);
  state.add(tab("c2"), why);
  const std::uint64_t two = state.composition_version();
  EXPECT_GT(two, one);
  state.remove("c1");
  EXPECT_EQ(state.composition_version(), two) << "the page keeps the content until the next add";
  state.touch_composition();
  EXPECT_GT(state.composition_version(), two);
}

TEST(ArTopicsPanelState, ATabThatComesWithARingSlotIsAddedPoppedOut)
{
  ArTopicsPanelState state = with_tabs(2);
  std::string why;
  EXPECT_TRUE(state.add(tab("c3", "", 2), why));
  EXPECT_EQ(state.ring_content(2), "c3");
  EXPECT_EQ(state.strip(), ids({"c1", "c2"}));
  EXPECT_EQ(state.active(), "c2") << "a restored pop-out does not take the active place";
  EXPECT_FALSE(state.add(tab("c4", "", 2), why));
  EXPECT_EQ(why, "that panel is in use");
  EXPECT_FALSE(state.add(tab("c5", "", topics::kRingSlots), why));
  EXPECT_EQ(why, "no such pop-out panel");
  TopicsTab both = tab("c6", "", 1);
  both.hidden = true;
  EXPECT_FALSE(state.add(both, why));
  state.back("c3");
  EXPECT_EQ(state.strip(), ids({"c1", "c2", "c3"})) << "at the end: it never stood in the strip";

  TopicsTab hidden = tab("c7");
  hidden.hidden = true;
  EXPECT_TRUE(state.add(hidden, why));
  EXPECT_EQ(state.strip(), ids({"c1", "c2", "c3"}));
  EXPECT_EQ(state.active(), "c3");
}

TEST(ArTopicsPanelState, ATabShowsTheLastNameSegmentAndTheNamespaceCutAtTheLeft)
{
  ArTopicsPanelState state;
  std::string why;
  state.add(tab("c1", "/qar_demo/odom"), why);
  state.add(tab("c2", "/a_long_namespace_name/and_a_long_topic_name"), why);
  state.add(tab("c3", "/clock"), why);
  const auto doc = as_map(state.update());
  EXPECT_EQ(text(at(doc, "strip.s0.title")), "odom");
  EXPECT_EQ(text(at(doc, "strip.s0.detail")), "/qar_demo");
  EXPECT_EQ(text(at(doc, "strip.s1.title")), "...g_topic_name");
  EXPECT_EQ(text(at(doc, "strip.s1.title")).size(), 15u);
  EXPECT_EQ(text(at(doc, "strip.s2.title")), "clock");
  EXPECT_EQ(text(at(doc, "strip.s2.detail")), "/");
  EXPECT_EQ(at(doc, "strip.s0.active"), UiValue(false));
  EXPECT_EQ(at(doc, "strip.s2.active"), UiValue(true));
  EXPECT_EQ(at(doc, "strip.s1.show"), UiValue(true));
}

TEST(ArTopicsPanelState, AStaleTabGetsAMarkAfterItsTitleAndTheDetailNamesTheKind)
{
  ArTopicsPanelState state;
  std::string why;
  state.add(tab("c1", "/qar_demo/odom"), why);
  TopicsTab service = tab("c2", "/add_two_ints");
  service.kind = "service";
  state.add(service, why);
  TopicsTab action = tab("c3", "/ns/fibonacci");
  action.kind = "action";
  state.add(action, why);
  state.set_stale("c1", true);
  state.set_stale("c3", true);
  const auto doc = as_map(state.update());
  EXPECT_EQ(text(at(doc, "strip.s0.title")), "odom *");
  EXPECT_EQ(text(at(doc, "strip.s1.title")), "add_two_ints");
  EXPECT_EQ(text(at(doc, "strip.s1.detail")), "service");
  EXPECT_EQ(text(at(doc, "strip.s2.title")), "fibonacci *");
  EXPECT_EQ(text(at(doc, "strip.s2.detail")), "action");

  state.set_stale("c1", false);
  state.set_stale("nothing", true);
  const auto changed = as_map(state.update());
  EXPECT_EQ(changed.size(), 1u) << "only the title of c1";
  EXPECT_EQ(text(at(changed, "strip.s0.title")), "odom");
}

TEST(ArTopicsPanelState, TheTfTabReadsTfTreeAndTheNumberOfFrames)
{
  ArTopicsPanelState state;
  std::string why;
  TopicsTab tf;
  tf.content_id = "tf";
  tf.name = "TF";
  state.add(tf, why);
  state.set_tf_frames(23);
  auto doc = whole(state);
  EXPECT_EQ(text(at(doc, "strip.s0.title")), "TF tree");
  EXPECT_EQ(text(at(doc, "strip.s0.detail")), "23 frames");
  EXPECT_EQ(text(at(doc, "act.title")), "TF tree");
  EXPECT_EQ(text(at(doc, "act.detail")), "23 frames - tab 1 of 1");
  state.set_tf_frames(1);
  doc = whole(state);
  EXPECT_EQ(text(at(doc, "strip.s0.detail")), "1 frame");
}

TEST(ArTopicsPanelState, TheActionRowNamesTheTopicTheTypeAndThePlace)
{
  ArTopicsPanelState state = with_tabs(8);
  ASSERT_TRUE(state.set_active("c2"));
  auto doc = as_map(state.update());
  EXPECT_EQ(at(doc, "act.show"), UiValue(true));
  EXPECT_EQ(text(at(doc, "act.title")), "/qar_demo/c2");
  EXPECT_EQ(text(at(doc, "act.detail")), "Live - nav_msgs/msg/Odometry - tab 2 of 8");
  EXPECT_EQ(at(doc, "tabs.active"), UiValue("c2"));

  state.set_writable("c2", true);
  state.set_stale("c2", true);
  state.set_in_graph("c2", false);
  doc = as_map(state.update());
  EXPECT_EQ(
    text(at(doc, "act.detail")),
    "Stale - nav_msgs/msg/Odometry - not in the graph - tab 2 of 8 - writable");
  EXPECT_EQ(doc.size(), 2u) << "the title on the strip and the action row, nothing else";
  EXPECT_EQ(text(at(doc, "strip.s0.title")), "c2 *");

  // The title of a long topic is cut at the left to 30 characters.
  std::string why;
  state.add(tab("c9", "/robot_with_a_very_long_namespace/and/a_long_topic_name"), why);
  doc = as_map(state.update());
  EXPECT_EQ(text(at(doc, "act.title")).size(), 30u);
  EXPECT_EQ(text(at(doc, "act.title")).substr(0, 3), "...");
}

TEST(ArTopicsPanelState, ThePopOutButtonReadsOpeningWhileThePanelIsMade)
{
  ArTopicsPanelState state = with_tabs(1);
  auto doc = as_map(state.update());
  EXPECT_EQ(text(at(doc, "act.popout_text")), "Pop out");
  EXPECT_EQ(at(doc, "act.popout_on"), UiValue(true));
  state.set_popout_pending(true);
  doc = as_map(state.update());
  EXPECT_EQ(doc.size(), 1u);
  EXPECT_EQ(text(at(doc, "act.popout_text")), "Opening ...");
  state.set_popout_pending(false);
  doc = as_map(state.update());
  EXPECT_EQ(text(at(doc, "act.popout_text")), "Pop out");
}

TEST(ArTopicsPanelState, TheTwoEmptyStatesOfThePanel)
{
  ArTopicsPanelState state;
  auto doc = whole(state);
  EXPECT_EQ(at(doc, "empty.show"), UiValue(true));
  EXPECT_EQ(text(at(doc, "empty.text")), "No topics chosen yet");
  EXPECT_EQ(
    text(at(doc, "empty.detail")),
    "Open the Topics tab of the QAR control panel and switch a topic on");
  EXPECT_EQ(at(doc, "act.show"), UiValue(false));
  EXPECT_EQ(at(doc, "act.popout_on"), UiValue(false));
  EXPECT_EQ(at(doc, "tabs.active"), UiValue(""));
  EXPECT_EQ(at(doc, "strip.s0.show"), UiValue(false));
  EXPECT_EQ(at(doc, "strip.left_on"), UiValue(false));

  std::string why;
  state.add(tab("c1"), why);
  state.add(tab("c2"), why);
  ASSERT_EQ(state.pop_out("c1", why), 0);
  ASSERT_EQ(state.pop_out("c2", why), 1);
  doc = whole(state);
  EXPECT_EQ(at(doc, "empty.show"), UiValue(true));
  EXPECT_EQ(text(at(doc, "empty.text")), "All chosen topics are popped out (2)");
  EXPECT_EQ(
    text(at(doc, "empty.detail")), "Press < Back to Topics on a popped-out panel to return it");

  state.back("c1");
  doc = whole(state);
  EXPECT_EQ(at(doc, "empty.show"), UiValue(false));
  EXPECT_EQ(text(at(doc, "empty.text")), "");
}

TEST(ArTopicsPanelState, UpdateReturnsOnlyTheChangedPathsAndResyncHoldsTheWholeDocument)
{
  ArTopicsPanelState state = with_tabs(2);
  EXPECT_TRUE(state.resync_patch().empty()) << "before the first update";
  const std::vector<PatchEntry> first = state.update();
  EXPECT_GT(first.size(), 20u);
  EXPECT_TRUE(state.update().empty()) << "nothing changed";

  ASSERT_TRUE(state.set_active("c1"));
  const auto changed = as_map(state.update());
  EXPECT_EQ(at(changed, "tabs.active"), UiValue("c1"));
  EXPECT_EQ(at(changed, "strip.s0.active"), UiValue(true));
  EXPECT_EQ(at(changed, "strip.s1.active"), UiValue(false));
  EXPECT_EQ(text(at(changed, "act.title")), "/qar_demo/c1");

  const std::vector<PatchEntry> resync = state.resync_patch();
  ASSERT_EQ(resync.size(), 1u);
  EXPECT_TRUE(resync[0].path.empty());
  EXPECT_TRUE(resync[0].value.is_object());
  EXPECT_EQ(state.full_document(), resync[0].value);
}

TEST(ArTopicsPanelState, TheStripSlotsFollowTheScrollPosition)
{
  ArTopicsPanelState state = with_tabs(6);
  state.scroll(-1);
  state.scroll(-1);
  const auto doc = as_map(state.update());
  EXPECT_EQ(text(at(doc, "strip.s0.title")), "c1");
  EXPECT_EQ(text(at(doc, "strip.s2.title")), "c3");
  EXPECT_EQ(state.tab_in_slot(1), "c2");
  state.scroll(1);
  const auto moved = as_map(state.update());
  EXPECT_EQ(text(at(moved, "strip.s0.title")), "c3");
  EXPECT_EQ(text(at(moved, "strip.s2.title")), "c5");
  EXPECT_EQ(state.tab_in_slot(2), "c5");
}

// --- Frames ------------------------------------------------------------------------------------

namespace
{

using qar_rviz_streaming::FramePhase;
using qar_rviz_streaming::FrameReadiness;

const char * kPathA = "/p/00000000000000000000000000000001/";
const char * kPathB = "/p/00000000000000000000000000000002/";

std::string path_of(std::size_t n)
{
  std::string digits = std::to_string(n);
  return "/p/" + std::string(32 - digits.size(), '0') + digits + "/";
}

TopicsTab tf_tab()
{
  TopicsTab t;
  t.content_id = topics::kTfContentId;
  t.name = "TF";
  t.is_tf = true;
  return t;
}

/// The paths of a patch in order.
std::vector<std::string> paths_of(const std::vector<PatchEntry> & patch)
{
  std::vector<std::string> out;
  for (const PatchEntry & entry : patch) {
    out.push_back(entry.path);
  }
  return out;
}

std::size_t index_of(const std::vector<std::string> & list, const std::string & item)
{
  return static_cast<std::size_t>(std::find(list.begin(), list.end(), item) - list.begin());
}

}  // namespace

TEST(ArTopicsPanelFrames, ATabTakesTheLowestFreeSlotAndTheTfTabNone)
{
  ArTopicsPanelState state;
  std::string why;
  ASSERT_TRUE(state.add(tab("c1"), why));
  ASSERT_TRUE(state.add(tf_tab(), why));
  ASSERT_TRUE(state.add(tab("c2"), why));
  ASSERT_TRUE(state.add(tab("c3"), why));
  EXPECT_EQ(state.find("c1")->frame_slot, 0);
  EXPECT_EQ(state.find("tf")->frame_slot, -1);
  EXPECT_EQ(state.find("c2")->frame_slot, 1);
  EXPECT_EQ(state.find("c3")->frame_slot, 2);
  EXPECT_EQ(state.frame_content(1), "c2");
  EXPECT_EQ(state.frame_content(3), "");
  // A slot that is given up is the next one taken; the others keep theirs.
  state.remove("c2");
  EXPECT_EQ(state.frame_content(1), "");
  ASSERT_TRUE(state.add(tab("c4"), why));
  EXPECT_EQ(state.find("c4")->frame_slot, 1);
  EXPECT_EQ(state.find("c3")->frame_slot, 2);
  EXPECT_EQ(state.frame_readiness("tf"), nullptr);
  EXPECT_EQ(state.frame_readiness("nope"), nullptr);
}

TEST(ArTopicsPanelFrames, TwelveTabsFillTwelveSlotsAndTheThirteenthIsRefused)
{
  ArTopicsPanelState state;
  std::string why;
  for (std::size_t i = 1; i <= topics::kMaxTopics; ++i) {
    ASSERT_TRUE(state.add(tab("c" + std::to_string(i)), why)) << i << " " << why;
  }
  std::vector<int> slots;
  for (std::size_t i = 1; i <= topics::kMaxTopics; ++i) {
    slots.push_back(state.find("c" + std::to_string(i))->frame_slot);
  }
  std::vector<int> expected;
  for (int i = 0; i < static_cast<int>(topics::kFrameSlots); ++i) {
    expected.push_back(i);
  }
  EXPECT_EQ(slots, expected);
  EXPECT_FALSE(state.add(tab("c13"), why));
  EXPECT_EQ(why, topics::kRefusalFull);
  EXPECT_EQ(state.find("c13"), nullptr);
  // Eleven topics and the TF tree are twelve tabs too.
  ArTopicsPanelState with_tf;
  for (std::size_t i = 1; i <= 11; ++i) {
    ASSERT_TRUE(with_tf.add(tab("c" + std::to_string(i)), why));
  }
  ASSERT_TRUE(with_tf.add(tf_tab(), why));
  EXPECT_EQ(with_tf.count(), 12u);
  EXPECT_FALSE(with_tf.add(tab("c12"), why));
}

TEST(ArTopicsPanelFrames, AFramePathIsTheOnesThePageRuntimeLoads)
{
  using topics::is_frame_path;
  const std::string head = "/p/0123456789abcdef0123456789abcdef/";
  EXPECT_TRUE(is_frame_path(kPathA));
  EXPECT_TRUE(is_frame_path(head));
  EXPECT_TRUE(is_frame_path(head + "?frame=1"));
  EXPECT_TRUE(is_frame_path(head + "?" + std::string(64, 'a')));
  EXPECT_FALSE(is_frame_path(head + "?" + std::string(65, 'a')));
  for (const char * bad : {"", "/", "/p/", "javascript:alert(1)", "about:blank",
      "http://127.0.0.1:1/p/0123456789abcdef0123456789abcdef/",
      "//x/p/0123456789abcdef0123456789abcdef/", "/p/0123456789ABCDEF0123456789ABCDEF/",
      "/p/0123456789abcdef0123456789abcde/", "/p/0123456789abcdef0123456789abcdef",
      "/p/0123456789abcdef0123456789abcdef/x", "/p/0123456789abcdef0123456789abcdef/?<s>",
      "/q/0123456789abcdef0123456789abcdef/", " /p/0123456789abcdef0123456789abcdef/"}) {
    EXPECT_FALSE(is_frame_path(bad)) << bad;
  }
}

TEST(ArTopicsPanelFrames, ThePathIsCutFromThePageAddress)
{
  using topics::frame_path_of_url;
  const std::string head = "/p/0123456789abcdef0123456789abcdef/";
  EXPECT_EQ(frame_path_of_url("http://127.0.0.1:7777" + head), head);
  EXPECT_EQ(frame_path_of_url("http://localhost" + head + "?a=1#x"), head + "?a=1");
  EXPECT_EQ(frame_path_of_url("http://h:1" + head + "?<s>"), head)
    << "a query that is not acceptable is dropped";
  EXPECT_EQ(frame_path_of_url(head), head);
  EXPECT_EQ(frame_path_of_url("http://h:1/other/"), "");
  EXPECT_EQ(frame_path_of_url("http://h:1"), "");
  EXPECT_EQ(frame_path_of_url(""), "");
  EXPECT_EQ(frame_path_of_url("http://h:1/p/xyz/"), "");
}

TEST(ArTopicsPanelFrames, TheDocumentHoldsTheFramesOnlyWhenTheyAreSwitchedOn)
{
  ArTopicsPanelState off = with_tabs(2);
  const auto before = whole(off);
  for (const auto & entry : before) {
    EXPECT_NE(entry.first.compare(0, 6, "frames"), 0) << entry.first;
  }
  EXPECT_EQ(before.count("tabs.slot"), 0u);

  ArTopicsPanelState on = with_tabs(2);
  on.set_frames_enabled(true);
  const auto first = as_map(on.update());
  EXPECT_EQ(at(first, "tabs.slot"), UiValue("1")) << "c2 is the active tab, in slot 1";
  for (std::size_t slot = 0; slot < topics::kFrameSlots; ++slot) {
    EXPECT_EQ(first.count(topics::frame_path(slot, "src")), 1u) << slot;
    EXPECT_EQ(first.count(topics::frame_path(slot, "ready")), 1u) << slot;
    EXPECT_EQ(first.count(topics::frame_path(slot, "loading")), 1u) << slot;
    EXPECT_EQ(at(first, topics::frame_path(slot, "src")), UiValue("")) << slot;
    EXPECT_EQ(at(first, topics::frame_path(slot, "ready")), UiValue(false)) << slot;
  }
  EXPECT_EQ(text(at(first, "frames.f0.loading")), "Loading /qar_demo/c1 ...");
  EXPECT_EQ(text(at(first, "frames.f1.loading")), "Loading /qar_demo/c2 ...");
  EXPECT_EQ(text(at(first, "frames.f2.loading")), "");
  // Everything else of the document is the same as without frames.
  for (const auto & entry : before) {
    EXPECT_EQ(at(first, entry.first), entry.second) << entry.first;
  }
}

TEST(ArTopicsPanelFrames, ASwitchWritesTheSlotOfTheActiveTabAndNoFrameValue)
{
  ArTopicsPanelState state = with_tabs(3);
  state.set_frames_enabled(true);
  state.update();
  ASSERT_TRUE(state.set_active("c1"));
  auto changed = as_map(state.update());
  EXPECT_EQ(at(changed, "tabs.slot"), UiValue("0"));
  for (const auto & entry : changed) {
    EXPECT_NE(entry.first.compare(0, 6, "frames"), 0)
      << "a switch writes no frame value: " << entry.first;
  }

  // The TF tab: its section is shown, no frame is.
  std::string why;
  ASSERT_TRUE(state.add(tf_tab(), why));
  changed = as_map(state.update());
  EXPECT_EQ(at(changed, "tabs.slot"), UiValue("tf"));
  EXPECT_EQ(at(changed, "tabs.active"), UiValue("tf"));
  for (std::size_t slot = 0; slot < topics::kFrameSlots; ++slot) {
    EXPECT_EQ(changed.count(topics::frame_path(slot, "src")), 0u) << slot;
  }

  // No tab: no slot.
  state.remove("c1");
  state.remove("c2");
  state.remove("c3");
  state.remove("tf");
  changed = as_map(state.update());
  EXPECT_EQ(at(changed, "tabs.slot"), UiValue(""));
}

TEST(ArTopicsPanelFrames, AddingATabChangesOnlyItsOwnFrameAndNeverAnothers)
{
  ArTopicsPanelState state;
  state.set_frames_enabled(true);
  std::string why;
  ASSERT_TRUE(state.add(tab("c1"), why));
  ASSERT_TRUE(state.set_frame_source("c1", kPathA, 0, 0.0));
  state.update();
  ASSERT_TRUE(state.add(tab("c2"), why));
  const auto changed = as_map(state.update());
  for (const auto & entry : changed) {
    if (entry.first.compare(0, 6, "frames") == 0) {
      EXPECT_EQ(entry.first.compare(0, 10, "frames.f1."), 0)
        << "only the frame of the new tab changes: " << entry.first;
    }
  }
  // The new tab is the active one, its frame is not ready and says what it waits for: it never
  // shows the page of the first tab.
  EXPECT_EQ(at(changed, "tabs.slot"), UiValue("1"));
  EXPECT_EQ(state.frame_source("c2"), "");
  EXPECT_EQ(state.frame_phase("c2"), FramePhase::Empty);
  EXPECT_EQ(state.frame_source("c1"), kPathA);
  const auto doc = whole(state);
  EXPECT_EQ(at(doc, "frames.f1.src"), UiValue(""));
  EXPECT_EQ(at(doc, "frames.f1.ready"), UiValue(false));
  EXPECT_EQ(text(at(doc, "frames.f1.loading")), "Loading /qar_demo/c2 ...");
  EXPECT_EQ(at(doc, "frames.f0.src"), UiValue(kPathA));
}

TEST(ArTopicsPanelFrames, TheSlotOfARemovedTabMovesOutOfSightBeforeItsPageIsCleared)
{
  ArTopicsPanelState state = with_tabs(3);
  state.set_frames_enabled(true);
  ASSERT_TRUE(state.set_frame_source("c3", kPathA, 0, 0.0));
  state.update();
  ASSERT_EQ(state.active(), "c3");
  state.remove("c3");
  const std::vector<PatchEntry> patch = state.update();
  const std::vector<std::string> order = paths_of(patch);
  ASSERT_LT(index_of(order, "tabs.slot"), order.size());
  ASSERT_LT(index_of(order, "frames.f2.src"), order.size());
  EXPECT_LT(index_of(order, "tabs.slot"), index_of(order, "frames.f2.src"));
  const auto changed = as_map(patch);
  EXPECT_EQ(at(changed, "tabs.slot"), UiValue("1")) << "the left neighbour c2";
  EXPECT_EQ(at(changed, "frames.f2.src"), UiValue(""));
  EXPECT_EQ(at(changed, "frames.f2.loading"), UiValue(""));
  EXPECT_EQ(changed.count("frames.f2.ready"), 0u) << "it was not ready and is not";

  // The slot is free: the next tab takes it, with its own words and without the old page.
  std::string why;
  ASSERT_TRUE(state.add(tab("c9", "/robot/odom"), why));
  EXPECT_EQ(state.find("c9")->frame_slot, 2);
  const auto doc = whole(state);
  EXPECT_EQ(at(doc, "frames.f2.src"), UiValue(""));
  EXPECT_EQ(at(doc, "frames.f2.ready"), UiValue(false));
  EXPECT_EQ(text(at(doc, "frames.f2.loading")), "Loading /robot/odom ...");
}

TEST(ArTopicsPanelFrames, ARemovedTabThatWasReadyTakesItsReadyFlagWithIt)
{
  ArTopicsPanelState state = with_tabs(2);
  state.set_frames_enabled(true);
  ASSERT_TRUE(state.set_frame_source("c2", kPathA, 0, 0.0));
  state.observe_frame("c2", 1, 0.1, 0.1);
  ASSERT_EQ(state.frame_phase("c2"), FramePhase::Ready);
  EXPECT_EQ(at(whole(state), "frames.f1.ready"), UiValue(true));
  state.remove("c2");
  const auto changed = as_map(state.update());
  EXPECT_EQ(at(changed, "frames.f1.ready"), UiValue(false));
  EXPECT_EQ(at(changed, "frames.f1.src"), UiValue(""));
}

TEST(ArTopicsPanelFrames, APoppedOutTabKeepsItsFrameAndBackShowsItAtOnce)
{
  ArTopicsPanelState state = with_tabs(2);
  state.set_frames_enabled(true);
  ASSERT_TRUE(state.set_frame_source("c1", kPathA, 0, 0.0));
  state.observe_frame("c1", 1, std::nullopt, 0.1);
  state.observe_frame("c1", 1, 0.2, 0.3);
  ASSERT_EQ(state.frame_phase("c1"), FramePhase::Ready);
  ASSERT_TRUE(state.set_active("c1"));
  state.update();
  std::string why;
  ASSERT_EQ(state.pop_out("c1", why), 0);
  auto changed = as_map(state.update());
  EXPECT_EQ(state.find("c1")->frame_slot, 0) << "the tab keeps its frame";
  EXPECT_EQ(changed.count("frames.f0.src"), 0u) << "its page stays loaded, hidden";
  EXPECT_EQ(changed.count("frames.f0.ready"), 0u);
  EXPECT_EQ(at(changed, "tabs.slot"), UiValue("1")) << "c2 became the active tab";
  state.back("c1");
  changed = as_map(state.update());
  EXPECT_EQ(at(changed, "tabs.slot"), UiValue("0"));
  EXPECT_EQ(changed.count("frames.f0.src"), 0u);
  EXPECT_EQ(at(whole(state), "frames.f0.ready"), UiValue(true)) << "ready, so it shows at once";
}

TEST(ArTopicsPanelFrames, TheSourceIsRefusedForWhatHasNoFrameAndNeverRestartsTheSamePath)
{
  ArTopicsPanelState state = with_tabs(1);
  std::string why;
  ASSERT_TRUE(state.add(tf_tab(), why));
  EXPECT_FALSE(state.set_frame_source("tf", kPathA, 0, 0.0));
  EXPECT_FALSE(state.set_frame_source("nope", kPathA, 0, 0.0));
  EXPECT_FALSE(
    state.set_frame_source("c1", "http://x/p/00000000000000000000000000000001/", 0, 0.0));
  EXPECT_FALSE(state.set_frame_source("c1", "", 0, 0.0));
  EXPECT_EQ(state.frame_source("c1"), "");
  ASSERT_TRUE(state.set_frame_source("c1", kPathA, 0, 1.0));
  state.observe_frame("c1", 1, std::nullopt, 1.5);
  ASSERT_EQ(state.frame_phase("c1"), FramePhase::Waiting);
  ASSERT_TRUE(state.set_frame_source("c1", kPathA, 5, 2.0));
  EXPECT_EQ(state.frame_phase("c1"), FramePhase::Waiting) << "the same address changes nothing";
  ASSERT_TRUE(state.set_frame_source("c1", kPathB, 1, 3.0));
  EXPECT_EQ(state.frame_phase("c1"), FramePhase::Loading) << "another address starts again";
  EXPECT_EQ(state.frame_source("c1"), kPathB);
}

TEST(FrameReadiness, TheViewerThenTheFirstMessageMakeTheFrameReadyOfATopicWithoutData)
{
  FrameReadiness frame;
  EXPECT_EQ(frame.phase(), FramePhase::Empty);
  frame.observe(3, 1.0, 1.0);
  EXPECT_EQ(frame.phase(), FramePhase::Empty) << "nothing to wait for before the address";
  frame.start(1, 10.0);
  EXPECT_EQ(frame.phase(), FramePhase::Loading);
  // A message that comes while nobody looks does not end the wait for the viewer.
  frame.observe(1, 10.1, 10.2);
  EXPECT_EQ(frame.phase(), FramePhase::Loading);
  frame.observe(2, std::nullopt, 10.4);
  EXPECT_EQ(frame.phase(), FramePhase::Waiting) << "the tool has sent nothing yet";
  EXPECT_NEAR(frame.viewer_ms(), 400.0, 1e-6);
  frame.observe(2, std::nullopt, 11.0);
  EXPECT_EQ(frame.phase(), FramePhase::Waiting);
  frame.observe(2, 11.2, 11.3);
  EXPECT_EQ(frame.phase(), FramePhase::Ready);
  EXPECT_NEAR(frame.ready_ms(), 1300.0, 1e-6);
  EXPECT_NEAR(frame.data_ms(), 1200.0, 1e-6);
  // It stays ready.
  frame.observe(0, std::nullopt, 99.0);
  EXPECT_EQ(frame.phase(), FramePhase::Ready);
}

// A latched or slow topic (a map, a pose published once) has its last message in the document the
// page gets at connect: the frame is ready at the viewer, not after the next message.
TEST(FrameReadiness, TheLastMessageCountsWheneverItCameSoALatchedTopicIsReadyAtTheViewer)
{
  FrameReadiness latched;
  latched.start(1, 10.0);
  latched.observe(1, 2.0, 10.2);  // the message is older than the frame; no viewer yet
  EXPECT_EQ(latched.phase(), FramePhase::Loading);
  latched.observe(2, 2.0, 10.4);
  EXPECT_EQ(latched.phase(), FramePhase::Ready) << "ready at the viewer: 400 ms < 1500 ms";
  EXPECT_NEAR(latched.viewer_ms(), 400.0, 1e-6);
  EXPECT_NEAR(latched.ready_ms(), 400.0, 1e-6);
  EXPECT_NEAR(latched.data_ms(), 0.0, 1e-6) << "the message came before the frame started";

  FrameReadiness slow;  // one message every 4 s, the last one came between start and viewer
  slow.start(0, 20.0);
  slow.observe(1, 20.1, 20.3);
  EXPECT_EQ(slow.phase(), FramePhase::Ready);
  EXPECT_NEAR(slow.ready_ms(), 300.0, 1e-6);
  EXPECT_NEAR(slow.data_ms(), 100.0, 1e-6);
}

TEST(FrameReadiness, AMessageThatIsThereWhenTheViewerComesEndsTheWaitAtOnce)
{
  FrameReadiness frame;
  frame.start(0, 5.0);
  frame.observe(1, 5.25, 5.25);
  EXPECT_EQ(frame.phase(), FramePhase::Ready) << "a message at the time of the viewer counts";
  EXPECT_NEAR(frame.viewer_ms(), 250.0, 1e-6);
  EXPECT_NEAR(frame.ready_ms(), 250.0, 1e-6);
}

TEST(FrameReadiness, ASilentTopicIsReadyFiveSecondsAfterTheViewerCame)
{
  FrameReadiness frame;
  frame.start(0, 100.0);
  frame.observe(1, std::nullopt, 100.5);
  ASSERT_EQ(frame.phase(), FramePhase::Waiting);
  frame.observe(1, std::nullopt, 104.99);
  EXPECT_EQ(frame.phase(), FramePhase::Waiting);
  frame.observe(1, std::nullopt, 105.5);
  EXPECT_EQ(frame.phase(), FramePhase::Ready) << "stale: the page shows its own stale state";
  EXPECT_LT(frame.data_ms(), 0.0);
  EXPECT_NEAR(frame.ready_ms(), 5500.0, 1e-6);
}

TEST(FrameReadiness, AViewerThatLeavesDoesNotCountAndTheNextOneIsTheFrames)
{
  FrameReadiness frame;
  frame.start(2, 0.0);
  frame.observe(1, std::nullopt, 0.5);
  EXPECT_EQ(frame.phase(), FramePhase::Loading) << "a viewer left";
  frame.observe(1, std::nullopt, 0.7);
  EXPECT_EQ(frame.phase(), FramePhase::Loading);
  frame.observe(2, std::nullopt, 0.9);
  EXPECT_EQ(frame.phase(), FramePhase::Waiting);
  frame.clear();
  EXPECT_EQ(frame.phase(), FramePhase::Empty);
}

TEST(ArTopicsPanelFrames, TheWordsOfAFrameFollowItsReadiness)
{
  ArTopicsPanelState state = with_tabs(1);
  state.set_frames_enabled(true);
  EXPECT_EQ(text(at(whole(state), "frames.f0.loading")), "Loading /qar_demo/c1 ...");
  ASSERT_TRUE(state.set_frame_source("c1", kPathA, 0, 0.0));
  EXPECT_EQ(text(at(whole(state), "frames.f0.loading")), "Loading /qar_demo/c1 ...");
  state.observe_frame("c1", 1, std::nullopt, 0.3);
  auto doc = whole(state);
  EXPECT_EQ(text(at(doc, "frames.f0.loading")), "Waiting for the first message on /qar_demo/c1");
  EXPECT_EQ(at(doc, "frames.f0.ready"), UiValue(false));
  state.observe_frame("c1", 1, 0.5, 0.6);
  doc = whole(state);
  EXPECT_EQ(at(doc, "frames.f0.ready"), UiValue(true));
  EXPECT_EQ(text(at(doc, "frames.f0.loading")), "");
  EXPECT_EQ(at(doc, "frames.f0.src"), UiValue(kPathA));
  ASSERT_NE(state.frame_readiness("c1"), nullptr);
  EXPECT_NEAR(state.frame_readiness("c1")->ready_ms(), 600.0, 1e-6);

  // A long name is cut at the left, as the title of the action row is.
  ArTopicsPanelState longer;
  longer.set_frames_enabled(true);
  std::string why;
  ASSERT_TRUE(
    longer.add(tab("c1", "/a_very_long_namespace/of_a_robot/with/a/deep/topic_name"), why));
  const std::string loading = text(at(whole(longer), "frames.f0.loading"));
  EXPECT_EQ(loading.compare(0, 8, "Loading "), 0);
  EXPECT_NE(loading.find("topic_name"), std::string::npos);
  EXPECT_LE(loading.size(), 8u + topics::kActionTitleChars + 4u);
}

TEST(ArTopicsPanelFrames, TwelveTabsGiveTwelvePathsThatDifferAndNoTabSharesAFrame)
{
  ArTopicsPanelState state;
  state.set_frames_enabled(true);
  std::string why;
  for (std::size_t i = 1; i <= topics::kMaxTopics; ++i) {
    ASSERT_TRUE(state.add(tab("c" + std::to_string(i)), why));
    ASSERT_TRUE(state.set_frame_source("c" + std::to_string(i), path_of(i), 0, 0.0));
  }
  const auto doc = whole(state);
  std::vector<std::string> srcs;
  for (std::size_t slot = 0; slot < topics::kFrameSlots; ++slot) {
    srcs.push_back(text(at(doc, topics::frame_path(slot, "src"))));
    EXPECT_EQ(state.frame_source(state.frame_content(slot)), srcs.back());
  }
  std::vector<std::string> sorted = srcs;
  std::sort(sorted.begin(), sorted.end());
  EXPECT_TRUE(std::adjacent_find(sorted.begin(), sorted.end()) == sorted.end());
  EXPECT_EQ(srcs[0], path_of(1));
  EXPECT_EQ(srcs[11], path_of(12));
  EXPECT_EQ(at(doc, "tabs.slot"), UiValue("11"));
}
