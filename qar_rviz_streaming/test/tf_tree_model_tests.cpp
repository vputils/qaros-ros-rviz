// Copyright 2026 QuaternAR
// SPDX-License-Identifier: MIT
//
// The model of the TF tree and its rows: recorded trees of the demo scenes, several roots, a
// changed parent, deep chains, the cap of 256 frames, the order of the two lists, the age tags.

#include <gtest/gtest.h>

#include <cstdio>
#include <set>
#include <string>
#include <vector>

#include "qar_rviz_streaming/tf_readout.hpp"
#include "qar_rviz_streaming/tf_tree_model.hpp"

namespace
{

using qar_rviz_streaming::TfFrameInfo;
using qar_rviz_streaming::TfList;
using qar_rviz_streaming::TfRow;
using qar_rviz_streaming::TfTransformRecord;
using qar_rviz_streaming::TfTreeModel;

TfTransformRecord link(
  const std::string & parent, const std::string & child, bool is_static = true,
  double received_s = 0.0)
{
  TfTransformRecord r;
  r.parent = parent;
  r.child = child;
  r.is_static = is_static;
  r.received_s = received_s;
  r.stamp_ns = is_static ? 0 : static_cast<std::int64_t>(received_s * 1e9);
  return r;
}

/// publish_test_tf.py: map -> base_link -> {lidar, camera_link}, all static.
TfTreeModel demo_tf()
{
  TfTreeModel m;
  m.apply(link("map", "base_link"));
  m.apply(link("base_link", "lidar"));
  m.apply(link("base_link", "camera_link"));
  return m;
}

std::vector<std::string> frames_of(const std::vector<TfRow> & rows)
{
  std::vector<std::string> out;
  for (const TfRow & row : rows) {
    out.push_back(row.frame);
  }
  return out;
}

}  // namespace

TEST(TfTreeModel, TheDemoSceneIsOneTreeWithTwoLeaves)
{
  const TfTreeModel m = demo_tf();
  EXPECT_EQ(m.frame_count(), 4u);
  EXPECT_EQ(m.roots(), std::vector<std::string>({"map"}));
  EXPECT_EQ(m.children("base_link"), (std::vector<std::string>{"camera_link", "lidar"}));
  EXPECT_EQ(m.root_of("lidar"), "map");
  EXPECT_EQ(m.ancestors("lidar"), (std::vector<std::string>{"base_link", "map"}));
  EXPECT_TRUE(m.ancestors("map").empty());
  EXPECT_EQ(m.depth_of("lidar"), 2);
  EXPECT_EQ(m.depth_of("map"), 0);
  EXPECT_EQ(m.depth_of("nothing"), -1);
  EXPECT_EQ(m.descendant_count("map"), 3u);
  EXPECT_TRUE(m.is_ancestor("map", "camera_link"));
  EXPECT_FALSE(m.is_ancestor("camera_link", "map"));
}

TEST(TfTreeModel, TheRobotSceneIsAChain)
{
  TfTreeModel m;
  m.apply(link("map", "base_link"));
  m.apply(link("base_link", "pole"));
  m.apply(link("pole", "head"));
  EXPECT_EQ(m.ancestors("head"), (std::vector<std::string>{"pole", "base_link", "map"}));
  EXPECT_EQ(m.descendant_count("base_link"), 2u);
  EXPECT_EQ(m.root_of("head"), "map");
}

TEST(TfTreeModel, AFrameKnownOnlyAsAParentIsARootWithoutATransform)
{
  const TfTreeModel m = demo_tf();
  const TfFrameInfo * map = m.find("map");
  ASSERT_NE(map, nullptr);
  EXPECT_EQ(map->count, 0u);
  EXPECT_TRUE(map->parent.empty());
  EXPECT_EQ(qar_rviz_streaming::tf_age_tag(*map, 100.0), "");
  const TfFrameInfo * lidar = m.find("lidar");
  ASSERT_NE(lidar, nullptr);
  EXPECT_EQ(lidar->count, 1u);
  EXPECT_EQ(lidar->parent, "base_link");
}

TEST(TfTreeModel, SeveralRootsAreListedOneAfterTheOther)
{
  TfTreeModel m;
  m.apply(link("odom", "base_footprint", false, 1.0));
  m.apply(link("map", "odom", false, 1.0));
  m.apply(link("world", "arm_base"));
  m.apply(link("arm_base", "tool0"));
  EXPECT_EQ(m.roots(), (std::vector<std::string>{"map", "world"}));
  const std::set<std::string> none;
  const auto rows = qar_rviz_streaming::tf_rows(m, TfList::Tree, none, 2.0);
  EXPECT_EQ(frames_of(rows), (std::vector<std::string>{
    "map", "odom", "base_footprint", "world", "arm_base", "tool0"}));
  EXPECT_NE(m.root_of("tool0"), m.root_of("base_footprint"));
}

TEST(TfTreeModel, ANewParentMovesTheFrameAndKeepsItsRecord)
{
  TfTreeModel m = demo_tf();
  m.apply(link("base_link", "lidar"));  // a refresh
  const std::uint64_t before = m.structure_version();
  EXPECT_EQ(m.find("lidar")->count, 2u);
  m.apply(link("map", "lidar"));
  EXPECT_GT(m.structure_version(), before);
  EXPECT_EQ(m.find("lidar")->parent, "map");
  EXPECT_EQ(m.find("lidar")->count, 3u);
  EXPECT_EQ(m.children("base_link"), (std::vector<std::string>{"camera_link"}));
  EXPECT_EQ(m.children("map"), (std::vector<std::string>{"base_link", "lidar"}));
}

TEST(TfTreeModel, ARefreshedTransformKeepsTheStructureVersion)
{
  TfTreeModel m;
  m.apply(link("map", "base_link", false, 1.0));
  const std::uint64_t v = m.structure_version();
  EXPECT_GT(v, 0u);
  m.apply(link("map", "base_link", false, 2.0));
  EXPECT_EQ(m.structure_version(), v);
  EXPECT_DOUBLE_EQ(m.find("base_link")->last_received_s, 2.0);
}

TEST(TfTreeModel, ALoopAnEmptyNameAndAParentOfItselfAreRefused)
{
  TfTreeModel m = demo_tf();
  const std::uint64_t v = m.structure_version();
  EXPECT_FALSE(m.apply(link("lidar", "map")));  // map would stand below lidar
  EXPECT_FALSE(m.apply(link("lidar", "lidar")));
  EXPECT_FALSE(m.apply(link("", "x")));
  EXPECT_FALSE(m.apply(link("x", "")));
  EXPECT_EQ(m.structure_version(), v);
  EXPECT_EQ(m.frame_count(), 4u);
}

TEST(TfTreeModel, ALeadingSlashIsDropped)
{
  TfTreeModel m;
  m.apply(link("/map", "/base_link"));
  EXPECT_TRUE(m.contains("map"));
  EXPECT_TRUE(m.contains("/base_link"));
  EXPECT_EQ(m.find("/base_link")->name, "base_link");
  EXPECT_EQ(m.frame_count(), 2u);
}

TEST(TfRows, TheTreeOpensToDepthTwoAndShowsTheFramesBelowAsACount)
{
  TfTreeModel m;
  m.apply(link("a", "b"));
  m.apply(link("b", "c"));
  m.apply(link("c", "d"));
  m.apply(link("c", "e"));
  const std::set<std::string> none;
  const auto rows = qar_rviz_streaming::tf_rows(m, TfList::Tree, none, 0.0);
  ASSERT_EQ(rows.size(), 3u);
  EXPECT_EQ(rows[0].frame, "a");
  EXPECT_TRUE(rows[0].expanded);
  EXPECT_EQ(rows[0].below, 4u);
  EXPECT_EQ(rows[1].frame, "b");
  EXPECT_TRUE(rows[1].expanded);
  EXPECT_EQ(rows[2].frame, "c");
  EXPECT_TRUE(rows[2].has_children);
  EXPECT_FALSE(rows[2].expanded);
  EXPECT_EQ(rows[2].below, 2u);
  EXPECT_EQ(rows[2].depth, 2);
  EXPECT_EQ(rows[2].indent, 2);
}

TEST(TfRows, AToggleTurnsTheOpeningStateRoundForThatFrame)
{
  TfTreeModel m;
  m.apply(link("a", "b"));
  m.apply(link("b", "c"));
  m.apply(link("c", "d"));
  EXPECT_EQ(
    frames_of(qar_rviz_streaming::tf_rows(m, TfList::Tree, {"b"}, 0.0)),
    (std::vector<std::string>{"a", "b"}));
  EXPECT_EQ(
    frames_of(qar_rviz_streaming::tf_rows(m, TfList::Tree, {"c"}, 0.0)),
    (std::vector<std::string>{"a", "b", "c", "d"}));
  EXPECT_EQ(
    frames_of(qar_rviz_streaming::tf_rows(m, TfList::Tree, {"a"}, 0.0)),
    (std::vector<std::string>{"a"}));
  EXPECT_TRUE(qar_rviz_streaming::tf_is_expanded(m, "c", {"c"}));
  EXPECT_FALSE(qar_rviz_streaming::tf_is_expanded(m, "d", {"d"}));  // a leaf is never expanded
}

TEST(TfRows, ADeepFrameKeepsIndentSixAndItsDepth)
{
  TfTreeModel m;
  std::string parent = "f0";
  std::set<std::string> toggled;
  for (int i = 1; i <= 9; ++i) {
    const std::string child = "f" + std::to_string(i);
    m.apply(link(parent, child));
    parent = child;
  }
  for (int i = 2; i <= 8; ++i) {
    toggled.insert("f" + std::to_string(i));  // closed by default below depth 2: open them
  }
  const auto rows = qar_rviz_streaming::tf_rows(m, TfList::Tree, toggled, 0.0);
  ASSERT_EQ(rows.size(), 10u);
  EXPECT_EQ(rows[6].depth, 6);
  EXPECT_EQ(rows[6].indent, 6);
  EXPECT_EQ(rows[8].depth, 8);
  EXPECT_EQ(rows[8].indent, 6);
  EXPECT_EQ(rows[9].depth, 9);
  EXPECT_EQ(rows[9].indent, 6);
  EXPECT_EQ(rows[0].indent, 0);
}

TEST(TfRows, TheAzListIsAlphabeticalIgnoringCaseWithNoExpanders)
{
  TfTreeModel m;
  m.apply(link("map", "Zed"));
  m.apply(link("map", "alpha"));
  m.apply(link("map", "Beta"));
  m.apply(link("map", "alpha_2"));
  const std::set<std::string> none;
  const auto rows = qar_rviz_streaming::tf_rows(m, TfList::AZ, none, 0.0);
  EXPECT_EQ(frames_of(rows), (std::vector<std::string>{"alpha", "alpha_2", "Beta", "map", "Zed"}));
  for (const TfRow & row : rows) {
    EXPECT_FALSE(row.has_children);
    EXPECT_EQ(row.indent, 0);
  }
}

TEST(TfTreeModel, ThreeHundredFramesAreCutToTheFirstLevelsAndKeepEveryParent)
{
  TfTreeModel m;
  // map -> {l00 .. l09}; each lNN -> {cNN_00 .. cNN_28}: 1 + 10 + 290 = 301 frames.
  for (int i = 0; i < 10; ++i) {
    char level[16];
    std::snprintf(level, sizeof(level), "l%02d", i);
    m.apply(link("map", level));
    for (int j = 0; j < 29; ++j) {
      char leaf[24];
      std::snprintf(leaf, sizeof(leaf), "c%02d_%02d", i, j);
      m.apply(link(level, leaf));
    }
  }
  ASSERT_EQ(m.frame_count(), 301u);
  const TfTreeModel cut = m.limited(qar_rviz_streaming::kTfMaxFrames);
  EXPECT_EQ(cut.frame_count(), 256u);
  EXPECT_EQ(cut.structure_version(), m.structure_version());
  EXPECT_EQ(cut.roots(), std::vector<std::string>({"map"}));
  for (const std::string & name : cut.names()) {
    const TfFrameInfo * info = cut.find(name);
    ASSERT_NE(info, nullptr);
    if (!info->parent.empty()) {
      EXPECT_TRUE(cut.contains(info->parent)) << name;
    }
  }
  EXPECT_EQ(qar_rviz_streaming::tf_text_showing(256, 301), "Showing 256 of 301 frames");
  EXPECT_EQ(m.limited(1000).frame_count(), 301u);
}

TEST(TfTags, TheTagIsStaticAnAgeOrStale)
{
  TfTreeModel m;
  m.apply(link("map", "fixed", true, 0.0));
  m.apply(link("map", "moving", false, 10.0));
  const TfFrameInfo & fixed = *m.find("fixed");
  const TfFrameInfo & moving = *m.find("moving");
  EXPECT_EQ(qar_rviz_streaming::tf_age_tag(fixed, 500.0), "static");
  EXPECT_FALSE(qar_rviz_streaming::tf_is_stale(fixed, 500.0));
  EXPECT_EQ(qar_rviz_streaming::tf_age_tag(moving, 10.5), "");
  EXPECT_EQ(qar_rviz_streaming::tf_age_tag(moving, 11.0), "");       // 1.0 s is not above 1 s
  EXPECT_EQ(qar_rviz_streaming::tf_age_tag(moving, 11.4), "1.4 s");
  EXPECT_EQ(qar_rviz_streaming::tf_age_tag(moving, 13.0), "3.0 s");  // 3.0 s is not stale
  EXPECT_FALSE(qar_rviz_streaming::tf_is_stale(moving, 13.0));
  EXPECT_EQ(qar_rviz_streaming::tf_age_tag(moving, 22.7), "stale 12 s");
  EXPECT_TRUE(qar_rviz_streaming::tf_is_stale(moving, 22.7));
}

TEST(TfTags, AFrameBecomesFreshAgainWithTheNextTransform)
{
  TfTreeModel m;
  m.apply(link("map", "moving", false, 10.0));
  EXPECT_TRUE(qar_rviz_streaming::tf_is_stale(*m.find("moving"), 30.0));
  m.apply(link("map", "moving", false, 29.9));
  EXPECT_FALSE(qar_rviz_streaming::tf_is_stale(*m.find("moving"), 30.0));
  EXPECT_EQ(qar_rviz_streaming::tf_age_tag(*m.find("moving"), 30.0), "");
}

TEST(TfTags, AFrameThatWasDynamicOnceIsNeverStaticAgain)
{
  TfTreeModel m;
  m.apply(link("map", "f", true, 0.0));
  EXPECT_TRUE(m.find("f")->is_static);
  m.apply(link("map", "f", false, 5.0));
  EXPECT_FALSE(m.find("f")->is_static);
  EXPECT_TRUE(m.find("f")->ever_dynamic);
  m.apply(link("map", "f", true, 6.0));
  EXPECT_FALSE(m.find("f")->is_static);
}

TEST(TfRows, TheRowsCarryTheTagAndTheStaleFlagOfTheirFrame)
{
  TfTreeModel m;
  m.apply(link("map", "fixed", true, 0.0));
  m.apply(link("map", "moving", false, 0.0));
  const std::set<std::string> none;
  const auto rows = qar_rviz_streaming::tf_rows(m, TfList::Tree, none, 20.0);
  ASSERT_EQ(rows.size(), 3u);
  EXPECT_EQ(rows[0].tag, "");
  EXPECT_EQ(rows[1].frame, "fixed");
  EXPECT_EQ(rows[1].tag, "static");
  EXPECT_FALSE(rows[1].stale);
  EXPECT_EQ(rows[2].frame, "moving");
  EXPECT_EQ(rows[2].tag, "stale 20 s");
  EXPECT_TRUE(rows[2].stale);
}
