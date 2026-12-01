// Copyright 2026 QuaternAR
// SPDX-License-Identifier: MIT
//
// The TF section of the Topics panel: the widgets against their document, the commands (mode,
// list, expand, select A then B, a third tap replaces B, a tap on A clears it, swap, clear, show
// A, the parent button, the rotation form), the paging, the throttle of the structure, the
// router and the height of the section.

#include <gtest/gtest.h>

#include <algorithm>
#include <cstdio>
#include <iostream>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "qar_ui_model/ar_theme.hpp"
#include "qar_ui_model/page_metrics.hpp"
#include "qar_ui_model/type_description.hpp"
#include "qar_ui_model/ui_model.hpp"

#include "qar_rviz_streaming/ar_control_panel_model.hpp"
#include "qar_rviz_streaming/ar_tf_page.hpp"

namespace
{

using qar_rviz_streaming::ArTfViewState;
using qar_rviz_streaming::TfCommand;
using qar_rviz_streaming::TfCommandKind;
using qar_rviz_streaming::TfList;
using qar_rviz_streaming::TfLookupResult;
using qar_rviz_streaming::TfMode;
using qar_rviz_streaming::TfRotation;
using qar_rviz_streaming::TfSnapshot;
using qar_rviz_streaming::TfTransformRecord;
using qar_rviz_streaming::TfTreeModel;
using qar_ui_model::UiValue;
using qar_ui_model::Widget;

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

TfSnapshot snapshot_of(const TfTreeModel & model, double now_s = 0.0)
{
  TfSnapshot s;
  s.model = model;
  s.total_frames = model.frame_count();
  s.now_s = now_s;
  return s;
}

/// map -> base_link -> {lidar, camera_link}, static.
TfTreeModel demo_tf()
{
  TfTreeModel m;
  m.apply(link("map", "base_link"));
  m.apply(link("base_link", "lidar"));
  m.apply(link("base_link", "camera_link"));
  return m;
}

/// A lookup that answers every call with the same pose and writes the calls down.
struct FakeLookup
{
  std::vector<std::pair<std::string, std::string>> calls;
  qar_rviz_streaming::TfPose pose;
  bool ok = true;

  qar_rviz_streaming::TfLookupFn fn()
  {
    return [this](const std::string & target, const std::string & source) {
             calls.emplace_back(target, source);
             TfLookupResult r;
             r.ok = ok;
             r.reason = ok ? std::string() : "no data";
             r.pose = pose;
             r.is_static = true;
             return r;
           };
  }
};

const UiValue * at(const ArTfViewState & state, const std::string & path)
{
  qar_ui_model::FieldPath p;
  std::string error;
  if (!qar_ui_model::FieldPath::parse(path, p, error)) {
    return nullptr;
  }
  return qar_ui_model::get_path(state.full_document(), p);
}

std::string text(const ArTfViewState & state, const std::string & path)
{
  const UiValue * v = at(state, path);
  return v != nullptr && v->is_string() ? v->as_string() : std::string("<missing>");
}

bool flag(const ArTfViewState & state, const std::string & path)
{
  const UiValue * v = at(state, path);
  return v != nullptr && v->is_bool() && v->as_bool();
}

const Widget * find_widget(const Widget & root, const std::string & id)
{
  if (root.id == id) {
    return &root;
  }
  for (const Widget & child : root.children) {
    if (const Widget * found = find_widget(child, id)) {
      return found;
    }
  }
  return nullptr;
}

TfCommand cmd(TfCommandKind kind)
{
  TfCommand c;
  c.kind = kind;
  return c;
}

TfCommand select_slot(std::size_t slot)
{
  TfCommand c = cmd(TfCommandKind::Select);
  c.slot = slot;
  return c;
}

TfCommand expand_slot(std::size_t slot)
{
  TfCommand c = cmd(TfCommandKind::Expand);
  c.slot = slot;
  return c;
}

TfCommand set_mode(TfMode mode)
{
  TfCommand c = cmd(TfCommandKind::SetMode);
  c.mode = mode;
  return c;
}

TfCommand set_list(TfList list)
{
  TfCommand c = cmd(TfCommandKind::SetList);
  c.list = list;
  return c;
}

TfCommand page(int step)
{
  TfCommand c = cmd(TfCommandKind::PageStep);
  c.step = step;
  return c;
}

/// The rows of the demo tree at depth two: map, base_link, camera_link, lidar.
ArTfViewState demo_state(FakeLookup & lookup, double now_s = 10.0)
{
  ArTfViewState state;
  state.document(snapshot_of(demo_tf(), now_s), lookup.fn(), now_s);
  return state;
}

/// A chain-free fan of @p count frames below "map": f01 .. f<count>.
TfTreeModel fan(int count)
{
  TfTreeModel m;
  for (int i = 1; i <= count; ++i) {
    char name[16];
    std::snprintf(name, sizeof(name), "f%02d", i);
    m.apply(link("map", name));
  }
  return m;
}

}  // namespace

TEST(ArTfPage, TheSectionValidatesAndEveryBindingHasAPathInTheDocument)
{
  qar_ui_model::UiModel model;
  model.root = qar_ui_model::widgets::panel("tf_test", "TF");
  model.root.add(qar_rviz_streaming::make_tf_section());
  model.initial_data = qar_rviz_streaming::make_tf_initial_document();
  const auto problems = qar_ui_model::validate(model);
  for (const auto & p : problems) {
    ADD_FAILURE() << p.widget_id << ": " << p.message;
  }
  EXPECT_TRUE(problems.empty());

  // Every path a widget reads exists in the document after the first update, with and without
  // frames and in both modes.
  FakeLookup lookup;
  ArTfViewState state = demo_state(lookup);
  state.apply(select_slot(3), 20.0);
  state.document(snapshot_of(demo_tf(), 20.0), lookup.fn(), 20.0);
  std::set<std::string> paths;
  qar_ui_model::walk_widgets(
    model.root, [&paths](const Widget & w, const Widget *, std::size_t) {
      for (const std::string * p : {&w.binding, &w.label_binding, &w.visible_binding,
          &w.detail_binding, &w.active_binding, &w.indent_binding, &w.enabled_binding})
      {
        if (!p->empty()) {
          paths.insert(*p);
        }
      }
      return qar_ui_model::WalkControl::Continue;
    });
  EXPECT_GT(paths.size(), 60u);
  for (const std::string & path : paths) {
    EXPECT_NE(at(state, path), nullptr) << path;
  }
  EXPECT_TRUE(qar_ui_model::is_valid(problems));
}

TEST(ArTfPage, WithoutFramesThePageSaysNoTfDataAndShowsNoRow)
{
  ArTfViewState state;
  const auto patch = state.document(TfSnapshot{}, {}, 0.0);
  EXPECT_FALSE(patch.empty());
  EXPECT_TRUE(flag(state, "tf.empty_show"));
  for (std::size_t slot = 0; slot < 5; ++slot) {
    EXPECT_FALSE(flag(state, "tf.r" + std::to_string(slot) + ".show"));
  }
  EXPECT_EQ(text(state, "tf.page_text"), "");
  EXPECT_FALSE(flag(state, "tf.up_on"));
  EXPECT_FALSE(flag(state, "tf.down_on"));
  EXPECT_EQ(text(state, "tf.ro.head"), "Select a frame");
  EXPECT_EQ(text(state, "tf.mode"), "one");
  EXPECT_EQ(text(state, "tf.list"), "tree");
  EXPECT_EQ(text(state, "tf.rot"), "rpy");
  // The same state again publishes nothing.
  EXPECT_TRUE(state.document(TfSnapshot{}, {}, 0.1).empty());
  EXPECT_FALSE(state.resync_patch().empty());
}

TEST(ArTfPage, TheDemoSceneFillsFourRows)
{
  FakeLookup lookup;
  const ArTfViewState state = demo_state(lookup);
  EXPECT_FALSE(flag(state, "tf.empty_show"));
  EXPECT_EQ(text(state, "tf.r0.title"), "map");
  EXPECT_EQ(text(state, "tf.r1.title"), "base_link");
  EXPECT_EQ(text(state, "tf.r2.title"), "camera_link");
  EXPECT_EQ(text(state, "tf.r3.title"), "lidar");
  EXPECT_FALSE(flag(state, "tf.r4.show"));
  EXPECT_EQ(text(state, "tf.r0.tag"), "");          // a root with no transform of its own
  EXPECT_EQ(text(state, "tf.r1.tag"), "static");
  EXPECT_EQ(text(state, "tf.r0.exp"), "v");
  EXPECT_EQ(text(state, "tf.r2.exp"), "");
  EXPECT_TRUE(flag(state, "tf.r1.has_children"));
  EXPECT_FALSE(flag(state, "tf.r3.has_children"));
  EXPECT_EQ(at(state, "tf.r3.indent")->as_int(), 2);
  EXPECT_EQ(text(state, "tf.page_text"), "1-4 of 4");
  EXPECT_FALSE(flag(state, "tf.down_on"));
  EXPECT_FALSE(at(state, "tf.r3.mark")->as_bool(true));
}

TEST(ArTfPage, ATapSelectsAThenClearsItAndTheReadoutFollows)
{
  FakeLookup lookup;
  lookup.pose.tz = 1.0;
  ArTfViewState state = demo_state(lookup);
  EXPECT_TRUE(state.apply(select_slot(3), 11.0).ok);  // lidar
  state.document(snapshot_of(demo_tf(), 11.0), lookup.fn(), 11.0);
  EXPECT_EQ(state.frame_a(), "lidar");
  EXPECT_EQ(text(state, "tf.r3.mark"), "a");
  EXPECT_EQ(text(state, "tf.r3.title"), "A  lidar");
  EXPECT_EQ(text(state, "tf.ro.head"), "A  lidar");
  EXPECT_EQ(text(state, "tf.ro.tag"), "static");
  EXPECT_TRUE(flag(state, "tf.ro.parent_show"));
  EXPECT_EQ(text(state, "tf.ro.parent_label"), "To parent (base_link)");
  EXPECT_TRUE(flag(state, "tf.ro.parent_pose_show"));
  EXPECT_EQ(text(state, "tf.ro.parent_t"), "x 0.000  y 0.000  z 1.000 m");
  EXPECT_EQ(text(state, "tf.ro.parent_r"), "R 0.0  P 0.0  Y 0.0 deg");
  EXPECT_TRUE(flag(state, "tf.ro.root_show"));
  EXPECT_EQ(text(state, "tf.ro.root_label"), "To root (map)");
  EXPECT_EQ(text(state, "tf.ro.root_t"), "x 0.000  y 0.000  z 1.000 m");
  EXPECT_EQ(text(state, "tf.ro.root_r"), "R 0.0  P 0.0  Y 0.0 deg");
  EXPECT_FALSE(flag(state, "tf.ro.l1_show"));
  // The two lookups are tf2_echo <parent> <frame> and tf2_echo <root> <frame>.
  ASSERT_GE(lookup.calls.size(), 2u);
  const auto last_two = std::vector<std::pair<std::string, std::string>>(
    lookup.calls.end() - 2, lookup.calls.end());
  EXPECT_EQ(last_two[0], std::make_pair(std::string("base_link"), std::string("lidar")));
  EXPECT_EQ(last_two[1], std::make_pair(std::string("map"), std::string("lidar")));

  EXPECT_TRUE(state.apply(select_slot(3), 12.0).ok);  // the same row again clears it
  state.document(snapshot_of(demo_tf(), 12.0), lookup.fn(), 12.0);
  EXPECT_TRUE(state.frame_a().empty());
  EXPECT_EQ(text(state, "tf.ro.head"), "Select a frame");
  EXPECT_FALSE(flag(state, "tf.ro.parent_show"));
}

TEST(ArTfPage, ARootReadsNoneAsParentAndZerosAsRoot)
{
  FakeLookup lookup;
  lookup.pose.tz = 7.0;  // must not be asked for
  ArTfViewState state = demo_state(lookup);
  state.apply(select_slot(0), 11.0);  // map
  lookup.calls.clear();
  state.document(snapshot_of(demo_tf(), 11.0), lookup.fn(), 11.0);
  EXPECT_FALSE(flag(state, "tf.ro.parent_show"));
  EXPECT_TRUE(flag(state, "tf.ro.l1_show"));
  EXPECT_EQ(text(state, "tf.ro.l1_label"), "To parent");
  EXPECT_EQ(text(state, "tf.ro.l1"), "none (this is a root)");
  EXPECT_EQ(text(state, "tf.ro.root_label"), "To root (map)");
  EXPECT_EQ(text(state, "tf.ro.root_t"), "x 0.000  y 0.000  z 0.000 m");
  EXPECT_EQ(text(state, "tf.ro.root_r"), "R 0.0  P 0.0  Y 0.0 deg");
  EXPECT_TRUE(lookup.calls.empty());
}

TEST(ArTfPage, TheParentButtonSelectsTheParentAndStopsAtTheRoot)
{
  FakeLookup lookup;
  ArTfViewState state = demo_state(lookup);
  state.apply(select_slot(3), 11.0);  // lidar
  state.document(snapshot_of(demo_tf(), 11.0), lookup.fn(), 11.0);
  EXPECT_TRUE(state.apply(cmd(TfCommandKind::Parent), 12.0).ok);
  EXPECT_EQ(state.frame_a(), "base_link");
  EXPECT_TRUE(state.apply(cmd(TfCommandKind::Parent), 12.0).ok);
  EXPECT_EQ(state.frame_a(), "map");
  const auto result = state.apply(cmd(TfCommandKind::Parent), 12.0);
  EXPECT_FALSE(result.ok);
  EXPECT_EQ(result.refusal, "none (this is a root)");
  EXPECT_EQ(state.frame_a(), "map");
}

TEST(ArTfPage, TwoFramesAThirdTapReplacesBAndATapOnAClearsIt)
{
  FakeLookup lookup;
  lookup.pose.tx = 1.0;
  lookup.pose.tz = 0.5;
  ArTfViewState state = demo_state(lookup);
  state.apply(set_mode(TfMode::Two), 11.0);
  state.apply(select_slot(1), 11.0);  // base_link = A
  state.apply(select_slot(2), 11.0);  // camera_link = B
  lookup.calls.clear();
  state.document(snapshot_of(demo_tf(), 11.0), lookup.fn(), 11.0);
  EXPECT_EQ(state.frame_a(), "base_link");
  EXPECT_EQ(state.frame_b(), "camera_link");
  EXPECT_EQ(text(state, "tf.r1.mark"), "a");
  EXPECT_EQ(text(state, "tf.r2.mark"), "b");
  EXPECT_EQ(text(state, "tf.r2.title"), "B  camera_link");
  EXPECT_TRUE(flag(state, "tf.two"));
  EXPECT_FALSE(flag(state, "tf.one"));
  EXPECT_EQ(text(state, "tf.ro.head"), "A  base_link  ->  B  camera_link");
  EXPECT_EQ(text(state, "tf.ro.rel_label"), "B seen from A");
  EXPECT_EQ(text(state, "tf.ro.rel_t"), "x 1.000  y 0.000  z 0.500 m");
  EXPECT_EQ(text(state, "tf.ro.rel_r"), "R 0.0  P 0.0  Y 0.0 deg");
  EXPECT_TRUE(flag(state, "tf.ro.dist_show"));
  EXPECT_EQ(text(state, "tf.ro.dist"), "1.118 m");
  EXPECT_EQ(text(state, "tf.ro.dist_time"), "static");
  EXPECT_FALSE(flag(state, "tf.ro.root_show"));
  ASSERT_EQ(lookup.calls.size(), 1u);
  EXPECT_EQ(lookup.calls[0], std::make_pair(std::string("base_link"), std::string("camera_link")));

  state.apply(select_slot(3), 12.0);  // lidar: replaces B
  EXPECT_EQ(state.frame_a(), "base_link");
  EXPECT_EQ(state.frame_b(), "lidar");
  state.apply(select_slot(1), 12.0);  // a tap on A clears A; B stays
  EXPECT_TRUE(state.frame_a().empty());
  EXPECT_EQ(state.frame_b(), "lidar");
  state.apply(select_slot(0), 12.0);  // the next tap fills A
  EXPECT_EQ(state.frame_a(), "map");
  EXPECT_EQ(state.frame_b(), "lidar");
  state.apply(select_slot(3), 12.0);  // a tap on B clears B
  EXPECT_TRUE(state.frame_b().empty());
}

TEST(ArTfPage, SwapExchangesTheFramesClearEmptiesBothAndOneFrameDropsB)
{
  FakeLookup lookup;
  ArTfViewState state = demo_state(lookup);
  state.apply(set_mode(TfMode::Two), 11.0);
  state.apply(select_slot(1), 11.0);
  state.apply(select_slot(2), 11.0);
  EXPECT_TRUE(state.apply(cmd(TfCommandKind::Swap), 12.0).ok);
  EXPECT_EQ(state.frame_a(), "camera_link");
  EXPECT_EQ(state.frame_b(), "base_link");
  state.document(snapshot_of(demo_tf(), 12.0), lookup.fn(), 12.0);
  EXPECT_EQ(text(state, "tf.ro.head"), "A  camera_link  ->  B  base_link");
  lookup.calls.clear();
  state.document(snapshot_of(demo_tf(), 12.2), lookup.fn(), 12.2);
  ASSERT_EQ(lookup.calls.size(), 1u);
  EXPECT_EQ(lookup.calls[0], std::make_pair(std::string("camera_link"), std::string("base_link")));

  EXPECT_TRUE(state.apply(set_mode(TfMode::One), 13.0).ok);  // keeps A, drops B
  EXPECT_EQ(state.frame_a(), "camera_link");
  EXPECT_TRUE(state.frame_b().empty());
  EXPECT_FALSE(state.apply(cmd(TfCommandKind::Swap), 13.0).ok);
  state.apply(set_mode(TfMode::Two), 13.0);
  state.apply(select_slot(3), 13.0);
  EXPECT_TRUE(state.apply(cmd(TfCommandKind::Clear), 14.0).ok);
  EXPECT_TRUE(state.frame_a().empty());
  EXPECT_TRUE(state.frame_b().empty());
}

TEST(ArTfPage, TwoFramesTellWhatIsMissingAndWhenTheTreesAreApart)
{
  TfTreeModel m = demo_tf();
  m.apply(link("world", "arm_base"));
  FakeLookup lookup;
  ArTfViewState state;
  state.document(snapshot_of(m, 10.0), lookup.fn(), 10.0);
  state.apply(set_mode(TfMode::Two), 11.0);
  state.document(snapshot_of(m, 11.0), lookup.fn(), 11.0);
  EXPECT_EQ(text(state, "tf.ro.head"), "Select a frame");
  state.restore(TfMode::Two, TfList::Tree, TfRotation::Rpy, "lidar", "");
  state.document(snapshot_of(m, 12.0), lookup.fn(), 12.0);
  EXPECT_EQ(text(state, "tf.ro.head"), "A  lidar");
  EXPECT_EQ(text(state, "tf.ro.rel_label"), "Select the second frame");
  state.restore(TfMode::Two, TfList::Tree, TfRotation::Rpy, "lidar", "arm_base");
  lookup.calls.clear();
  state.document(snapshot_of(m, 13.0), lookup.fn(), 13.0);
  EXPECT_EQ(
    text(state, "tf.ro.rel_label"), "No transform: lidar and arm_base are not connected");
  EXPECT_TRUE(lookup.calls.empty());
  EXPECT_FALSE(flag(state, "tf.ro.dist_show"));
  // A failed lookup inside one tree shows its reason.
  state.restore(TfMode::Two, TfList::Tree, TfRotation::Rpy, "lidar", "camera_link");
  lookup.ok = false;
  state.document(snapshot_of(m, 14.0), lookup.fn(), 14.0);
  EXPECT_FALSE(flag(state, "tf.ro.rel_pose_show"));
  EXPECT_TRUE(flag(state, "tf.ro.rel_msg_show"));
  EXPECT_EQ(text(state, "tf.ro.rel_msg"), "no transform: no data");
}

TEST(ArTfPage, TheRotationFormAppliesToEveryLine)
{
  FakeLookup lookup;
  lookup.pose.qz = 2.0;
  lookup.pose.qw = 2.0;
  ArTfViewState state = demo_state(lookup);
  state.apply(select_slot(3), 11.0);
  state.document(snapshot_of(demo_tf(), 11.0), lookup.fn(), 11.0);
  EXPECT_EQ(text(state, "tf.ro.root_t"), "x 0.000  y 0.000  z 0.000 m");
  EXPECT_EQ(text(state, "tf.ro.root_r"), "R 0.0  P 0.0  Y 90.0 deg");
  TfCommand rot = cmd(TfCommandKind::SetRotation);
  rot.rotation = TfRotation::Quaternion;
  state.apply(rot, 12.0);
  state.document(snapshot_of(demo_tf(), 12.0), lookup.fn(), 12.0);
  EXPECT_EQ(text(state, "tf.rot"), "quat");
  // The translation keeps its row; only the rotation row changes its form.
  EXPECT_EQ(text(state, "tf.ro.root_t"), "x 0.000  y 0.000  z 0.000 m");
  EXPECT_EQ(text(state, "tf.ro.root_r"), "x 0.0000  y 0.0000  z 0.7071  w 0.7071");
  EXPECT_EQ(text(state, "tf.ro.parent_t"), "x 0.000  y 0.000  z 0.000 m");
  EXPECT_EQ(text(state, "tf.ro.parent_r"), "x 0.0000  y 0.0000  z 0.7071  w 0.7071");
}

TEST(ArTfPage, EveryTransformIsTwoLabelledRowsAndNeverOneLineOfNumbers)
{
  FakeLookup lookup;
  lookup.pose.tx = 1.0;
  lookup.pose.tz = 0.5;
  ArTfViewState state = demo_state(lookup);
  state.apply(select_slot(3), 11.0);
  state.document(snapshot_of(demo_tf(), 11.0), lookup.fn(), 11.0);
  for (const char * block : {"parent", "root"}) {
    const std::string base = std::string("tf.ro.") + block;
    EXPECT_TRUE(flag(state, base + "_pose_show")) << block;
    // The captions are widgets of their own: the text of a row holds numbers only.
    EXPECT_EQ(text(state, base + "_t"), "x 1.000  y 0.000  z 0.500 m") << block;
    EXPECT_EQ(text(state, base + "_r"), "R 0.0  P 0.0  Y 0.0 deg") << block;
    EXPECT_FALSE(flag(state, base + "_msg_show")) << block;
  }
  const Widget section = qar_rviz_streaming::make_tf_section();
  for (const char * row : {"tf_ro_parent_t", "tf_ro_parent_r", "tf_ro_root_t", "tf_ro_root_r",
      "tf_ro_rel_t", "tf_ro_rel_r"})
  {
    const Widget * found = find_widget(section, row);
    ASSERT_NE(found, nullptr) << row;
    ASSERT_EQ(found->children.size(), 2u) << row;
    const std::string caption = found->children[0].label;
    EXPECT_TRUE(caption == "Translation" || caption == "Rotation") << row << ": " << caption;
  }
}

TEST(ArTfPage, ExpandingCollapsingAndShowingAPageToTheSelectedFrame)
{
  // map -> a -> b -> c -> d: the tree opens at depth 2, so d stays hidden below c.
  TfTreeModel m;
  m.apply(link("map", "a"));
  m.apply(link("a", "b"));
  m.apply(link("b", "c"));
  m.apply(link("c", "d"));
  FakeLookup lookup;
  ArTfViewState state;
  state.document(snapshot_of(m, 10.0), lookup.fn(), 10.0);
  EXPECT_EQ(text(state, "tf.page_text"), "1-3 of 3");
  EXPECT_EQ(text(state, "tf.r2.title"), "b (2)");
  EXPECT_EQ(text(state, "tf.r2.exp"), ">");
  EXPECT_TRUE(state.apply(expand_slot(2), 11.0).ok);
  state.document(snapshot_of(m, 11.0), lookup.fn(), 11.0);
  EXPECT_EQ(text(state, "tf.page_text"), "1-4 of 4");
  EXPECT_EQ(text(state, "tf.r2.title"), "b");
  EXPECT_EQ(text(state, "tf.r2.exp"), "v");
  EXPECT_EQ(text(state, "tf.r3.title"), "c (1)");
  // Collapse all closes every frame, the ones that open expanded as well: only the root stays.
  EXPECT_TRUE(state.apply(cmd(TfCommandKind::Collapse), 12.0).ok);
  state.document(snapshot_of(m, 12.0), lookup.fn(), 12.0);
  EXPECT_EQ(text(state, "tf.page_text"), "1-1 of 1");
  EXPECT_EQ(text(state, "tf.r0.title"), "map (4)");
  EXPECT_EQ(text(state, "tf.r0.exp"), ">");
  EXPECT_FALSE(flag(state, "tf.r1.show"));
  // The root opens on its own: its child shows, still closed.
  EXPECT_TRUE(state.apply(expand_slot(0), 13.0).ok);
  state.document(snapshot_of(m, 13.0), lookup.fn(), 13.0);
  EXPECT_EQ(text(state, "tf.page_text"), "1-2 of 2");
  EXPECT_EQ(text(state, "tf.r1.title"), "a (3)");
  EXPECT_EQ(text(state, "tf.r1.exp"), ">");
  // Select d out of sight by name, then Show A opens its ancestors.
  state.restore(TfMode::One, TfList::Tree, TfRotation::Rpy, "d", "");
  state.document(snapshot_of(m, 14.0), lookup.fn(), 14.0);
  EXPECT_TRUE(state.apply(cmd(TfCommandKind::ShowA), 15.0).ok);
  state.document(snapshot_of(m, 15.0), lookup.fn(), 15.0);
  EXPECT_EQ(text(state, "tf.page_text"), "1-5 of 5");
  EXPECT_EQ(text(state, "tf.r4.title"), "A  d");
  EXPECT_EQ(text(state, "tf.r4.mark"), "a");
  EXPECT_FALSE(state.apply(expand_slot(4), 16.0).ok);  // d has no children
}

TEST(ArTfPage, CollapseAllClosesEveryExpandedFrameOfEveryTreeAndTheRowsFollow)
{
  // Two trees: map -> base_link -> {lidar, camera_link -> lens}, odom -> wheel.
  TfTreeModel m = demo_tf();
  m.apply(link("camera_link", "lens"));
  m.apply(link("odom", "wheel"));
  FakeLookup lookup;
  ArTfViewState state;
  state.document(snapshot_of(m, 10.0), lookup.fn(), 10.0);
  // The tree opens to depth 2: map, base_link, camera_link (1), lidar, odom, wheel.
  EXPECT_EQ(text(state, "tf.page_text"), "1-5 of 6");
  EXPECT_EQ(text(state, "tf.r0.exp"), "v");
  EXPECT_EQ(text(state, "tf.r1.exp"), "v");
  // camera_link (slot 2) is opened as well: lens shows.
  EXPECT_TRUE(state.apply(expand_slot(2), 11.0).ok);
  state.document(snapshot_of(m, 11.0), lookup.fn(), 11.0);
  EXPECT_EQ(text(state, "tf.page_text"), "1-5 of 7");
  EXPECT_EQ(text(state, "tf.r2.exp"), "v");
  // Collapse all: both roots closed, nothing else listed.
  EXPECT_TRUE(state.apply(cmd(TfCommandKind::Collapse), 12.0).ok);
  state.document(snapshot_of(m, 12.0), lookup.fn(), 12.0);
  EXPECT_EQ(text(state, "tf.page_text"), "1-2 of 2");
  EXPECT_EQ(text(state, "tf.r0.title"), "map (4)");
  EXPECT_EQ(text(state, "tf.r0.exp"), ">");
  EXPECT_EQ(text(state, "tf.r1.title"), "odom (1)");
  EXPECT_EQ(text(state, "tf.r1.exp"), ">");
  EXPECT_FALSE(flag(state, "tf.r2.show"));
  // Pressing it again changes nothing, and a later press on a root still opens that root only.
  EXPECT_TRUE(state.apply(cmd(TfCommandKind::Collapse), 13.0).ok);
  state.document(snapshot_of(m, 13.0), lookup.fn(), 13.0);
  EXPECT_EQ(text(state, "tf.page_text"), "1-2 of 2");
  EXPECT_TRUE(state.apply(expand_slot(1), 14.0).ok);
  state.document(snapshot_of(m, 14.0), lookup.fn(), 14.0);
  EXPECT_EQ(text(state, "tf.page_text"), "1-3 of 3");
  EXPECT_EQ(text(state, "tf.r1.exp"), "v");
  EXPECT_EQ(text(state, "tf.r0.exp"), ">");
}

TEST(ArTfPage, CollapseAllReadsOneFrameSetSoAFrameThatChangedItsParentStaysClosed)
{
  // The rows hold: map -> a, and the root w -> w1. Half a second later TF has w below a:
  // map -> a -> w -> w1. w opens expanded as a root, and closed at depth two.
  TfTreeModel before;
  before.apply(link("map", "a"));
  before.apply(link("w", "w1"));
  TfTreeModel after;
  after.apply(link("map", "a"));
  after.apply(link("a", "w"));
  after.apply(link("w", "w1"));
  FakeLookup lookup;
  ArTfViewState state;
  state.document(snapshot_of(before, 10.0), lookup.fn(), 10.0);
  state.document(snapshot_of(after, 10.5), lookup.fn(), 10.5);  // the rows keep the old structure
  EXPECT_TRUE(state.apply(cmd(TfCommandKind::Collapse), 10.6).ok);
  state.document(snapshot_of(after, 10.7), lookup.fn(), 10.7);
  EXPECT_EQ(text(state, "tf.page_text"), "1-1 of 1");
  EXPECT_EQ(text(state, "tf.r0.title"), "map (3)");
  // Opening map and then a lists w, which is closed: w1 stays out of the rows.
  EXPECT_TRUE(state.apply(expand_slot(0), 11.0).ok);
  state.document(snapshot_of(after, 11.0), lookup.fn(), 11.0);
  EXPECT_EQ(text(state, "tf.page_text"), "1-2 of 2");
  EXPECT_TRUE(state.apply(expand_slot(1), 12.0).ok);
  state.document(snapshot_of(after, 12.0), lookup.fn(), 12.0);
  EXPECT_EQ(text(state, "tf.page_text"), "1-3 of 3");
  EXPECT_EQ(text(state, "tf.r2.title"), "w (1)");
  EXPECT_EQ(text(state, "tf.r2.exp"), ">");
  EXPECT_FALSE(flag(state, "tf.r3.show"));
}

TEST(ArTfPage, TheArrowsPageByFourAndClampToTheLastFullPage)
{
  FakeLookup lookup;
  ArTfViewState state;
  state.document(snapshot_of(fan(20), 10.0), lookup.fn(), 10.0);  // map + 20 = 21 rows
  EXPECT_EQ(text(state, "tf.page_text"), "1-5 of 21");
  EXPECT_FALSE(flag(state, "tf.up_on"));
  EXPECT_TRUE(flag(state, "tf.down_on"));
  state.apply(page(1), 11.0);
  state.document(snapshot_of(fan(20), 11.0), lookup.fn(), 11.0);
  EXPECT_EQ(text(state, "tf.page_text"), "5-9 of 21");
  EXPECT_EQ(text(state, "tf.r0.title"), "f04");  // one row of the page before stays as context
  EXPECT_TRUE(flag(state, "tf.up_on"));
  for (int i = 0; i < 6; ++i) {
    state.apply(page(1), 12.0 + i);
  }
  state.document(snapshot_of(fan(20), 20.0), lookup.fn(), 20.0);
  EXPECT_EQ(text(state, "tf.page_text"), "17-21 of 21");
  EXPECT_FALSE(flag(state, "tf.down_on"));
  state.apply(page(-1), 21.0);
  state.document(snapshot_of(fan(20), 21.0), lookup.fn(), 21.0);
  EXPECT_EQ(text(state, "tf.page_text"), "13-17 of 21");
  for (int i = 0; i < 6; ++i) {
    state.apply(page(-1), 22.0 + i);
  }
  state.document(snapshot_of(fan(20), 30.0), lookup.fn(), 30.0);
  EXPECT_EQ(text(state, "tf.page_text"), "1-5 of 21");
}

TEST(ArTfPage, TheAzListPagesByFiveWithTheFirstLettersOfThePage)
{
  TfTreeModel m;
  // 44 frames below one root: the A-Z list has 45 rows, 9 pages.
  for (int i = 0; i < 44; ++i) {
    const std::string name = std::string(1, static_cast<char>('a' + i % 26)) + std::to_string(i);
    m.apply(link("root", name));
  }
  FakeLookup lookup;
  ArTfViewState state;
  state.document(snapshot_of(m, 10.0), lookup.fn(), 10.0);
  state.apply(set_list(TfList::AZ), 11.0);
  state.document(snapshot_of(m, 11.0), lookup.fn(), 11.0);
  EXPECT_EQ(text(state, "tf.list"), "az");
  EXPECT_EQ(text(state, "tf.page_text"), "a - c, 1 of 9");
  EXPECT_FALSE(flag(state, "tf.r0.has_children"));
  EXPECT_EQ(at(state, "tf.r0.indent")->as_int(), 0);
  state.apply(page(1), 12.0);
  state.apply(page(1), 12.0);
  state.document(snapshot_of(m, 12.0), lookup.fn(), 12.0);
  EXPECT_EQ(text(state, "tf.page_text"), "f - h, 3 of 9");
  EXPECT_EQ(state.first_row(), 10u);
  for (int i = 0; i < 10; ++i) {
    state.apply(page(1), 13.0 + i);
  }
  state.document(snapshot_of(m, 30.0), lookup.fn(), 30.0);
  EXPECT_EQ(state.first_row(), 40u);
  EXPECT_NE(text(state, "tf.page_text").find(", 9 of 9"), std::string::npos);
  EXPECT_FALSE(flag(state, "tf.down_on"));
}

TEST(ArTfPage, SwitchingBackToTheTreeShowsTheSelectedFrameInPlace)
{
  TfTreeModel m;
  m.apply(link("map", "a"));
  m.apply(link("a", "b"));
  m.apply(link("b", "c"));
  m.apply(link("c", "d"));
  for (int i = 0; i < 10; ++i) {
    m.apply(link("map", "z" + std::to_string(i)));
  }
  FakeLookup lookup;
  ArTfViewState state;
  state.restore(TfMode::One, TfList::AZ, TfRotation::Rpy, "d", "");
  state.document(snapshot_of(m, 10.0), lookup.fn(), 10.0);
  EXPECT_EQ(text(state, "tf.list"), "az");
  state.apply(set_list(TfList::Tree), 11.0);
  state.document(snapshot_of(m, 11.0), lookup.fn(), 11.0);
  bool found = false;
  for (std::size_t slot = 0; slot < 5; ++slot) {
    if (text(state, "tf.r" + std::to_string(slot) + ".title") == "A  d") {
      found = true;
    }
  }
  EXPECT_TRUE(found);
}

TEST(ArTfPage, ARowTitleShowsTheLetterTheDepthTheCountAndCutsTheNameAtTheLeft)
{
  TfTreeModel m;
  std::string parent = "root";
  for (int i = 1; i <= 8; ++i) {
    const std::string child = "frame_" + std::to_string(i);
    m.apply(link(parent, child));
    parent = child;
  }
  const std::string tool = "a_very_long_frame_name_of_an_industrial_robot_tool_centre_point";
  m.apply(link(parent, tool));
  FakeLookup lookup;
  ArTfViewState state;
  state.restore(TfMode::One, TfList::Tree, TfRotation::Rpy, tool, "");
  state.document(snapshot_of(m, 10.0), lookup.fn(), 10.0);
  // The tree opens at depth 2: frame_2 stands closed and says how many frames are below it.
  EXPECT_EQ(text(state, "tf.r2.title"), "frame_2 (7)");
  EXPECT_TRUE(state.apply(cmd(TfCommandKind::ShowA), 11.0).ok);
  state.document(snapshot_of(m, 11.0), lookup.fn(), 11.0);
  // Depth 9 keeps indent 6 and shows its depth; the name is cut at the left.
  bool found = false;
  for (std::size_t slot = 0; slot < 5; ++slot) {
    const std::string path = "tf.r" + std::to_string(slot);
    if (flag(state, path + ".show") && text(state, path + ".mark") == "a") {
      found = true;
      EXPECT_EQ(text(state, path + ".title"), "A  9> ...ntre_point");
      EXPECT_EQ(at(state, path + ".indent")->as_int(), 6);
    }
  }
  EXPECT_TRUE(found);
}
TEST(ArTfPage, TheStructureReachesTheRowsOncePerSecondAndTheAgesAtEveryCall)
{
  TfTreeModel m;
  m.apply(link("map", "base_link", false, 10.0));
  FakeLookup lookup;
  ArTfViewState state;
  state.document(snapshot_of(m, 10.0), lookup.fn(), 10.0);
  EXPECT_EQ(text(state, "tf.page_text"), "1-2 of 2");
  m.apply(link("map", "new_frame", true, 10.2));
  state.document(snapshot_of(m, 10.3), lookup.fn(), 10.3);
  EXPECT_EQ(text(state, "tf.page_text"), "1-2 of 2");  // held for a second
  EXPECT_EQ(text(state, "tf.r1.tag"), "");
  state.document(snapshot_of(m, 11.6), lookup.fn(), 11.6);
  EXPECT_EQ(text(state, "tf.page_text"), "1-3 of 3");
  EXPECT_EQ(text(state, "tf.r1.title"), "base_link");
  EXPECT_EQ(text(state, "tf.r1.tag"), "1.6 s");
  state.document(snapshot_of(m, 14.1), lookup.fn(), 14.1);
  EXPECT_EQ(text(state, "tf.r1.tag"), "stale 4 s");
  EXPECT_TRUE(flag(state, "tf.r1.stale"));
  // A command acts on the rows at once, even inside the second.
  m.apply(link("map", "later", true, 14.15));
  state.apply(set_list(TfList::AZ), 14.2);
  state.document(snapshot_of(m, 14.2), lookup.fn(), 14.2);
  EXPECT_EQ(text(state, "tf.page_text"), "b - n, 1 of 1");
}

TEST(ArTfPage, AStaleFrameAddsLastKnownToTheLinesThatDependOnIt)
{
  TfTreeModel m;
  m.apply(link("map", "odom", false, 1.0));
  m.apply(link("odom", "base", false, 12.9));
  FakeLookup lookup;
  lookup.pose.tx = 2.0;
  ArTfViewState state;
  state.restore(TfMode::One, TfList::Tree, TfRotation::Rpy, "base", "");
  state.document(snapshot_of(m, 13.0), lookup.fn(), 13.0);
  // base is fresh, odom is 12 s old: the heading of the parent does not carry the note, the
  // heading of the root does.
  EXPECT_EQ(text(state, "tf.ro.parent_t"), "x 2.000  y 0.000  z 0.000 m");
  EXPECT_EQ(text(state, "tf.ro.parent_r"), "R 0.0  P 0.0  Y 0.0 deg");
  EXPECT_EQ(text(state, "tf.ro.parent_note"), "");
  EXPECT_EQ(text(state, "tf.ro.root_t"), "x 2.000  y 0.000  z 0.000 m");
  EXPECT_EQ(text(state, "tf.ro.root_r"), "R 0.0  P 0.0  Y 0.0 deg");
  EXPECT_EQ(text(state, "tf.ro.root_note"), "last known, 12 s old");
  EXPECT_EQ(text(state, "tf.ro.tag"), "");
}

TEST(ArTfPage, ASelectedFrameThatTfDoesNotKnowWaitsTenSecondsAndIsDropped)
{
  TfTreeModel m = demo_tf();
  FakeLookup lookup;
  ArTfViewState state;
  state.restore(TfMode::Two, TfList::Tree, TfRotation::Rpy, "ghost", "lidar");
  state.document(TfSnapshot{}, lookup.fn(), 100.0);  // no TF data yet: no clock runs
  state.document(TfSnapshot{}, lookup.fn(), 140.0);
  EXPECT_EQ(state.frame_a(), "ghost");
  state.document(snapshot_of(m, 150.0), lookup.fn(), 150.0);  // first TF data
  EXPECT_EQ(text(state, "tf.ro.rel_label"), "A frame is not in the TF tree");
  state.document(snapshot_of(m, 159.0), lookup.fn(), 159.0);
  EXPECT_EQ(state.frame_a(), "ghost");
  state.document(snapshot_of(m, 160.1), lookup.fn(), 160.1);
  EXPECT_TRUE(state.frame_a().empty());
  EXPECT_EQ(state.frame_b(), "lidar");
}

TEST(ArTfPage, ATruncatedSnapshotSaysHowManyFramesAreShown)
{
  TfSnapshot s = snapshot_of(fan(10), 10.0);
  s.total_frames = 300;
  FakeLookup lookup;
  ArTfViewState state;
  state.document(s, lookup.fn(), 10.0);
  EXPECT_TRUE(flag(state, "tf.ro.note_show"));
  EXPECT_EQ(text(state, "tf.ro.note"), "Showing 11 of 300 frames");
  state.apply(set_mode(TfMode::Two), 11.0);
  state.document(s, lookup.fn(), 11.0);
  EXPECT_FALSE(flag(state, "tf.ro.note_show"));
}

TEST(ArTfPage, APressOnARowThatChangedLessThanHalfASecondAgoIsRefused)
{
  FakeLookup lookup;
  ArTfViewState state;
  state.document(snapshot_of(fan(20), 10.0), lookup.fn(), 10.0);
  state.apply(page(1), 11.0);
  state.document(snapshot_of(fan(20), 11.0), lookup.fn(), 11.0);  // the rows changed here
  const auto refused = state.apply(select_slot(0), 11.3);
  EXPECT_FALSE(refused.ok);
  EXPECT_EQ(refused.refusal, qar_rviz_streaming::ar_control::kRefusalListChanged);
  EXPECT_TRUE(state.frame_a().empty());
  EXPECT_TRUE(state.apply(select_slot(0), 11.6).ok);
  EXPECT_EQ(state.frame_a(), "f04");
  const auto empty_row = state.apply(select_slot(4), 20.0);  // slot 4 exists
  EXPECT_TRUE(empty_row.ok);
  ArTfViewState few;
  few.document(snapshot_of(fan(1), 10.0), lookup.fn(), 10.0);
  const auto none = few.apply(select_slot(4), 20.0);
  EXPECT_FALSE(none.ok);
  EXPECT_EQ(none.refusal, "No frame in that row");
}

TEST(ArTfPage, RestoreSetsTheViewAndOneFrameModeHasNoB)
{
  ArTfViewState state;
  state.restore(TfMode::One, TfList::AZ, TfRotation::Quaternion, "a", "b");
  EXPECT_EQ(state.mode(), TfMode::One);
  EXPECT_EQ(state.list(), TfList::AZ);
  EXPECT_EQ(state.rotation(), TfRotation::Quaternion);
  EXPECT_EQ(state.frame_a(), "a");
  EXPECT_TRUE(state.frame_b().empty());
  state.restore(TfMode::Two, TfList::Tree, TfRotation::Rpy, "/a", "/b");
  EXPECT_EQ(state.frame_a(), "a");
  EXPECT_EQ(state.frame_b(), "b");
}

TEST(ArTfRouter, EveryControlOfTheSectionRoutesAndNothingElseDoes)
{
  const Widget section = qar_rviz_streaming::make_tf_section();
  std::size_t controls = 0;
  qar_ui_model::walk_widgets(
    section, [&controls](const Widget & w, const Widget *, std::size_t) {
      if (!w.action.empty()) {
        ++controls;
        EXPECT_TRUE(qar_rviz_streaming::is_tf_control(w.id)) << w.id;
        qar_ui_model::ControlBody body;
        body.control = w.id;
        body.action = w.action;
        if (!w.choices.empty()) {
          body.value = w.choices[0].value;
        }
        const auto routing = qar_rviz_streaming::route_tf_event(body);
        EXPECT_TRUE(routing.ok) << w.id << ": " << routing.error;
        EXPECT_NE(routing.command.kind, TfCommandKind::None) << w.id;
      } else {
        EXPECT_FALSE(qar_rviz_streaming::is_tf_control(w.id)) << w.id;
      }
      return qar_ui_model::WalkControl::Continue;
    });
  // five rows of two buttons, the mode and the list, four pager buttons, the parent button,
  // swap and clear, and the two rotation choices
  EXPECT_EQ(controls, 5u * 2u + 2u + 4u + 3u + 2u);
}

TEST(ArTfRouter, ACommandCarriesItsSlotItsWordAndItsStep)
{
  qar_ui_model::ControlBody body;
  body.control = "tf_sel_3";
  body.action = "tf.select";
  auto r = qar_rviz_streaming::route_tf_event(body);
  ASSERT_TRUE(r.ok);
  EXPECT_EQ(r.command.kind, TfCommandKind::Select);
  EXPECT_EQ(r.command.slot, 3u);

  body.control = "tf_exp_0";
  body.action.clear();  // a frame that names no action is read as the declared one
  r = qar_rviz_streaming::route_tf_event(body);
  ASSERT_TRUE(r.ok);
  EXPECT_EQ(r.command.kind, TfCommandKind::Expand);

  body.control = "tf_mode";
  body.action = "tf.mode";
  body.value = UiValue("two");
  r = qar_rviz_streaming::route_tf_event(body);
  ASSERT_TRUE(r.ok);
  EXPECT_EQ(r.command.mode, TfMode::Two);

  body.control = "tf_list";
  body.action = "tf.list";
  body.value = UiValue("az");
  r = qar_rviz_streaming::route_tf_event(body);
  ASSERT_TRUE(r.ok);
  EXPECT_EQ(r.command.list, TfList::AZ);

  body.control = "tf_rot2";
  body.action = "tf.rot";
  body.value = UiValue("quat");
  r = qar_rviz_streaming::route_tf_event(body);
  ASSERT_TRUE(r.ok);
  EXPECT_EQ(r.command.rotation, TfRotation::Quaternion);

  body.control = "tf_up";
  body.action = "tf.page";
  r = qar_rviz_streaming::route_tf_event(body);
  ASSERT_TRUE(r.ok);
  EXPECT_EQ(r.command.step, -1);
  body.control = "tf_down";
  r = qar_rviz_streaming::route_tf_event(body);
  EXPECT_EQ(r.command.step, 1);
}

TEST(ArTfRouter, AnythingElseIsRefusedWithItsReason)
{
  qar_ui_model::ControlBody body;
  auto r = qar_rviz_streaming::route_tf_event(body);
  EXPECT_FALSE(r.ok);
  EXPECT_EQ(r.error, "control event names no widget");

  body.control = "tf_sel_5";
  r = qar_rviz_streaming::route_tf_event(body);
  EXPECT_EQ(r.error, "unknown control 'tf_sel_5'");
  body.control = "tf_sel_01";
  EXPECT_FALSE(qar_rviz_streaming::route_tf_event(body).ok);
  body.control = "tf_ro_head";
  EXPECT_FALSE(qar_rviz_streaming::route_tf_event(body).ok);

  body.control = "tf_sel_1";
  body.action = "tf.expand";
  r = qar_rviz_streaming::route_tf_event(body);
  EXPECT_EQ(
    r.error, "control 'tf_sel_1' declares action 'tf.select' but the event named 'tf.expand'");

  body.control = "tf_mode";
  body.action = "tf.mode";
  body.value = UiValue("three");
  EXPECT_EQ(qar_rviz_streaming::route_tf_event(body).error, "not a TF mode: 'three'");
  body.value = UiValue(1);
  EXPECT_EQ(qar_rviz_streaming::route_tf_event(body).error, "not a TF mode: ''");
  body.control = "tf_list";
  body.action = "tf.list";
  body.value = UiValue("grid");
  EXPECT_EQ(qar_rviz_streaming::route_tf_event(body).error, "not a TF list: 'grid'");
  body.control = "tf_rot";
  body.action = "tf.rot";
  body.value = UiValue("euler");
  EXPECT_EQ(qar_rviz_streaming::route_tf_event(body).error, "not a rotation form: 'euler'");
  body.value = UiValue(std::string("a\x01") + std::string(40, 'b'));
  const std::string error = qar_rviz_streaming::route_tf_event(body).error;
  EXPECT_NE(error.find("a?bbb"), std::string::npos) << error;
  EXPECT_LE(error.size(), 60u);
}

namespace
{

/// The section with the children that a state does not show removed: a path in @p hidden reads
/// false, `tf.one` and `tf.two` follow @p two_frames.
Widget pruned(Widget w, const std::set<std::string> & hidden)
{
  std::vector<Widget> kept;
  for (Widget & child : w.children) {
    const bool shown = child.visible_binding.empty() || hidden.count(child.visible_binding) == 0;
    if (shown) {
      kept.push_back(pruned(std::move(child), hidden));
    }
  }
  w.children = std::move(kept);
  return w;
}

double height_of(const Widget & section)
{
  return qar_ui_model::measure_widget_height(section, qar_ui_model::ArTheme::dark());
}

}  // namespace

TEST(ArTfLayout, TheSectionIsAsHighAsItsStateMeasured)
{
  const Widget section = qar_rviz_streaming::make_tf_section();
  // The blocks of the readout and their parts, for the sets below.
  const std::set<std::string> parent_block = {
    "tf.ro.parent_show", "tf.ro.parent_pose_show", "tf.ro.parent_msg_show"};
  const std::set<std::string> root_block = {
    "tf.ro.root_show", "tf.ro.root_pose_show", "tf.ro.root_msg_show"};
  const std::set<std::string> rel_block = {
    "tf.ro.rel_show", "tf.ro.rel_pose_show", "tf.ro.rel_msg_show", "tf.ro.dist_show"};
  const auto with = [](std::set<std::string> base, const std::set<std::string> & more) {
      base.insert(more.begin(), more.end());
      return base;
    };
  // One frame selected: five rows, the parent button with its two rows, the root with its two
  // rows, the note off.
  const std::set<std::string> one_hidden = with(
    {"tf.empty_show", "tf.two", "tf.ro.note_show", "tf.ro.l1_show", "tf.ro.parent_msg_show",
      "tf.ro.root_msg_show"}, rel_block);
  // Two frames selected and connected.
  const std::set<std::string> two_hidden = with(
    {"tf.empty_show", "tf.one", "tf.ro.note_show", "tf.ro.l1_show", "tf.ro.rel_msg_show"},
    with(parent_block, root_block));
  // Two frames, only A selected: the line that asks for the second frame, no numbers.
  std::set<std::string> two_half_hidden = two_hidden;
  two_half_hidden.insert("tf.ro.rel_pose_show");
  two_half_hidden.insert("tf.ro.dist_show");
  // The root of the selected frame: the line stands where the parent button would.
  const std::set<std::string> root_hidden = with(
    {"tf.empty_show", "tf.two", "tf.ro.note_show", "tf.ro.root_msg_show"},
    with(parent_block, rel_block));
  // No TF data: the two lines of the empty tree, no row, nothing selected.
  std::set<std::string> none_hidden = with(
    {"tf.two", "tf.ro.note_show", "tf.ro.l1_show"},
    with(parent_block, with(root_block, rel_block)));
  for (std::size_t slot = 0; slot < qar_rviz_streaming::ar_tf::kRowSlots; ++slot) {
    none_hidden.insert(qar_rviz_streaming::ar_tf::row_path(slot, "show"));
  }
  // One frame selected out of more than 256 frames: the note stands in the head row.
  std::set<std::string> note_hidden = one_hidden;
  note_hidden.erase("tf.ro.note_show");

  const double one = height_of(pruned(section, one_hidden));
  const double two = height_of(pruned(section, two_hidden));
  const double two_half = height_of(pruned(section, two_half_hidden));
  const double root = height_of(pruned(section, root_hidden));
  const double none = height_of(pruned(section, none_hidden));
  const double note = height_of(pruned(section, note_hidden));
  std::cout << "ar_tf layout (design px): one frame " << one << ", root " << root
            << ", one frame with the note " << note << ", two frames " << two
            << ", two frames with A only " << two_half << ", no data " << none
            << "; content area 732 (tall panel)\n";
  // Every transform is a heading and two labelled rows, so the section is taller than the tall
  // panel's content area (732): the click pager of the page shows it in two steps. It is never
  // taller than two such areas.
  EXPECT_GT(one, 732.0);
  EXPECT_LE(one, 2.0 * 732.0);
  EXPECT_LE(root, one);
  EXPECT_LE(two, one) << "two frames: one block of two rows and the distance row";
  EXPECT_LE(two, 2.0 * 732.0);
  EXPECT_LE(two_half, two);
  EXPECT_LE(note, 2.0 * 732.0);
  EXPECT_LE(none, 732.0) << "the empty tree and the empty readout fit one area";
}
