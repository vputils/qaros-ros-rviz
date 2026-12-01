// Copyright 2026 QuaternAR
// SPDX-License-Identifier: MIT
//
// The help of the Tools tab: which tool is what kind of tool, the text of every tool, and the
// frames of the animations. The frames are data, so these tests pin what they must satisfy: the
// numbers of frames and shapes, the step lines, the bytes of the page, and that every picture is
// valid for the renderer.

#include <gtest/gtest.h>

#include <algorithm>
#include <cstddef>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <set>
#include <string>
#include <vector>

#include "qar_ui_model/html_renderer.hpp"
#include "qar_ui_model/ui_model.hpp"

#include "qar_rviz_streaming/ar_tool_help.hpp"

namespace
{

using qar_rviz_streaming::ArPickMode;
using qar_rviz_streaming::ToolKind;
using qar_ui_model::Widget;
using qar_ui_model::WidgetType;

/// How many lines of at most 56 characters the words of @p text fill when they are wrapped at
/// the spaces.
std::size_t wrapped_lines(const std::string & text)
{
  std::size_t lines = 1;
  std::size_t used = 0;
  std::size_t start = 0;
  while (start < text.size()) {
    std::size_t end = text.find(' ', start);
    if (end == std::string::npos) {
      end = text.size();
    }
    const std::size_t length = end - start;
    if (used == 0) {
      used = length;
    } else if (used + 1 + length <= 56) {
      used += 1 + length;
    } else {
      ++lines;
      used = length;
    }
    start = end + 1;
  }
  return lines;
}

bool is_printable_ascii(const std::string & text)
{
  for (const char c : text) {
    if (c < 0x20 || c > 0x7e) {
      return false;
    }
  }
  return true;
}

std::vector<Widget> all_animations()
{
  std::vector<Widget> out;
  for (const std::string & id : qar_rviz_streaming::tool_animation_ids()) {
    out.push_back(qar_rviz_streaming::make_tool_animation(id));
  }
  return out;
}

}  // namespace

TEST(ArToolHelp, TheEightDefaultClassesHaveTheirKinds)
{
  using qar_rviz_streaming::tool_kind_for;
  const char * helps[] = {
    "rviz_default_plugins/Interact", "rviz_default_plugins/MoveCamera",
    "rviz_default_plugins/Select", "rviz_default_plugins/FocusCamera",
    "rviz_default_plugins/Measure"};
  for (const char * help : helps) {
    EXPECT_EQ(tool_kind_for(help), ToolKind::Help) << help;
  }
  for (const char * controls : {"rviz_default_plugins/SetInitialPose",
      "rviz_default_plugins/SetGoal", "rviz_default_plugins/PublishPoint"})
  {
    EXPECT_EQ(tool_kind_for(controls), ToolKind::Controls) << controls;
  }
  EXPECT_EQ(tool_kind_for("my_package/MyTool"), ToolKind::Plugin);
  EXPECT_EQ(tool_kind_for(""), ToolKind::Plugin);
  EXPECT_EQ(tool_kind_for("rviz_default_plugins/Unheard"), ToolKind::Plugin);
}

TEST(ArToolHelp, TheCatalogListsEightToolsInTheOrderOfTheToolBarAndThePluginEntry)
{
  const auto & catalog = qar_rviz_streaming::tool_help_catalog();
  ASSERT_EQ(catalog.size(), 9u);
  std::set<std::string> classes;
  for (std::size_t i = 0; i + 1 < catalog.size(); ++i) {
    EXPECT_FALSE(catalog[i].class_id.empty()) << i;
    EXPECT_TRUE(classes.insert(catalog[i].class_id).second) << catalog[i].class_id;
    EXPECT_EQ(qar_rviz_streaming::tool_kind_for(catalog[i].class_id), catalog[i].kind);
  }
  EXPECT_TRUE(catalog.back().class_id.empty());
  EXPECT_EQ(catalog.back().kind, ToolKind::Plugin);
  EXPECT_EQ(catalog.back().anim_id, "still");
  // Every animation id of a tool is one the page holds.
  const std::vector<std::string> ids = qar_rviz_streaming::tool_animation_ids();
  for (const auto & entry : catalog) {
    EXPECT_NE(std::find(ids.begin(), ids.end(), entry.anim_id), ids.end()) << entry.anim_id;
  }
  EXPECT_EQ(qar_rviz_streaming::tool_animation_id_for("rviz_default_plugins/SetGoal"), "pose");
  EXPECT_EQ(
    qar_rviz_streaming::tool_animation_id_for("rviz_default_plugins/SetInitialPose"), "pose");
  EXPECT_EQ(
    qar_rviz_streaming::tool_animation_id_for("rviz_default_plugins/PublishPoint"), "point");
  EXPECT_EQ(qar_rviz_streaming::tool_animation_id_for("a/Plugin"), "still");
}

TEST(ArToolHelp, ThePickToolsMapToTheirPickModes)
{
  using qar_rviz_streaming::pick_mode_for_tool;
  ArPickMode mode = ArPickMode::Off;
  ASSERT_TRUE(pick_mode_for_tool("rviz_default_plugins/PublishPoint", mode));
  EXPECT_EQ(mode, ArPickMode::Point);
  ASSERT_TRUE(pick_mode_for_tool("rviz_default_plugins/SetGoal", mode));
  EXPECT_EQ(mode, ArPickMode::NavGoal);
  ASSERT_TRUE(pick_mode_for_tool("rviz_default_plugins/SetInitialPose", mode));
  EXPECT_EQ(mode, ArPickMode::InitialPose);
  mode = ArPickMode::Point;
  EXPECT_FALSE(pick_mode_for_tool("rviz_default_plugins/Interact", mode));
  EXPECT_EQ(mode, ArPickMode::Point) << "unchanged on a refusal";
  // And back.
  for (const ArPickMode each : {ArPickMode::Point, ArPickMode::NavGoal, ArPickMode::InitialPose}) {
    ArPickMode back = ArPickMode::Off;
    ASSERT_TRUE(pick_mode_for_tool(qar_rviz_streaming::tool_class_for_pick_mode(each), back));
    EXPECT_EQ(back, each);
  }
  EXPECT_TRUE(qar_rviz_streaming::tool_class_for_pick_mode(ArPickMode::Off).empty());
}

TEST(ArToolHelp, TheTextOfEveryToolFitsTheTextView)
{
  for (const auto & entry : qar_rviz_streaming::tool_help_catalog()) {
    const std::vector<std::string> text =
      qar_rviz_streaming::tool_help_text(entry.class_id, "A Plugin Tool");
    ASSERT_FALSE(text.empty()) << entry.class_id;
    EXPECT_LE(text.size(), 4u) << entry.class_id;
    for (const std::string & line : text) {
      EXPECT_TRUE(is_printable_ascii(line)) << line;
      EXPECT_LE(wrapped_lines(line), 2u) << line;
      EXPECT_FALSE(line.empty());
    }
  }
}

TEST(ArToolHelp, TheTextOfAHelpToolSaysWhatToDoInstead)
{
  const auto text = [](const char * class_id) {
      return qar_rviz_streaming::tool_help_text(class_id, "x");
    };
  EXPECT_NE(text("rviz_default_plugins/Interact").at(1).find("Publish Point or 2D Goal Pose"),
    std::string::npos);
  EXPECT_EQ(text("rviz_default_plugins/MoveCamera").size(), 3u);
  EXPECT_EQ(
    text("rviz_default_plugins/MoveCamera").at(2), "The view on the desktop does not change.");
  EXPECT_NE(text("rviz_default_plugins/Select").at(1).find("Selection panel"), std::string::npos);
  EXPECT_NE(text("rviz_default_plugins/FocusCamera").at(0).find("focal"), std::string::npos)
    << "Focus Camera says what it does in RViz";
  EXPECT_EQ(text("rviz_default_plugins/FocusCamera").size(), 2u);
  EXPECT_NE(text("rviz_default_plugins/Measure").at(1).find("TF tree"), std::string::npos);
  EXPECT_EQ(text("rviz_default_plugins/PublishPoint"), (std::vector<std::string>{
      "1. Choose Armed and aim the hand ray at a place in the scene.", "2. Tap to mark the point.",
      "3. Check the point, then press Confirm to publish it."}));
  EXPECT_EQ(text("rviz_default_plugins/SetGoal"), text("rviz_default_plugins/SetInitialPose"));
  EXPECT_EQ(text("rviz_default_plugins/SetGoal").size(), 4u);
  EXPECT_EQ(text("rviz_default_plugins/SetGoal").at(3),
    "4. Release, then press Confirm to publish the pose.");
}

TEST(ArToolHelp, NoTextAndNoStepLineStartsWithInAR)
{
  const auto starts_with_in_ar = [](const std::string & text) {
      return text.rfind("In AR", 0) == 0;
    };
  for (const auto & entry : qar_rviz_streaming::tool_help_catalog()) {
    for (const std::string & line :
      qar_rviz_streaming::tool_help_text(entry.class_id, "A Plugin Tool"))
    {
      EXPECT_FALSE(starts_with_in_ar(line)) << line;
    }
  }
  for (const Widget & animation : all_animations()) {
    for (const auto & frame : animation.frames) {
      EXPECT_FALSE(starts_with_in_ar(frame.caption)) << frame.caption;
    }
  }
}

TEST(ArToolHelp, TheAnimationStepsEveryHalfSecondAndHoldsTheLastFrameForASecond)
{
  // Half the speed of the first cut (250 ms a frame, 500 ms more on the last).
  for (const Widget & animation : all_animations()) {
    EXPECT_EQ(animation.frame_ms, 500) << animation.id;
    EXPECT_EQ(animation.hold_last_ms, 1000) << animation.id;
  }
}

TEST(ArToolHelp, ThePluginTextNamesTheToolAndCutsALongName)
{
  const auto text = qar_rviz_streaming::tool_help_text("my_package/MyTool", "My Own Tool");
  ASSERT_EQ(text.size(), 1u);
  EXPECT_EQ(text[0].rfind("My Own Tool is a tool of an RViz plugin.", 0), 0u) << text[0];
  const auto cut = qar_rviz_streaming::tool_help_text(
    "my_package/MyTool", "A very long name of a tool that does not fit");
  EXPECT_EQ(cut[0].rfind("A very long name of a ...", 0), std::string::npos);
  EXPECT_EQ(cut[0].rfind("A very long name of ", 0), 0u) << cut[0];
  EXPECT_NE(cut[0].find("... is a tool"), std::string::npos) << cut[0];
  EXPECT_LE(wrapped_lines(cut[0]), 3u) << "a long name may need a third line";
  const auto odd = qar_rviz_streaming::tool_help_text("my_package/MyTool", "caf\xc3\xa9");
  EXPECT_TRUE(is_printable_ascii(odd[0]));
}

TEST(ArToolHelp, SevenAnimationsOfEightFramesAndOneStill)
{
  const std::vector<std::string> ids = qar_rviz_streaming::tool_animation_ids();
  ASSERT_EQ(ids.size(), 8u);
  std::size_t frames = 0;
  for (const std::string & id : ids) {
    const Widget animation = qar_rviz_streaming::make_tool_animation(id);
    EXPECT_EQ(animation.type, WidgetType::Animation);
    EXPECT_EQ(animation.id, "cp_anim_" + id);
    EXPECT_EQ(animation.frames.size(), id == "still" ? 1u : 8u) << id;
    frames += animation.frames.size();
    for (const auto & frame : animation.frames) {
      EXPECT_LE(frame.shapes.size(), 12u) << id;
      EXPECT_FALSE(frame.shapes.empty()) << id;
      EXPECT_FALSE(frame.caption.empty()) << id;
    }
  }
  EXPECT_EQ(frames, 57u);
  // An unknown id gets the still picture.
  EXPECT_EQ(qar_rviz_streaming::make_tool_animation("nope").id, "cp_anim_still");
}

TEST(ArToolHelp, EveryAnimationIsValidAndTheStepLinesFollowTheTable)
{
  using qar_ui_model::UiModel;
  for (const Widget & animation : all_animations()) {
    UiModel model;
    model.root = qar_ui_model::widgets::panel("p", "P").add(animation);
    const auto problems = qar_ui_model::validate(model);
    for (const auto & problem : problems) {
      ADD_FAILURE() << animation.id << ": " << problem.message;
    }
  }
  const auto steps = [](const char * id) {
      std::vector<std::string> captions;
      for (const auto & frame : qar_rviz_streaming::make_tool_animation(id).frames) {
        captions.push_back(frame.caption);
      }
      return captions;
    };
  const auto repeat = [](std::vector<std::string> head, const std::string & text, std::size_t n) {
      for (std::size_t i = 0; i < n; ++i) {
        head.push_back(text);
      }
      return head;
    };
  EXPECT_EQ(steps("point"), repeat(repeat(repeat({}, "Aim at the place", 2), "Tap", 2),
      "Check the point, then press Confirm", 4));
  EXPECT_EQ(steps("pose"), repeat(repeat(repeat(repeat({}, "Aim at the floor", 2), "Press", 1),
      "Drag to set the heading", 3), "Release, then press Confirm", 2));
  EXPECT_EQ(steps("move"), repeat(repeat({}, "Walk around the scene", 4),
      "Grab the scene to move it, pinch to scale it", 4));
  EXPECT_EQ(
    steps("interact"),
    repeat(repeat({}, "Markers are dragged with the mouse on the desktop", 4),
      "From AR, send a position with Publish Point", 4));
  EXPECT_EQ(steps("select"), repeat(repeat({}, "Click or drag a rectangle on the desktop", 4),
      "Read the selection in the Selection panel", 4));
  EXPECT_EQ(steps("focus"), repeat(repeat({}, "Click a point to focus the desktop view", 4),
      "Step closer to what you want to see", 4));
  EXPECT_EQ(steps("measure"), repeat(repeat({}, "Two clicks on the desktop", 4),
      "From AR: TF tree, Two frames, Distance", 4));
  EXPECT_EQ(
    steps("still"), std::vector<std::string>{"This tool works with the mouse on the desktop"});
}

TEST(ArToolHelp, TheFramesOfAnAnimationDiffer)
{
  // A picture that never changes is not an animation: every one of the seven has at least four
  // different pictures among its eight frames.
  for (const Widget & animation : all_animations()) {
    if (animation.frames.size() < 2) {
      continue;
    }
    std::set<std::string> pictures;
    for (const auto & frame : animation.frames) {
      std::string key;
      for (const auto & shape : frame.shapes) {
        key += std::to_string(static_cast<int>(shape.kind)) + ":" +
          std::to_string(static_cast<int>(shape.ink)) + ":" + shape.text + ":";
        for (const double v : shape.coords) {
          key += std::to_string(v) + ",";
        }
        key += ";";
      }
      pictures.insert(key);
    }
    EXPECT_GE(pictures.size(), 4u) << animation.id;
  }
}

TEST(ArToolHelp, TheEightAnimationsStayUnder64KBOfMarkup)
{
  std::size_t bytes = 0;
  for (const Widget & animation : all_animations()) {
    bytes += qar_ui_model::render_widget_fragment(animation).size();
  }
  EXPECT_LE(bytes, 64u * 1024u) << bytes;
  EXPECT_GT(bytes, 4u * 1024u) << "the frames are drawn";
  RecordProperty("animation_markup_bytes", std::to_string(bytes));
  std::cout << "ar_tool_help: animation markup " << bytes << " bytes\n";
}

TEST(ArToolHelp, WritesAPreviewPageForTheEye)
{
  // Every animation with its frames shown one under the other (the runtime of the page is left
  // out), so that a person can look at the pictures in any browser. The file lands in the
  // working directory of the test; nothing opens it.
  std::string page =
    "<!DOCTYPE html><html><head><meta charset=\"utf-8\"><title>ar_tool_help preview</title>"
    "<style>body{background:#0F141A;color:#F2F5F7;font:14px sans-serif}"
    "svg{width:400px;height:224px;background:#26313D;margin:4px;border-radius:8px}"
    "line,polyline,circle,rect{fill:none;stroke:currentColor;stroke-width:3}"
    ".qar-anim-fill{fill:currentColor}text{fill:currentColor;stroke:none;font-size:18px}"
    ".qar-anim-ink{color:#F2F5F7}.qar-anim-accent,.qar-anim-a{color:#4CC9F0}"
    ".qar-anim-muted{color:#A9B4BF}.qar-anim-b{color:#FFC857}.qar-anim-warn{color:#FF5C5C}"
    "</style></head><body>";
  for (const Widget & animation : all_animations()) {
    page += "<h3>" + animation.id + "</h3>";
    for (std::size_t i = 0; i < animation.frames.size(); ++i) {
      Widget one = animation;
      one.frames = {animation.frames[i]};
      std::string html = qar_ui_model::render_widget_fragment(one);
      // The only frame is the first: it is shown. Undo the hiding of the markup is not needed.
      page += "<div style=\"display:inline-block\">" + html + "<div>" + std::to_string(i) +
        "</div></div>";
    }
  }
  page += "</body></html>";
  // Into the temp directory: the file is for the eye, and the test must leave nothing in the
  // directory it runs from.
  const std::filesystem::path path =
    std::filesystem::temp_directory_path() / "ar_tool_help_preview.html";
  std::ofstream out(path, std::ios::binary);
  ASSERT_TRUE(out.good());
  out << page;
  out.close();
  EXPECT_GT(page.size(), 10000u);
}
