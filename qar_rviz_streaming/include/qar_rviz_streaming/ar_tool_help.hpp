// Copyright 2026 QuaternAR
// SPDX-License-Identifier: MIT

#ifndef QAR_RVIZ_STREAMING__AR_TOOL_HELP_HPP_
#define QAR_RVIZ_STREAMING__AR_TOOL_HELP_HPP_

/// @file ar_tool_help.hpp
/// @brief What the Tools tab of the AR control page says about each tool of RViz's tool bar: the
/// kind of tool, the help text and the help animation. Pure; standard library and qar_ui_model
/// only.
///
/// The 3D scene in AR is not RViz's render window, so most tools of the tool bar have no effect
/// there. The tab says, for every tool, what a person can do instead. Three tools have an AR
/// equivalent, the pick modes (Publish Point, 2D Goal Pose, 2D Pose Estimate); every other tool
/// gets a short help that names the equivalent.
///
/// Both kinds of help are data. The text is a few lines of plain sentences. The animation is a
/// list of frames, each a handful of lines, circles, rectangles and words drawn in a view box of
/// 400 x 224 design pixels, with one step line of text under it that changes with the frame. The
/// frames are written out in ar_tool_help.cpp; nothing is generated at build time and no image
/// file exists.

#include <string>
#include <string_view>
#include <vector>

#include "qar_ui_model/ui_model.hpp"

#include "qar_rviz_streaming/ar_control_panel_router.hpp"

namespace qar_rviz_streaming
{

/// What a tool of the tool bar gets on the page.
enum class ToolKind : std::uint8_t
{
  Controls = 0,  ///< a pick mode with controls and help
  Help,          ///< help only
  Plugin         ///< a tool of a plugin: help only, with its name in the text
};

struct ToolHelpEntry
{
  std::string class_id;  ///< "rviz_default_plugins/SetGoal"; empty for the entry of plugin tools
  /// "point", "pose", "move", "interact", "select", "focus", "measure", "still"
  std::string anim_id;
  ToolKind kind = ToolKind::Help;
  /// The Text view: at most four sentences, each at most two lines of 56 characters.
  std::vector<std::string> text;
};

/// The eight default tools of RViz in the order of its tool bar, then the entry of plugin tools.
const std::vector<ToolHelpEntry> & tool_help_catalog();

/// Controls for Publish Point, 2D Goal Pose and 2D Pose Estimate, Help for the other default
/// classes, Plugin for any other class id.
ToolKind tool_kind_for(std::string_view class_id);

/// The pick mode of a tool with controls; false (and @p out unchanged) for any other tool.
bool pick_mode_for_tool(std::string_view class_id, ArPickMode & out);
/// The class id of the tool that owns @p mode; empty for Off.
std::string tool_class_for_pick_mode(ArPickMode mode);

/// The lines of the Text view of a tool. For a tool of a plugin the line names it (@p tool_name,
/// cut at 24 characters); for every other class the text is the catalog's.
std::vector<std::string> tool_help_text(std::string_view class_id, std::string_view tool_name);

/// The id of the animation a tool shows ("still" for a plugin tool).
std::string tool_animation_id_for(std::string_view class_id);

/// The eight animation ids in catalog order: point, pose, move, interact, select, focus, measure,
/// still.
std::vector<std::string> tool_animation_ids();

/// One Animation widget, id "cp_anim_<anim id>" (an unknown id gets the still picture). Seven
/// animations of 8 frames and one still picture of 1 frame; at most 12 shapes a frame.
qar_ui_model::Widget make_tool_animation(std::string_view anim_id);

}  // namespace qar_rviz_streaming

#endif  // QAR_RVIZ_STREAMING__AR_TOOL_HELP_HPP_
