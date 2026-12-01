// Copyright 2026 QuaternAR
// SPDX-License-Identifier: MIT

#ifndef QAR_RVIZ_STREAMING__AR_CONTROL_PANEL_VIEW_HPP_
#define QAR_RVIZ_STREAMING__AR_CONTROL_PANEL_VIEW_HPP_

/// @file ar_control_panel_view.hpp
/// @brief What one person sees of the AR control page: the tab, the page of every list, the tool
/// that is open and the group that is open. Pure; standard library only.
///
/// The page is one widget tree, and the document says which part of it is shown. Each AR control
/// instance (one per person in the headset) has a view of its own, so one person paging through
/// the panels does not move the page of another. The view is held by the plugin, not by the
/// page: the page sends a command, @ref apply_view_command changes the view, and the next
/// update of @ref ArControlPanelState writes it into the document of that instance.
///
/// A view is never saved as such. Its tab and filter come from the saved layout when a
/// configuration is loaded; everything else starts at the first page of the first level.

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace qar_rviz_streaming
{

struct ControlPanelCommand;
struct ControlPanelSnapshot;

enum class ControlTab : std::uint8_t { Panels = 0, Tools, Topics };
/// "panels", "tools", "topics"
const char * to_string(ControlTab tab);
/// @return false (and @p out unchanged) unless @p text is exactly one of the three words.
bool control_tab_from_string(const std::string & text, ControlTab & out);

/// What the opened tool shows: its controls, the help text or the help animation.
enum class ToolView : std::uint8_t { Controls = 0, Text, Animation };
/// "controls", "text", "animation"
const char * to_string(ToolView view);
bool tool_view_from_string(const std::string & text, ToolView & out);

/// Which topics the chooser lists.
enum class TopicsFilter : std::uint8_t { All = 0, WithView, Chosen };
/// "all", "view", "chosen"
const char * to_string(TopicsFilter filter);
bool topics_filter_from_string(const std::string & text, TopicsFilter & out);

/// The lists of the page that page in place.
enum class ControlList : std::uint8_t { Panels = 0, Tools, Groups, Entries };

/// How many slots a page of each list has (the widgets of the page model).
constexpr std::size_t kPanelsPerPage = 10;
constexpr std::size_t kToolsPerPage = 12;
constexpr std::size_t kGroupsPerPage = 8;
constexpr std::size_t kEntriesPerPage = 5;
/// The slots of @p list on one page.
std::size_t slots_per_page(ControlList list);

/// The number of pages of @p total entries at @p per_page (at least 1).
std::size_t page_count(std::size_t total, std::size_t per_page);
/// @p page, or the last page that exists when it lies beyond the end.
std::size_t clamp_page(std::size_t page, std::size_t total, std::size_t per_page);

struct ArControlPanelView
{
  ControlTab tab = ControlTab::Panels;
  std::size_t panels_page = 0;
  std::size_t tools_page = 0;
  std::size_t groups_page = 0;  ///< the groups of the chooser, level 1
  std::size_t list_page = 0;    ///< the entries inside a group, level 2 and deeper
  /// The class id of the opened RViz tool ("rviz_default_plugins/SetGoal"), or "plugin:<name>"
  /// for a tool of a plugin; empty = the grid of tools is shown.
  std::string open_tool;
  ToolView tool_view = ToolView::Animation;  ///< what the opened tool shows
  /// The last Text / Animation choice: the next tool's; a person who has chosen nothing sees the
  /// animation of a tool first.
  ToolView last_help_view = ToolView::Animation;
  /// The path of the open group: empty = level 1; {"/robot1"} or {"/robot1", "sensors"}.
  std::vector<std::string> group_path;
  TopicsFilter filter = TopicsFilter::All;

  /// "grid" or "one".
  const char * tools_level() const { return open_tool.empty() ? "grid" : "one"; }
  /// The groups of the chooser are on show: no group is open and the filter is not `Chosen`, whose
  /// first level is the flat list of the chosen topics.
  bool topics_at_groups() const { return group_path.empty() && filter != TopicsFilter::Chosen; }
  /// "groups" or "list".
  const char * topics_level() const { return topics_at_groups() ? "groups" : "list"; }
};

/// True for the kinds of command that only change a view (tab, page, tool, group, filter).
bool is_view_command(const ControlPanelCommand & command);

/// @brief Applies one view command.
///
/// Refusals (the text goes into @p why and the view stays as it was):
///  * "no tool in this slot" for an OpenTool of a slot the page of the tool grid leaves empty;
///  * "no tool is open" for a view command of a tool when none is open, and "this tool has no
///    controls" for the view Controls of a tool with help only;
///  * "no group in this slot" for an OpenGroup of a slot that holds no group.
/// A PageStep beyond the first or the last page does nothing and is not refused. A command that
/// is not a view command returns false with an empty @p why.
///
/// The entries of the Topics tab come from @p snapshot (ControlPanelSnapshot::topic_entries):
/// the list of the level the view is on, which the caller builds for this view.
bool apply_view_command(
  const ControlPanelCommand & command, const ControlPanelSnapshot & snapshot,
  ArControlPanelView & view, std::string & why);

}  // namespace qar_rviz_streaming

#endif  // QAR_RVIZ_STREAMING__AR_CONTROL_PANEL_VIEW_HPP_
