// Copyright 2026 QuaternAR
// SPDX-License-Identifier: MIT

#include "qar_rviz_streaming/ar_control_panel_view.hpp"

#include <algorithm>

#include "qar_rviz_streaming/ar_control_panel_router.hpp"
#include "qar_rviz_streaming/ar_control_panel_state.hpp"
#include "qar_rviz_streaming/ar_tool_help.hpp"

namespace qar_rviz_streaming
{

const char * to_string(ControlTab tab)
{
  switch (tab) {
    case ControlTab::Panels:
      return "panels";
    case ControlTab::Tools:
      return "tools";
    case ControlTab::Topics:
      return "topics";
  }
  return "panels";
}

bool control_tab_from_string(const std::string & text, ControlTab & out)
{
  for (const ControlTab tab : {ControlTab::Panels, ControlTab::Tools, ControlTab::Topics}) {
    if (text == to_string(tab)) {
      out = tab;
      return true;
    }
  }
  return false;
}

const char * to_string(ToolView view)
{
  switch (view) {
    case ToolView::Controls:
      return "controls";
    case ToolView::Text:
      return "text";
    case ToolView::Animation:
      return "animation";
  }
  return "text";
}

bool tool_view_from_string(const std::string & text, ToolView & out)
{
  for (const ToolView view : {ToolView::Controls, ToolView::Text, ToolView::Animation}) {
    if (text == to_string(view)) {
      out = view;
      return true;
    }
  }
  return false;
}

const char * to_string(TopicsFilter filter)
{
  switch (filter) {
    case TopicsFilter::All:
      return "all";
    case TopicsFilter::WithView:
      return "view";
    case TopicsFilter::Chosen:
      return "chosen";
  }
  return "all";
}

bool topics_filter_from_string(const std::string & text, TopicsFilter & out)
{
  for (const TopicsFilter filter :
    {TopicsFilter::All, TopicsFilter::WithView, TopicsFilter::Chosen})
  {
    if (text == to_string(filter)) {
      out = filter;
      return true;
    }
  }
  return false;
}

std::size_t slots_per_page(ControlList list)
{
  switch (list) {
    case ControlList::Panels:
      return kPanelsPerPage;
    case ControlList::Tools:
      return kToolsPerPage;
    case ControlList::Groups:
      return kGroupsPerPage;
    case ControlList::Entries:
      return kEntriesPerPage;
  }
  return 1;
}

std::size_t page_count(std::size_t total, std::size_t per_page)
{
  if (per_page == 0 || total == 0) {
    return 1;
  }
  return (total + per_page - 1) / per_page;
}

std::size_t clamp_page(std::size_t page, std::size_t total, std::size_t per_page)
{
  return std::min(page, page_count(total, per_page) - 1);
}

bool is_view_command(const ControlPanelCommand & command)
{
  switch (command.kind) {
    case ControlPanelCommandKind::SetTab:
    case ControlPanelCommandKind::PageStep:
    case ControlPanelCommandKind::OpenTool:
    case ControlPanelCommandKind::ToolBack:
    case ControlPanelCommandKind::SetToolView:
    case ControlPanelCommandKind::SetTopicsFilter:
    case ControlPanelCommandKind::OpenGroup:
    case ControlPanelCommandKind::GroupBack:
      return true;
    default:
      return false;
  }
}

bool apply_view_command(
  const ControlPanelCommand & command, const ControlPanelSnapshot & snapshot,
  ArControlPanelView & view, std::string & why)
{
  why.clear();
  switch (command.kind) {
    case ControlPanelCommandKind::SetTab:
      view.tab = command.tab;
      return true;

    case ControlPanelCommandKind::PageStep: {
      ControlList list = ControlList::Panels;
      std::size_t total = 0;
      std::size_t * page = &view.panels_page;
      if (view.tab == ControlTab::Panels) {
        list = ControlList::Panels;
        total = listed_panel_count(snapshot);
        page = &view.panels_page;
      } else if (view.tab == ControlTab::Tools) {
        if (!view.open_tool.empty()) {
          return true;  // one tool is open: there is no pager
        }
        list = ControlList::Tools;
        total = listed_tool_count(snapshot);
        page = &view.tools_page;
      } else if (view.topics_at_groups()) {
        list = ControlList::Groups;
        total = snapshot.topic_entries.size();
        page = &view.groups_page;
      } else {
        list = ControlList::Entries;
        total = snapshot.topic_entries.size();
        page = &view.list_page;
      }
      const std::size_t per_page = slots_per_page(list);
      const std::size_t last = page_count(total, per_page) - 1;
      const std::size_t now = clamp_page(*page, total, per_page);
      if (command.page_step < 0) {
        *page = now > 0 ? now - 1 : 0;
      } else {
        *page = std::min(now + 1, last);
      }
      return true;
    }

    case ControlPanelCommandKind::OpenTool: {
      const std::vector<ControlPanelRvizToolEntry> tools = listed_tools(snapshot);
      const std::size_t total = tools.size();
      const std::size_t index =
        clamp_page(view.tools_page, total, kToolsPerPage) * kToolsPerPage + command.slot;
      if (index >= total) {
        why = "no tool in this slot";
        return false;
      }
      const std::string class_id = tools[index].class_id;
      view.open_tool = class_id;
      view.tool_view = tool_kind_for(class_id) == ToolKind::Controls ? ToolView::Controls :
        view.last_help_view;
      return true;
    }

    case ControlPanelCommandKind::ToolBack:
      view.open_tool.clear();
      return true;

    case ControlPanelCommandKind::SetToolView: {
      if (view.open_tool.empty()) {
        why = "no tool is open";
        return false;
      }
      if (command.tool_view == ToolView::Controls &&
        tool_kind_for(view.open_tool) != ToolKind::Controls)
      {
        why = "this tool has no controls";
        return false;
      }
      view.tool_view = command.tool_view;
      if (command.tool_view != ToolView::Controls) {
        view.last_help_view = command.tool_view;
      }
      return true;
    }

    case ControlPanelCommandKind::SetTopicsFilter:
      view.filter = command.filter;
      view.groups_page = 0;
      view.list_page = 0;
      return true;

    case ControlPanelCommandKind::OpenGroup: {
      const ControlList list = command.from_list ? ControlList::Entries : ControlList::Groups;
      const std::size_t per_page = slots_per_page(list);
      const std::size_t total = snapshot.topic_entries.size();
      const std::size_t page = command.from_list ? view.list_page : view.groups_page;
      const std::size_t index = clamp_page(page, total, per_page) * per_page + command.slot;
      if (index >= total || !snapshot.topic_entries[index].is_group) {
        why = "no group in this slot";
        return false;
      }
      view.group_path.push_back(snapshot.topic_entries[index].key);
      view.groups_page = 0;
      view.list_page = 0;
      return true;
    }

    case ControlPanelCommandKind::GroupBack:
      if (!view.group_path.empty()) {
        view.group_path.pop_back();
      } else if (view.filter == TopicsFilter::Chosen) {
        // The flat list of the chosen topics has no group above it: `< Groups` leaves the filter.
        view.filter = TopicsFilter::All;
      }
      view.groups_page = 0;
      view.list_page = 0;
      return true;

    default:
      return false;
  }
}

}  // namespace qar_rviz_streaming
