// Copyright 2026 QuaternAR
// SPDX-License-Identifier: MIT

#include "qar_rviz_streaming/ar_control_panel_state.hpp"

#include <algorithm>
#include <utility>

#include "qar_ui_model/type_description.hpp"

#include "qar_rviz_streaming/ar_topic_chooser.hpp"

namespace qar_rviz_streaming
{
namespace
{

using qar_ui_model::PatchEntry;
using qar_ui_model::UiValue;

/// The longest text that the page takes from the desktop.
constexpr std::size_t kMaxTextBytes = 200;
/// The characters of a name that a switch or a button shows before "...".
constexpr std::size_t kTitleChars = 20;
/// The characters of a topic on a switch of the page (it is cut at its left, so the name's end
/// stays) and in the notice of another tool.
constexpr std::size_t kSwitchTopicChars = 15;
constexpr std::size_t kNoticeTopicChars = 28;
/// The modes with a tool that has controls: Point, NavGoal, InitialPose.
constexpr std::size_t kPickModeSlots = 3;
/// The longest caption of the pick strip (two lines of small text).
constexpr std::size_t kStripBytes = 72;

/// The captions of the topic switches for @p options (the first kPickTopicSlots of them): each
/// name cut at its left to kSwitchTopicChars. Names whose cut ends are the same ("/robot1/x_point"
/// and "/robot2/x_point") would read alike, so those are cut in the middle instead: the first part
/// of the name (its namespace) stays, then "...", then the end that fits.
std::vector<std::string> switch_captions(const std::vector<std::string> & options)
{
  const std::size_t count = std::min(options.size(), ar_control::kPickTopicSlots);
  std::vector<std::string> captions;
  for (std::size_t i = 0; i < count; ++i) {
    captions.push_back(cut_left(options[i], kSwitchTopicChars));
  }
  const std::vector<std::string> at_left = captions;
  for (std::size_t i = 0; i < count; ++i) {
    const bool alike = std::count(at_left.begin(), at_left.end(), at_left[i]) > 1;
    const std::string & name = options[i];
    if (!alike || name.size() <= kSwitchTopicChars) {
      continue;
    }
    const std::size_t slash = name.find('/', 1);
    const std::size_t head = slash == std::string::npos ? 0 : slash;
    // The head, "..." and at least three characters of the end must fit.
    if (head == 0 || head + 3 + 3 > kSwitchTopicChars) {
      continue;
    }
    captions[i] = name.substr(0, head) + "..." +
      name.substr(name.size() - (kSwitchTopicChars - head - 3));
  }
  return captions;
}

/// The first @p max_bytes - 3 bytes of @p text and "..." when @p text is longer than
/// @p max_bytes. The cut never splits a UTF-8 sequence.
std::string cut_bytes(const std::string & text, std::size_t max_bytes)
{
  if (text.size() <= max_bytes) {
    return text;
  }
  std::size_t end = max_bytes - 3;
  while (end > 0 && (static_cast<unsigned char>(text[end]) & 0xC0) == 0x80) {
    --end;
  }
  return text.substr(0, end) + "...";
}

std::string cut(const std::string & text)
{
  return cut_bytes(text, kMaxTextBytes);
}

/// @p text, or its first 20 characters and "..." when it has more.
std::string title_cut(const std::string & text)
{
  std::size_t chars = 0;
  for (std::size_t i = 0; i < text.size(); ++i) {
    if ((static_cast<unsigned char>(text[i]) & 0xC0) != 0x80) {
      if (chars == kTitleChars) {
        return text.substr(0, i) + "...";
      }
      ++chars;
    }
  }
  return text;
}

/// The longest second line of a topic whose row shares its width with the `Writable` switch: what
/// fits on one line beside it.
constexpr std::size_t kSharedDetailBytes = 32;
/// What is kept of the name of the view when the words "not in the graph" follow it.
constexpr std::size_t kSharedHeadBytes = 14;
constexpr const char * kNotInGraphTail = " - not in the graph";

/// The second line of the entry of a topic. A topic that offers the `Writable` switch has less
/// width than one that does not, so its line is kept to one: a longer one is cut at its end, and
/// the words "not in the graph", which matter more than the name of the view, are kept.
std::string entry_detail(const ControlPanelListEntry & entry)
{
  const std::string detail = cut(entry.detail);
  if (!entry.can_write || entry.is_group || detail.size() <= kSharedDetailBytes) {
    return detail;
  }
  const std::string tail = kNotInGraphTail;
  if (detail.size() > tail.size() &&
    detail.compare(detail.size() - tail.size(), tail.size(), tail) == 0)
  {
    const std::string head = detail.substr(0, detail.size() - tail.size());
    return cut_bytes(head, kSharedHeadBytes) + tail;
  }
  return cut_bytes(detail, kSharedDetailBytes);
}

const std::string & empty_text()
{
  static const std::string kEmpty;
  return kEmpty;
}

/// What the operator reads for an entry: its name, else its key.
std::string name_of(const ControlPanelPanelEntry & entry)
{
  return cut(entry.name.empty() ? entry.key : entry.name);
}

/// "<topic> (<type>)", or the topic alone when the type is not known.
std::string topic_line(const std::string & name, const std::string & type)
{
  const std::string topic = cut(name);
  return type.empty() ? topic : topic + " (" + cut(type) + ")";
}

void add_leaf(std::vector<PatchEntry> & leaves, std::string path, UiValue value)
{
  leaves.push_back(PatchEntry{std::move(path), std::move(value)});
}

bool is_listed(const ControlPanelSnapshot & snapshot)
{
  return snapshot.connection != ConnectionState::Offline &&
         snapshot.connection != ConnectionState::Preview;
}

/// The panels the Panels tab lists: without a QarOS session none, never the standard Displays dock.
std::vector<const ControlPanelPanelEntry *> listed_panels(const ControlPanelSnapshot & snapshot)
{
  std::vector<const ControlPanelPanelEntry *> panels;
  if (!is_listed(snapshot)) {
    return panels;
  }
  for (const ControlPanelPanelEntry & entry : snapshot.panels) {
    if (!entry.key.empty() && entry.key != ar_control::kStandardDisplaysKey &&
      std::none_of(
        panels.begin(), panels.end(),
        [&entry](const ControlPanelPanelEntry * seen) {return seen->key == entry.key;}))
    {
      panels.push_back(&entry);
    }
  }
  return panels;
}

std::size_t panels_after_limit(const ControlPanelSnapshot & snapshot)
{
  const std::size_t count = listed_panels(snapshot).size();
  return std::min(count, kMaxListedPanels);
}

/// The tools RViz brings along, in the order of its default tool bar. A configuration lists the
/// tools its tool bar holds (the demo scenes hold Move Camera only), so the grid offers the others
/// as well: each has its help, and the three that pick have their AR mode.
const ControlPanelRvizToolEntry kStockTools[] = {
  {"rviz_default_plugins/Interact", "Interact"},
  {"rviz_default_plugins/MoveCamera", "Move Camera"},
  {"rviz_default_plugins/Select", "Select"},
  {"rviz_default_plugins/FocusCamera", "Focus Camera"},
  {"rviz_default_plugins/Measure", "Measure"},
  {"rviz_default_plugins/SetInitialPose", "2D Pose Estimate"},
  {"rviz_default_plugins/SetGoal", "2D Goal Pose"},
  {"rviz_default_plugins/PublishPoint", "Publish Point"},
};

/// Every tool the grid lists before the limit: the tool bar of RViz in its order, then the stock
/// tools that the bar does not hold. None without a QarOS session.
std::vector<ControlPanelRvizToolEntry> all_listed_tools(const ControlPanelSnapshot & snapshot)
{
  std::vector<ControlPanelRvizToolEntry> tools;
  if (!is_listed(snapshot)) {
    return tools;
  }
  tools = snapshot.rviz_tools;
  for (const ControlPanelRvizToolEntry & stock : kStockTools) {
    if (std::none_of(
        tools.begin(), tools.end(),
        [&stock](const ControlPanelRvizToolEntry & held) {return held.class_id == stock.class_id;}))
    {
      tools.push_back(stock);
    }
  }
  return tools;
}

/// The default name of the tool of a pick mode, for a tool bar that does not list it.
const char * default_tool_name(ArPickMode mode)
{
  switch (mode) {
    case ArPickMode::Point:
      return "Publish Point";
    case ArPickMode::NavGoal:
      return "2D Goal Pose";
    case ArPickMode::InitialPose:
      return "2D Pose Estimate";
    case ArPickMode::Off:
      break;
  }
  return "";
}

const ControlPanelRvizToolEntry * find_tool(
  const std::vector<ControlPanelRvizToolEntry> & tools, const std::string & class_id)
{
  for (const ControlPanelRvizToolEntry & tool : tools) {
    if (tool.class_id == class_id) {
      return &tool;
    }
  }
  return nullptr;
}

/// The standing explanation of a connection state, and the level it is shown in.
struct Standing
{
  const char * text;
  const char * level;
};

Standing standing_notice(ConnectionState state)
{
  switch (state) {
    case ConnectionState::Connecting:
      return {ar_control::kNoticeConnecting, "warning"};
    case ConnectionState::Paused:
      return {ar_control::kNoticePaused, "warning"};
    case ConnectionState::HubLost:
      return {ar_control::kNoticeHubLost, "warning"};
    case ConnectionState::Offline:
    case ConnectionState::Preview:
      return {ar_control::kNoticeNoLiveSession, "neutral"};
    case ConnectionState::Live:
      break;
  }
  return {"", "neutral"};
}

}  // namespace

const char * to_string(ConnectionState state)
{
  switch (state) {
    case ConnectionState::Offline:
      return "offline";
    case ConnectionState::Connecting:
      return "connecting";
    case ConnectionState::Live:
      return "live";
    case ConnectionState::Paused:
      return "paused";
    case ConnectionState::Preview:
      return "preview";
    case ConnectionState::HubLost:
      return "hub_lost";
  }
  return "offline";
}

const char * to_string(PanelArState state)
{
  switch (state) {
    case PanelArState::Off:
      return "off";
    case PanelArState::Starting:
      return "starting";
    case PanelArState::Streaming:
      return "streaming";
    case PanelArState::Hidden:
      return "hidden";
    case PanelArState::ClosedInAr:
      return "closed_in_ar";
  }
  return "off";
}

bool panel_state_is_on(PanelArState state)
{
  return state == PanelArState::Starting || state == PanelArState::Streaming;
}

namespace
{

/// What a caption says while picks are published without Confirm.
constexpr const char * kPublishesAtOnce = " - publishes at once";

/// The caption of the pick block, without the words of the auto-confirm (see pick_caption).
std::string pick_caption_text(const ControlPanelSnapshot & snapshot, bool for_strip)
{
  const bool armed = snapshot.pick_mode_other || snapshot.pick_mode != ArPickMode::Off;
  if (!armed) {
    return ar_control::kCaptionPickOff;
  }

  std::string text;
  if (snapshot.pick_pending) {
    text = "Waiting: " + (snapshot.pick_summary.empty() ? std::string("pick") :
        cut(snapshot.pick_summary)) + (for_strip ? "" : " - Confirm or Cancel");
  } else if (snapshot.pick_topic_dropped) {
    text = ar_control::kCaptionTopicDropped;
  } else if (!snapshot.pick_error.empty()) {
    text = "Refused: " + cut(snapshot.pick_error);
  } else if (snapshot.pick_mode_other) {
    text = "Armed on the desktop: " + (snapshot.pick_mode_other_name.empty() ?
        std::string("another mode") : cut(snapshot.pick_mode_other_name));
  } else if (snapshot.pick_mode == ArPickMode::Point) {
    text = "Point: aim and tap in the scene";
  } else if (snapshot.pick_mode == ArPickMode::NavGoal) {
    text = "Nav goal: press, drag to set the heading, release";
  } else {
    text = "Pose estimate: press, drag for the heading, release";
  }
  return text;
}

}  // namespace

std::string pick_caption(const ControlPanelSnapshot & snapshot, bool for_strip)
{
  std::string text = pick_caption_text(snapshot, for_strip);
  const bool armed = snapshot.pick_mode_other || snapshot.pick_mode != ArPickMode::Off;
  if (armed && snapshot.pick_auto_confirm) {
    text += kPublishesAtOnce;
  }
  return text;
}

std::string pick_tool_off_caption(const std::string & tool_name)
{
  return tool_name + " is off. Choose Armed, then aim in the scene.";
}

std::size_t pick_mode_slot(ArPickMode mode)
{
  return mode == ArPickMode::Off ? kPickModeSlots : static_cast<std::size_t>(mode) - 1;
}

bool pick_topics_of(
  const ControlPanelSnapshot & snapshot, ArPickMode mode, ControlPanelPickTopics & out)
{
  const std::size_t slot = pick_mode_slot(mode);
  if (slot < snapshot.pick_modes.size()) {
    const ControlPanelPickTopics & own = snapshot.pick_modes[slot];
    if (!own.topic.empty() || !own.options.empty()) {
      out = own;
      return true;
    }
  }
  if (mode != ArPickMode::Off && !snapshot.pick_mode_other && snapshot.pick_mode == mode &&
    !snapshot.pick_topic.empty())
  {
    out.topic = snapshot.pick_topic;
    out.type = snapshot.pick_type;
    out.options = snapshot.pick_topic_options;
    out.index = snapshot.pick_topic_index;
    return true;
  }
  return false;
}

PickNotice pick_notice(const ControlPanelSnapshot & snapshot, ArPickMode opened_mode)
{
  PickNotice notice;
  if (opened_mode == ArPickMode::Off) {
    return notice;
  }
  if (snapshot.pick_mode_other) {
    notice.show = true;
    notice.title = (snapshot.pick_mode_other_name.empty() ? std::string("Another mode") :
        title_cut(snapshot.pick_mode_other_name)) + " is armed on the desktop";
    notice.line = "The hand ray does not pick while it is armed.";
    notice.hint = "Choose Off at the top to end it.";
    return notice;
  }
  const ArPickMode armed = snapshot.pick_mode;
  if (armed == ArPickMode::Off || armed == opened_mode) {
    return notice;
  }
  const ControlPanelRvizToolEntry * armed_tool =
    find_tool(snapshot.rviz_tools, tool_class_for_pick_mode(armed));
  const std::string armed_name = title_cut(armed_tool != nullptr && !armed_tool->name.empty() ?
      armed_tool->name : std::string(default_tool_name(armed)));
  const ControlPanelRvizToolEntry * opened_tool =
    find_tool(snapshot.rviz_tools, tool_class_for_pick_mode(opened_mode));
  const std::string opened_name = title_cut(opened_tool != nullptr && !opened_tool->name.empty() ?
      opened_tool->name : std::string(default_tool_name(opened_mode)));
  ControlPanelPickTopics armed_topics;
  std::string topic = snapshot.pick_topic;
  if (topic.empty() && pick_topics_of(snapshot, armed, armed_topics)) {
    topic = armed_topics.topic;
  }
  const std::string where =
    topic.empty() ? std::string() : " to " + cut_left(topic, kNoticeTopicChars);

  notice.show = true;
  if (snapshot.pick_pending) {
    notice.title = armed_name + " waits for Confirm";
    notice.line = (snapshot.pick_summary.empty() ? std::string("pick") :
        cut(snapshot.pick_summary)) + where;
    notice.hint = "Press Confirm or Cancel at the top first.";
  } else {
    const char * what = armed == ArPickMode::Point ? "points" :
      armed == ArPickMode::NavGoal ? "goals" : "pose estimates";
    notice.title = armed_name + " is armed";
    notice.line = std::string("Your hand ray publishes ") + what + where + ".";
    notice.hint = "Choose Armed below to use " + opened_name + " instead.";
  }
  return notice;
}

PickTopicSwitchFacts pick_topic_switch_facts(
  const ControlPanelSnapshot & snapshot, const std::string & open_tool)
{
  PickTopicSwitchFacts facts;
  ArPickMode mode = ArPickMode::Off;
  if (!open_tool.empty() && pick_mode_for_tool(open_tool, mode)) {
    facts.tool_mode = mode;
  } else {
    mode = snapshot.pick_mode_other ? ArPickMode::Off : snapshot.pick_mode;
  }
  facts.armed_mode = snapshot.pick_mode;
  facts.armed_other = snapshot.pick_mode_other;
  facts.pick_pending = snapshot.pick_pending;
  ControlPanelPickTopics topics;
  if (mode != ArPickMode::Off && pick_topics_of(snapshot, mode, topics)) {
    facts.option_count = std::min(topics.options.size(), ar_control::kPickTopicSlots);
    facts.chosen_index = topics.index;
  }
  return facts;
}

std::string panel_slot_title(const ControlPanelPanelEntry & entry)
{
  return title_cut(name_of(entry));
}

std::string panel_slot_detail(const ControlPanelPanelEntry & entry)
{
  std::string detail = cut(entry.size_text);
  const char * state = entry.state == PanelArState::Starting ? "starting" :
    entry.state == PanelArState::ClosedInAr ? "closed in AR" : "";
  if (*state != '\0') {
    detail += detail.empty() ? std::string(state) : " - " + std::string(state);
  }
  return detail;
}

std::size_t listed_panel_count(const ControlPanelSnapshot & snapshot)
{
  return panels_after_limit(snapshot);
}

std::vector<ControlPanelRvizToolEntry> listed_tools(const ControlPanelSnapshot & snapshot)
{
  std::vector<ControlPanelRvizToolEntry> tools = all_listed_tools(snapshot);
  if (tools.size() > kMaxListedTools) {
    tools.resize(kMaxListedTools);
  }
  return tools;
}

std::size_t listed_tool_count(const ControlPanelSnapshot & snapshot)
{
  return std::min(all_listed_tools(snapshot).size(), kMaxListedTools);
}

std::string footer_text(
  std::size_t page, std::size_t per_page, std::size_t total, std::size_t beyond_limit)
{
  const std::size_t first = total == 0 ? 0 : page * per_page + 1;
  const std::size_t last = std::min(total, (page + 1) * per_page);
  std::string text = std::to_string(first) + "-" + std::to_string(last) + " of " +
    std::to_string(total);
  if (beyond_limit > 0) {
    text += " (" + std::to_string(beyond_limit) + " more on the desktop)";
  }
  return text;
}

void ArControlPanelState::remember(
  ControlList list, std::size_t slot, const std::string & key, Clock::time_point now)
{
  SlotMemory * memory = nullptr;
  switch (list) {
    case ControlList::Panels:
      memory = &panel_memory_[slot];
      break;
    case ControlList::Tools:
      memory = &tool_memory_[slot];
      break;
    case ControlList::Groups:
      memory = &group_memory_[slot];
      break;
    case ControlList::Entries:
      memory = &entry_memory_[slot];
      break;
  }
  if (memory->key != key) {
    // The first key of a slot is not a change: nothing was on screen before it.
    if (published_once_) {
      memory->changed_at = now;
    }
    memory->key = key;
  }
}

std::vector<PatchEntry> ArControlPanelState::update(
  const ControlPanelSnapshot & snapshot, const ArControlPanelView & view, Clock::time_point now)
{
  const bool listed = is_listed(snapshot);

  // --- The panels, the tools and the topics of the page on show of each list --------------------
  const std::vector<const ControlPanelPanelEntry *> all_panels = listed_panels(snapshot);
  const std::size_t panel_total = std::min(all_panels.size(), kMaxListedPanels);
  const std::size_t panels_beyond = all_panels.size() - panel_total;
  const std::size_t panel_page = clamp_page(view.panels_page, panel_total, kPanelsPerPage);

  const std::vector<ControlPanelRvizToolEntry> tools = all_listed_tools(snapshot);
  const std::size_t tool_total = std::min(tools.size(), kMaxListedTools);
  const std::size_t tools_beyond = tools.size() - tool_total;
  const std::size_t tool_page = clamp_page(view.tools_page, tool_total, kToolsPerPage);

  // The entries of the Topics tab belong to the level of the view: the groups of the first
  // level, or what stands inside the open group.
  const std::vector<ControlPanelListEntry> no_entries;
  const std::vector<ControlPanelListEntry> & entries = listed ? snapshot.topic_entries : no_entries;
  const bool at_groups = view.topics_at_groups();
  const std::size_t group_total = at_groups ? entries.size() : 0;
  const std::size_t group_page = clamp_page(view.groups_page, group_total, kGroupsPerPage);
  const std::size_t list_total = at_groups ? 0 : entries.size();
  const std::size_t list_page = clamp_page(view.list_page, list_total, kEntriesPerPage);

  for (std::size_t slot = 0; slot < ar_control::kPanelSlots; ++slot) {
    const std::size_t index = panel_page * kPanelsPerPage + slot;
    const ControlPanelPanelEntry * entry = index < panel_total ? all_panels[index] : nullptr;
    panel_keys_[slot] = entry != nullptr ? entry->key : std::string();
    panel_titles_[slot] = entry != nullptr ? name_of(*entry) : std::string();
    remember(ControlList::Panels, slot, panel_keys_[slot], now);
  }
  for (std::size_t slot = 0; slot < ar_control::kToolSlots; ++slot) {
    const std::size_t index = tool_page * kToolsPerPage + slot;
    const ControlPanelRvizToolEntry * entry =
      index < tool_total ? &tools[index] : nullptr;
    tool_ids_[slot] = entry != nullptr ? entry->class_id : std::string();
    tool_names_[slot] = entry != nullptr ? cut(entry->name.empty() ? entry->class_id : entry->name)
      : std::string();
    remember(ControlList::Tools, slot, tool_ids_[slot], now);
  }
  for (std::size_t slot = 0; slot < ar_control::kGroupSlots; ++slot) {
    const std::size_t index = group_page * kGroupsPerPage + slot;
    group_keys_[slot] = index < group_total ? entries[index].key : std::string();
    remember(ControlList::Groups, slot, group_keys_[slot], now);
  }
  for (std::size_t slot = 0; slot < ar_control::kListSlots; ++slot) {
    const std::size_t index = list_page * kEntriesPerPage + slot;
    entry_keys_[slot] = index < list_total ? entries[index].key : std::string();
    TopicWritableFacts facts;
    if (index < list_total && !entries[index].is_group) {
      facts.is_topic = true;
      facts.can_write = entries[index].can_write;
      facts.chosen = entries[index].on;
      facts.writable = entries[index].on && entries[index].writable;
    }
    entry_writable_[slot] = facts;
    remember(ControlList::Entries, slot, entry_keys_[slot], now);
  }

  // --- The pick ----------------------------------------------------------------------------------
  const bool armed = snapshot.pick_mode_other || snapshot.pick_mode != ArPickMode::Off;
  std::string caption = pick_caption(snapshot);
  // The strip is two lines of small text: when the picks publish at once, that is said at its
  // end, so it is the rest that gives way when the line is too long.
  std::string strip_caption = pick_caption_text(snapshot, true);
  if (armed && !snapshot.pick_mode_other) {
    const std::string class_id = tool_class_for_pick_mode(snapshot.pick_mode);
    const ControlPanelRvizToolEntry * tool = find_tool(snapshot.rviz_tools, class_id);
    const std::string name = tool != nullptr && !tool->name.empty() ?
      tool->name : std::string(default_tool_name(snapshot.pick_mode));
    strip_caption = name + " - " + strip_caption;
  }
  if (armed && snapshot.pick_auto_confirm) {
    const std::string suffix = kPublishesAtOnce;
    strip_caption = cut_bytes(strip_caption, kStripBytes - suffix.size()) + suffix;
  } else {
    strip_caption = cut_bytes(strip_caption, kStripBytes);
  }

  // --- The opened tool ---------------------------------------------------------------------------
  const ControlPanelRvizToolEntry * open_tool =
    listed && !view.open_tool.empty() ? find_tool(tools, view.open_tool) : nullptr;
  const ToolKind kind = open_tool != nullptr ? tool_kind_for(open_tool->class_id) : ToolKind::Help;
  ArPickMode tool_mode = ArPickMode::Off;
  const bool tool_has_mode =
    open_tool != nullptr && pick_mode_for_tool(open_tool->class_id, tool_mode);
  const bool tool_armed =
    tool_has_mode && !snapshot.pick_mode_other && snapshot.pick_mode == tool_mode;
  ToolView tool_view = view.tool_view;
  if (tool_view == ToolView::Controls && kind != ToolKind::Controls) {
    tool_view = view.last_help_view == ToolView::Controls ? ToolView::Text : view.last_help_view;
  }
  const std::string tool_name = open_tool != nullptr ?
    cut(open_tool->name.empty() ? open_tool->class_id : open_tool->name) : std::string();
  std::vector<std::string> help_lines;
  if (open_tool != nullptr) {
    help_lines = tool_help_text(open_tool->class_id, tool_name);
  }

  // The pick block of the page (caption, notice, topic switches) is the OPENED tool's: its own
  // caption, its own topics, and a notice while another mode is armed. With no pick tool open it
  // follows the armed mode, which is not on show.
  PickNotice notice_of_other;
  ControlPanelPickTopics block;
  bool block_found = false;
  bool block_armed = false;
  if (tool_has_mode) {
    if (!tool_armed) {
      caption = pick_tool_off_caption(tool_name);
    }
    notice_of_other = pick_notice(snapshot, tool_mode);
    block_found = pick_topics_of(snapshot, tool_mode, block);
    block_armed = tool_armed;
  } else if (armed) {
    block.topic = snapshot.pick_topic;
    block.type = snapshot.pick_type;
    block.options = snapshot.pick_topic_options;
    block.index = snapshot.pick_topic_index;
    block_found = true;
    block_armed = true;
  }

  // --- The footer --------------------------------------------------------------------------------
  std::size_t footer_page = 0;
  std::size_t footer_per_page = 1;
  std::size_t footer_total = 0;
  std::size_t footer_beyond = 0;
  bool footer_shown = false;
  if (listed) {
    if (view.tab == ControlTab::Panels) {
      footer_page = panel_page;
      footer_per_page = kPanelsPerPage;
      footer_total = panel_total;
      footer_beyond = panels_beyond;
      footer_shown = true;
    } else if (view.tab == ControlTab::Tools) {
      footer_page = tool_page;
      footer_per_page = kToolsPerPage;
      footer_total = tool_total;
      footer_beyond = tools_beyond;
      footer_shown = open_tool == nullptr;
    } else if (at_groups) {
      footer_page = group_page;
      footer_per_page = kGroupsPerPage;
      footer_total = group_total;
      footer_shown = true;
    } else {
      footer_page = list_page;
      footer_per_page = kEntriesPerPage;
      footer_total = list_total;
      footer_shown = true;
    }
  }
  const std::size_t footer_pages = page_count(footer_total, footer_per_page);
  const bool footer_show = footer_shown && (footer_pages > 1 || footer_beyond > 0);

  // --- The notice row ----------------------------------------------------------------------------
  bool notice_show = false;
  std::string notice_level = "neutral";
  std::string notice_text;
  if (!armed) {
    if (!snapshot.refusal.empty()) {
      notice_show = true;
      notice_level = "error";
      notice_text = "Refused: " + cut(snapshot.refusal);
    } else if (!snapshot.last_error.empty()) {
      notice_show = true;
      notice_level = "error";
      notice_text = cut(snapshot.last_error);
    } else {
      const Standing standing = standing_notice(snapshot.connection);
      notice_show = *standing.text != '\0';
      notice_level = standing.level;
      notice_text = standing.text;
    }
  }

  // --- Every path of the document, in document order ---------------------------------------------
  std::vector<PatchEntry> leaves;
  add_leaf(leaves, ar_control::kPathConnection, to_string(snapshot.connection));
  add_leaf(
    leaves, ar_control::kPathAnswer,
    snapshot.answer.empty() ? "Peers: " + std::to_string(snapshot.peers) : cut(snapshot.answer));
  add_leaf(leaves, ar_control::kPathNoticeShow, notice_show);
  add_leaf(leaves, ar_control::kPathNoticeLevel, notice_level);
  add_leaf(leaves, ar_control::kPathNoticeText, notice_text);
  add_leaf(leaves, ar_control::kPathViewTab, to_string(view.tab));
  add_leaf(leaves, ar_control::kPathViewToolsLevel, open_tool != nullptr ? "one" : "grid");
  add_leaf(leaves, ar_control::kPathViewToolView, to_string(tool_view));
  add_leaf(leaves, ar_control::kPathViewTopicsLevel, view.topics_level());
  add_leaf(leaves, ar_control::kPathViewTopicsFilter, to_string(view.filter));

  add_leaf(leaves, ar_control::kPathPickArmed, armed);
  add_leaf(leaves, ar_control::kPathPickPending, snapshot.pick_pending);
  add_leaf(leaves, ar_control::kPathPickAutoConfirm, snapshot.pick_auto_confirm);
  add_leaf(leaves, ar_control::kPathPickStripCaption, strip_caption);
  add_leaf(
    leaves, ar_control::kPathPickMode,
    snapshot.pick_mode_other ? "other" : to_string(snapshot.pick_mode));
  add_leaf(leaves, ar_control::kPathPickCaption, caption);
  add_leaf(leaves, ar_control::kPathPickOtherShow, notice_of_other.show);
  add_leaf(leaves, ar_control::kPathPickOtherTitle, notice_of_other.title);
  add_leaf(leaves, ar_control::kPathPickOtherLine, notice_of_other.line);
  add_leaf(leaves, ar_control::kPathPickOtherHint, notice_of_other.hint);
  // The topic block follows the pick mode, not the QarOS session: the picks of a preview go to
  // the same topics.
  const bool topic_shown = block_found && !block.topic.empty();
  add_leaf(
    leaves, ar_control::kPathPickTopic,
    topic_shown ? topic_line(block.topic, block.type) : std::string());
  // A switch names the topic in force, so the line is shown only while no switch can: the topic
  // is not among the offered switches, or there are none. The line then adds the type.
  const bool switch_holds_topic = topic_shown &&
    block.index < std::min(block.options.size(), ar_control::kPickTopicSlots);
  add_leaf(leaves, ar_control::kPathPickTopicShow, topic_shown && !switch_holds_topic);
  // A switch is on while its tool is armed with that topic: turning one on arms the tool.
  const std::vector<std::string> captions = switch_captions(block.options);
  for (std::size_t slot = 0; slot < ar_control::kPickTopicSlots; ++slot) {
    const bool used = topic_shown && slot < captions.size();
    add_leaf(leaves, ar_control::pick_topic_path(slot, "show"), used);
    add_leaf(
      leaves, ar_control::pick_topic_path(slot, "title"),
      used ? UiValue(captions[slot]) : UiValue());
    add_leaf(
      leaves, ar_control::pick_topic_path(slot, "on"),
      used && block_armed && slot == block.index);
  }
  // The topics that the switches do not hold are chosen on the desktop.
  const std::size_t more_topics = topic_shown &&
    block.options.size() > ar_control::kPickTopicSlots ?
    block.options.size() - ar_control::kPickTopicSlots : 0;
  add_leaf(
    leaves, ar_control::kPathMoreTopics,
    more_topics > 0 ? std::to_string(more_topics) : std::string());
  add_leaf(leaves, ar_control::kPathMoreTopicsShow, more_topics > 0);
  add_leaf(
    leaves, ar_control::kPathArCopySize,
    snapshot.ar_copy_size == "native" ? "native" : "enlarged");

  for (std::size_t slot = 0; slot < ar_control::kPanelSlots; ++slot) {
    const std::size_t index = panel_page * kPanelsPerPage + slot;
    const ControlPanelPanelEntry * entry = index < panel_total ? all_panels[index] : nullptr;
    add_leaf(leaves, ar_control::panel_path(slot, "show"), entry != nullptr);
    add_leaf(
      leaves, ar_control::panel_path(slot, "title"),
      entry != nullptr ? UiValue(panel_slot_title(*entry)) : UiValue());
    add_leaf(
      leaves, ar_control::panel_path(slot, "detail"),
      entry != nullptr ? UiValue(panel_slot_detail(*entry)) : UiValue());
    add_leaf(
      leaves, ar_control::panel_path(slot, "on"),
      entry != nullptr && panel_state_is_on(entry->state));
  }
  add_leaf(leaves, ar_control::kPathPanelsEmptyShow, listed && panel_total == 0);
  add_leaf(leaves, ar_control::kPathPanelsEmptyText, "No Qt panels");

  for (std::size_t slot = 0; slot < ar_control::kToolSlots; ++slot) {
    const std::size_t index = tool_page * kToolsPerPage + slot;
    const ControlPanelRvizToolEntry * entry =
      index < tool_total ? &tools[index] : nullptr;
    bool entry_armed = false;
    std::string detail;
    if (entry != nullptr) {
      ArPickMode mode = ArPickMode::Off;
      const ToolKind entry_kind = tool_kind_for(entry->class_id);
      entry_armed = pick_mode_for_tool(entry->class_id, mode) && !snapshot.pick_mode_other &&
        snapshot.pick_mode == mode;
      detail = entry_armed ? "ARMED" : entry_kind == ToolKind::Controls ? "controls" : "how to";
    }
    add_leaf(leaves, ar_control::tool_path(slot, "show"), entry != nullptr);
    add_leaf(
      leaves, ar_control::tool_path(slot, "title"),
      entry != nullptr ? UiValue(title_cut(tool_names_[slot])) : UiValue());
    add_leaf(
      leaves, ar_control::tool_path(slot, "detail"),
      entry != nullptr ? UiValue(detail) : UiValue());
    add_leaf(leaves, ar_control::tool_path(slot, "armed"), entry_armed);
  }
  add_leaf(leaves, ar_control::kPathToolsEmptyShow, listed && tools.empty());
  add_leaf(leaves, ar_control::kPathToolsEmptyText, "No tools in the RViz tool bar");

  add_leaf(leaves, ar_control::kPathToolName, tool_name);
  add_leaf(
    leaves, ar_control::kPathToolHasControls, open_tool != nullptr && kind == ToolKind::Controls);
  add_leaf(
    leaves, ar_control::kPathToolHelpOnly, open_tool != nullptr && kind != ToolKind::Controls);
  add_leaf(leaves, ar_control::kPathToolArmed, tool_armed ? "armed" : "off");
  add_leaf(
    leaves, ar_control::kPathToolAnim,
    open_tool != nullptr ? tool_animation_id_for(open_tool->class_id) : std::string());
  for (std::size_t line = 0; line < ar_control::kHelpLines; ++line) {
    const bool has_line = line < help_lines.size();
    add_leaf(
      leaves, ar_control::help_path('l', line), has_line ? UiValue(help_lines[line]) : UiValue());
    add_leaf(leaves, ar_control::help_path('s', line), has_line);
  }

  add_leaf(leaves, ar_control::kPathTfOn, snapshot.tf_on);
  add_leaf(leaves, ar_control::kPathTopicsPanelOn, snapshot.topics_panel_shown);
  const std::size_t chosen = snapshot.topics_tab_count + snapshot.topics_popped;
  add_leaf(
    leaves, ar_control::kPathTopicsPanelDetail,
    std::to_string(chosen) + (chosen == 1 ? " topic, " : " topics, ") +
    std::to_string(snapshot.topics_popped) + " popped out");
  const bool topics_empty = listed && at_groups && entries.empty();
  std::string empty_line;
  std::string empty_detail;
  if (view.filter == TopicsFilter::Chosen) {
    empty_line = "No topics chosen yet";
    empty_detail = "Open a group and switch a topic on";
  } else if (view.filter == TopicsFilter::WithView) {
    empty_line = "No topic has a view of its own: choose All";
  } else {
    empty_line = "No topics in the ROS graph yet";
  }
  add_leaf(leaves, ar_control::kPathTopicsEmptyShow, topics_empty);
  add_leaf(leaves, ar_control::kPathTopicsEmptyText, empty_line);
  add_leaf(leaves, ar_control::kPathTopicsEmptyDetail, empty_detail);

  for (std::size_t slot = 0; slot < ar_control::kGroupSlots; ++slot) {
    const std::size_t index = group_page * kGroupsPerPage + slot;
    const ControlPanelListEntry * entry = index < group_total ? &entries[index] : nullptr;
    add_leaf(leaves, ar_control::group_path(slot, "show"), entry != nullptr);
    add_leaf(
      leaves, ar_control::group_path(slot, "title"),
      entry != nullptr ? UiValue(cut(entry->title)) : UiValue());
    add_leaf(
      leaves, ar_control::group_path(slot, "detail"),
      entry != nullptr ? UiValue(cut(entry->detail)) : UiValue());
  }
  add_leaf(
    leaves, ar_control::kPathListHeading,
    at_groups ? std::string() : cut(snapshot.topic_heading));
  for (std::size_t slot = 0; slot < ar_control::kListSlots; ++slot) {
    const std::size_t index = list_page * kEntriesPerPage + slot;
    const ControlPanelListEntry * entry = index < list_total ? &entries[index] : nullptr;
    const bool is_topic = entry != nullptr && !entry->is_group;
    const bool can_write = is_topic && entry->can_write;
    add_leaf(leaves, ar_control::list_path(slot, "show"), entry != nullptr);
    add_leaf(leaves, ar_control::list_path(slot, "is_group"), entry != nullptr && entry->is_group);
    add_leaf(leaves, ar_control::list_path(slot, "is_topic"), is_topic);
    add_leaf(
      leaves, ar_control::list_path(slot, "title"),
      entry != nullptr ? UiValue(cut(entry->title)) : UiValue());
    add_leaf(
      leaves, ar_control::list_path(slot, "detail"),
      entry != nullptr ? UiValue(entry_detail(*entry)) : UiValue());
    add_leaf(leaves, ar_control::list_path(slot, "on"), entry != nullptr && entry->on);
    add_leaf(leaves, ar_control::list_path(slot, "can_write"), can_write);
    // The switch reads on only for a topic that is in the panel with its writable view.
    add_leaf(
      leaves, ar_control::list_path(slot, "writable"), can_write && entry->on && entry->writable);
  }

  add_leaf(leaves, ar_control::kPathFooterShow, footer_show);
  add_leaf(
    leaves, ar_control::kPathFooterText,
    footer_show ? footer_text(footer_page, footer_per_page, footer_total, footer_beyond) :
    std::string());
  add_leaf(leaves, ar_control::kPathFooterPrevOn, footer_show && footer_page > 0);
  add_leaf(leaves, ar_control::kPathFooterNextOn, footer_show && footer_page + 1 < footer_pages);

  // The new document, and the leaves whose value differs from the document of the last call.
  UiValue next = UiValue::object();
  std::vector<PatchEntry> changed;
  for (PatchEntry & leaf : leaves) {
    qar_ui_model::FieldPath path;
    std::string error;
    if (!qar_ui_model::FieldPath::parse(leaf.path, path, error)) {
      continue;
    }
    const UiValue * previous =
      published_once_ ? qar_ui_model::get_path(document_, path) : nullptr;
    if (previous == nullptr || *previous != leaf.value) {
      changed.push_back(leaf);
    }
    qar_ui_model::set_path(next, path, std::move(leaf.value), error);
  }
  document_ = std::move(next);
  published_once_ = true;
  return changed;
}

std::vector<PatchEntry> ArControlPanelState::resync_patch() const
{
  std::vector<PatchEntry> patch;
  if (published_once_) {
    patch.push_back(PatchEntry{std::string(), document_});
  }
  return patch;
}

const std::string & ArControlPanelState::panel_key(std::size_t slot) const
{
  return slot < panel_keys_.size() ? panel_keys_[slot] : empty_text();
}

const std::string & ArControlPanelState::panel_title(std::size_t slot) const
{
  return slot < panel_titles_.size() ? panel_titles_[slot] : empty_text();
}

const std::string & ArControlPanelState::tool_class_id(std::size_t slot) const
{
  return slot < tool_ids_.size() ? tool_ids_[slot] : empty_text();
}

const std::string & ArControlPanelState::tool_name(std::size_t slot) const
{
  return slot < tool_names_.size() ? tool_names_[slot] : empty_text();
}

const std::string & ArControlPanelState::group_key(std::size_t slot) const
{
  return slot < group_keys_.size() ? group_keys_[slot] : empty_text();
}

const std::string & ArControlPanelState::entry_key(std::size_t slot) const
{
  return slot < entry_keys_.size() ? entry_keys_[slot] : empty_text();
}

TopicWritableFacts ArControlPanelState::topic_writable_facts(std::size_t slot) const
{
  return slot < entry_writable_.size() ? entry_writable_[slot] : TopicWritableFacts{};
}

const std::string & ArControlPanelState::tool_panel_id(std::size_t) const
{
  return empty_text();
}

const std::string & ArControlPanelState::tool_title(std::size_t) const
{
  return empty_text();
}

bool ArControlPanelState::slot_changed_within(
  ControlList list, std::size_t slot, Clock::time_point now, std::chrono::milliseconds window) const
{
  const SlotMemory * memory = nullptr;
  switch (list) {
    case ControlList::Panels:
      memory = slot < panel_memory_.size() ? &panel_memory_[slot] : nullptr;
      break;
    case ControlList::Tools:
      memory = slot < tool_memory_.size() ? &tool_memory_[slot] : nullptr;
      break;
    case ControlList::Groups:
      memory = slot < group_memory_.size() ? &group_memory_[slot] : nullptr;
      break;
    case ControlList::Entries:
      memory = slot < entry_memory_.size() ? &entry_memory_[slot] : nullptr;
      break;
  }
  return memory != nullptr && memory->changed_at.has_value() &&
         now - *memory->changed_at < window;
}

}  // namespace qar_rviz_streaming
