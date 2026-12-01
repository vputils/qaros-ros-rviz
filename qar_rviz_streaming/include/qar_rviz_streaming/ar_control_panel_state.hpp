// Copyright 2026 QuaternAR
// SPDX-License-Identifier: MIT

#ifndef QAR_RVIZ_STREAMING__AR_CONTROL_PANEL_STATE_HPP_
#define QAR_RVIZ_STREAMING__AR_CONTROL_PANEL_STATE_HPP_

/// @file ar_control_panel_state.hpp
/// @brief What the AR control page shows: a snapshot of the desktop state and the view of one
/// person -> the data document of the page -> only the paths that changed. Pure: no GUI toolkit,
/// no ROS client library, no session.
///
/// ## Slots and pages
///
/// A list of the page is a fixed number of slots: ten panels, twelve tools, eight groups, five
/// topics (ar_control_panel_model.hpp). The view says which page of each list is on show, and
/// slot i of page p holds entry p * N + i of the list, in list order. A page index beyond the
/// list is read as the last page that exists. A slot that is not filled is hidden. Because a
/// list can change under a person who is aiming, the state remembers for every slot the key it
/// held and when that key changed; @ref slot_changed_within tells the host to refuse a press on
/// a slot whose content changed in the last half second.
///
/// ## Not on the page
///
/// The standard Displays dock of RViz (@ref ar_control::kStandardDisplaysKey) is left out of the
/// panels: the page shows no switch for it and the footer does not count it. Its AR copy, the
/// hidden Displays panel, is listed under a key of its own. The desktop's own list of panels is
/// not changed by this.
///
/// ## Without a QarOS session
///
/// The switches act on QarOS. While the connection is @ref ConnectionState::Offline or
/// @ref ConnectionState::Preview there is nothing for them to act on, so the state fills no
/// slot of any list and shows no footer; the notice row says why. When the connection is live
/// again the entries take their slots again.
///
/// ## The document
///
/// | Path | Value |
/// |---|---|
/// | `status.connection` | the words of @ref ConnectionState |
/// | `status.answer` | the answer to the last command, else "Peers: <n>" |
/// | `notice.show`, `notice.level` | shown (hidden while a pick is armed), and its level |
/// | `notice.text` | a refusal, the last error or the standing text of the connection |
/// | `view.tab`, `view.tools_level`, `view.tool_view` | the view: tab and Tools |
/// | `view.topics_level`, `view.topics_filter` | the view: Topics |
/// | `pick.armed`, `pick.pending`, `pick.strip_caption` | the pick strip |
/// | `pick.auto_confirm` | picks are published at once: the `Auto-confirm` switch |
/// | `pick.mode` | "off", "point", "nav_goal", "initial_pose" or "other" |
/// | `pick.caption` | the caption of the opened tool; see @ref pick_caption |
/// | `pick.other_show`, `.other_title`, `.other_line`, `.other_hint` | @ref pick_notice |
/// | `pick.topic`, `pick.topic_show` | "<topic> (<type>)" of that mode, shown if no switch has it |
/// | `pick.topics.s<n>.show` / `.title` / `.on` | a switch of that mode; on = tool armed with it |
/// | `more.topics`, `more.topics_show` | the topics of that mode that no switch holds |
/// | `settings.ar_copy_size` | "enlarged" or "native": the size of the AR copies of Qt panels |
/// | `panels.s<n>.show` / `.title` / `.detail` / `.on` | a slot: shown, name, size and state, on |
/// | `panels.empty_show`, `panels.empty_text` | the empty list |
/// | `tools.s<n>.show` / `.title` / `.detail` / `.armed` | a tool button: shown, name, kind |
/// | `tools.empty_show`, `tools.empty_text` | the empty list |
/// | `tool.name` / `.has_controls` / `.help_only` / `.armed` / `.anim` | the opened tool |
/// | `help.l<i>`, `help.s<i>` | the lines of the help text and whether each is shown |
/// | `topics.tf_on` / `.panel_on` / `.panel_detail` | the TF switch and the Topics panel switch |
/// | `topics.empty_show` / `.empty_text` / `.empty_detail` | the empty list of the Topics tab |
/// | `groups.s<n>.show` / `.title` / `.detail` | a group button |
/// | `list.heading` | the heading of the entries inside a group |
/// | `list.s<i>.show` / `.is_group` / `.is_topic` / `.title` / `.detail` / `.on` | an entry |
/// | `list.s<i>.can_write` / `.writable` | a topic: its `Writable` switch is shown, and on |
/// | `footer.show` / `.text` / `.prev_on` / `.next_on` | the pager of the list on show |

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "qar_ui_model/ui_protocol.hpp"
#include "qar_ui_model/ui_value.hpp"

#include "qar_rviz_streaming/ar_control_panel_model.hpp"
#include "qar_rviz_streaming/ar_control_panel_router.hpp"
#include "qar_rviz_streaming/ar_control_panel_view.hpp"
#include "qar_rviz_streaming/ar_tool_help.hpp"

namespace qar_rviz_streaming
{

enum class ConnectionState : std::uint8_t
{
  Offline = 0, Connecting, Live, Paused, Preview,
  HubLost  ///< the QAROS Hub is gone or not reachable and RViz joins it again
};
/// "offline", "connecting", "live", "paused", "preview", "hub_lost"
const char * to_string(ConnectionState state);

/// Where a panel of the desktop stands as an AR panel.
enum class PanelArState : std::uint8_t
{
  Off = 0,     ///< not streamed, or only a closed-window notice
  Starting,    ///< streamed, no frame sent yet
  Streaming,   ///< streamed and sending frames
  Hidden,      ///< streamed, but hidden in AR
  ClosedInAr   ///< the operator closed its AR panel
};
/// "off", "starting", "streaming", "hidden", "closed_in_ar"
const char * to_string(PanelArState state);
/// True for Starting and Streaming: the states in which the panel's switch reads "on".
bool panel_state_is_on(PanelArState state);

struct ControlPanelPanelEntry
{
  std::string key;   ///< the stable key of the panel (the key of the desktop's list)
  std::string name;  ///< what the operator knows it as
  PanelArState state{};
  /// The size of its AR copy as the caption names it ("2x", "1.5x" or "native"); empty for a
  /// panel whose copy is not scaled (video).
  std::string size_text;
};

/// An AR tool (an exposed topic, service or action with a web page of its own). The page lists
/// none of them any more: they are the tabs of the Topics panel. The host fills them until it
/// stops using them.
struct ControlPanelToolEntry
{
  std::string panel_id;  ///< the stable id of the tool's panel
  std::string name;
  bool in_ar = false;    ///< its AR panel exists (shown or hidden)
  bool on = false;       ///< its AR panel is shown in AR: the state of the tool's switch
};

/// A tool of RViz's tool bar.
struct ControlPanelRvizToolEntry
{
  std::string class_id;  ///< "rviz_default_plugins/SetGoal"
  std::string name;      ///< "2D Goal Pose"
};

/// One line of the Topics tab: a group of topics or a topic.
struct ControlPanelListEntry
{
  std::string key;     ///< the group path or the topic name; what the commands act on
  std::string title;   ///< what the button or the switch says
  std::string detail;  ///< the second line of a topic ("Odometry - odometry view")
  bool is_group = false;
  bool on = false;     ///< a topic: it is in the Topics panel
  /// A topic: its type has a writable view, so the entry offers the `Writable` switch.
  bool can_write = false;
  /// A topic: it is in the Topics panel with its writable view (the switch reads on).
  bool writable = false;
};

/// The topics one pick mode publishes to, as its tool's page shows them.
struct ControlPanelPickTopics
{
  std::string topic;                   ///< the topic in force; empty = none
  std::string type;                    ///< its message type, short ("PoseStamped")
  std::vector<std::string> options;    ///< the topics offered, the first of them first
  std::size_t index = 0;               ///< the index in options of the topic in force
};

/// Everything the page shows, gathered by the host.
struct ControlPanelSnapshot
{
  ConnectionState connection = ConnectionState::Offline;
  std::uint32_t peers = 0;
  std::string last_error;              ///< empty = none
  std::string answer;                  ///< the answer to the last command; empty = none
  std::string refusal;                 ///< why the last command was refused; empty = none
  ArPickMode pick_mode = ArPickMode::Off;
  bool pick_mode_other = false;        ///< the desktop armed a mode the page does not offer
  std::string pick_mode_other_name;    ///< e.g. "area (circle)"
  bool pick_pending = false;
  /// A pick is published at once, without Confirm: the setting "AR Pick Auto Confirm" as it is in
  /// force (the controller of the picks holds it). The `Auto-confirm` switch shows it.
  bool pick_auto_confirm = false;
  std::string pick_summary;            ///< the summary line of the pick status
  std::string pick_error;              ///< the last refusal of the pick status
  /// The topic of the ARMED mode, with its type and its options: what the notice of another tool
  /// names, and what the page of the armed tool shows when the host fills no entry of
  /// @ref pick_modes.
  std::string pick_topic;              ///< the topic the armed mode publishes to; empty = none
  std::string pick_type;               ///< its message type, short ("PoseStamped")
  std::vector<std::string> pick_topic_options;  ///< the topics offered, the first of them first
  std::size_t pick_topic_index = 0;    ///< the index in pick_topic_options of the topic in force
  /// The topics of every mode that has a tool with controls, indexed by pick_mode_slot(): Point,
  /// NavGoal, InitialPose. The page of a tool shows ITS mode's topics, armed or not. An empty
  /// entry (no topic, no option) means the host did not fill it.
  std::array<ControlPanelPickTopics, 3> pick_modes{};
  bool pick_topic_dropped = false;     ///< a topic change dropped the waiting pick
  std::string ar_copy_size = "enlarged";  ///< "enlarged" or "native": the setting in force
  std::vector<ControlPanelPanelEntry> panels;  ///< the desktop's list, in its order
  std::vector<ControlPanelToolEntry> tools;    ///< the AR tools, in their order (not on the page)
  std::vector<ControlPanelRvizToolEntry> rviz_tools;  ///< RViz's tool bar, in its order

  /// The entries of the Topics tab for the level of the view that is being updated: the groups
  /// of the first level, or what stands inside the open group. The caller fills them for each
  /// view (the chooser, ar_topic_chooser.hpp); the state only pages them.
  std::vector<ControlPanelListEntry> topic_entries;
  std::string topic_heading;           ///< inside a group: "/robot1 (31)"
  std::size_t topics_in_graph = 0;     ///< the topics of the ROS graph, for the empty texts
  bool topics_panel_shown = false;
  std::size_t topics_tab_count = 0;    ///< the topics in the strip of the Topics panel
  std::size_t topics_popped = 0;       ///< the topics popped out into panels of their own
  bool tf_on = false;
};

/// @brief The caption of the pick block:
///
///  * a pick waits for Confirm: "Waiting: <summary> - Confirm or Cancel";
///  * a topic change dropped the waiting pick: "Topic changed: the waiting pick was dropped";
///  * the last pick was refused: "Refused: <error>";
///  * the desktop armed a mode of its own: "Armed on the desktop: <mode>";
///  * Off: "Choose Armed, then aim in the scene";
///  * Point: "Point: aim and tap in the scene";
///  * Nav goal: "Nav goal: press, drag to set the heading, release";
///  * Initial pose: "Pose estimate: press, drag for the heading, release".
///
/// While a mode is armed and the picks are published without confirming (the `Auto-confirm`
/// switch, or the desktop's own box), " - publishes at once" is added. Texts that come from the
/// desktop are cut to 200 bytes.
///
/// With @p for_strip the waiting pick reads "Waiting: <summary>" alone: the Confirm and Cancel
/// buttons stand next to the strip's caption.
std::string pick_caption(const ControlPanelSnapshot & snapshot, bool for_strip = false);

/// "<tool> is off. Choose Armed, then aim in the scene." The caption of the page of a pick tool
/// that is not armed.
std::string pick_tool_off_caption(const std::string & tool_name);

/// The index of @p mode in ControlPanelSnapshot::pick_modes; 3 (none) for Off.
std::size_t pick_mode_slot(ArPickMode mode);

/// The topics of @p mode: its entry of ControlPanelSnapshot::pick_modes, else, for the armed mode,
/// the topic fields of the snapshot; false (and @p out unchanged) when the snapshot holds none.
bool pick_topics_of(
  const ControlPanelSnapshot & snapshot, ArPickMode mode, ControlPanelPickTopics & out);

/// The notice at the top of the page of a pick tool while ANOTHER mode is armed.
struct PickNotice
{
  bool show = false;
  std::string title;  ///< "<tool> is armed" and the two other states named below
  std::string line;   ///< what the hand ray does and where it publishes
  std::string hint;   ///< what to do
};

/// @brief The notice for the page of the tool of @p opened_mode (Off = no pick tool is open).
///
///  * another pick tool is armed: "<A> is armed" / "Your hand ray publishes <what> to <topic>." /
///    "Choose Armed below to use <T> instead.";
///  * another pick tool holds a pick: "<A> waits for Confirm" / "<summary> to <topic>" /
///    "Press Confirm or Cancel at the top first.";
///  * the desktop armed a mode the page does not offer: "<name> is armed on the desktop" /
///    "The hand ray does not pick while it is armed." / "Choose Off at the top to end it.";
///  * this tool armed, nothing armed, or no pick tool open: not shown.
/// The topic is cut at its left to 28 characters.
PickNotice pick_notice(const ControlPanelSnapshot & snapshot, ArPickMode opened_mode);

/// The facts of @ref plan_pick_topic_switch for a press on a page whose open tool is
/// @p open_tool (a class id, empty = none), judged on @p snapshot.
PickTopicSwitchFacts pick_topic_switch_facts(
  const ControlPanelSnapshot & snapshot, const std::string & open_tool);

/// The caption of a panel slot: the name, cut at 20 characters with "...".
std::string panel_slot_title(const ControlPanelPanelEntry & entry);
/// The second line of a panel slot: the size of its AR copy ("2x", "native"), then "starting" or
/// "closed in AR", joined by " - "; empty when it has none.
std::string panel_slot_detail(const ControlPanelPanelEntry & entry);

/// The most the page lists: more panels or tools are counted in the footer ("(3 more on the
/// desktop)").
constexpr std::size_t kMaxListedPanels = 40;
constexpr std::size_t kMaxListedTools = 24;

/// How many panels the Panels tab lists for @p snapshot: none without a QarOS session, the
/// standard Displays dock left out, at most @ref kMaxListedPanels.
std::size_t listed_panel_count(const ControlPanelSnapshot & snapshot);
/// The tools the grid lists: none without a QarOS session; else RViz's tool bar in its order, then
/// the stock tools of RViz (Interact, Move Camera, Select, Focus Camera, Measure, 2D Pose
/// Estimate, 2D Goal Pose, Publish Point) that the bar does not hold, at most @ref kMaxListedTools.
std::vector<ControlPanelRvizToolEntry> listed_tools(const ControlPanelSnapshot & snapshot);
/// How many tools the grid lists: the size of @ref listed_tools.
std::size_t listed_tool_count(const ControlPanelSnapshot & snapshot);

/// The words of the footer: "1-10 of 16", or "1-10 of 40 (3 more on the desktop)".
std::string footer_text(
  std::size_t page, std::size_t per_page, std::size_t total, std::size_t beyond_limit);

/// @brief The slots and the document of one page. Use a new object (or assign a default one)
/// when the page's session is created again, so that the next update publishes every path.
///
/// ## A page changes its own copy first
///
/// When the operator taps a switch or a choice, the page writes the new value into its own copy
/// of the document at once and then sends the control event. If the host refuses the event, or
/// the panel does not reach the state that was asked for, the snapshot still says what it said
/// before, so @ref update has nothing to publish and the page would go on showing a value that
/// is not true. After such a command the host sends @ref resync_patch.
class ArControlPanelState
{
public:
  using Clock = std::chrono::steady_clock;

  /// @brief Takes the snapshot and the view into the slots and the document and returns the
  /// paths whose value changed since the last call; the first call returns every path. The host
  /// sends the result as one data frame.
  std::vector<qar_ui_model::PatchEntry> update(
    const ControlPanelSnapshot & snapshot, const ArControlPanelView & view, Clock::time_point now);

  /// @brief The page of the default view, at the time of the call.
  std::vector<qar_ui_model::PatchEntry> update(const ControlPanelSnapshot & snapshot)
  {
    return update(snapshot, ArControlPanelView{}, Clock::now());
  }

  /// @brief One entry with the empty path, which replaces the page's whole document with the
  /// current one; empty before the first update.
  std::vector<qar_ui_model::PatchEntry> resync_patch() const;

  /// The key of the panel in @p slot of the page on show; empty = free (also for a slot beyond
  /// the last).
  const std::string & panel_key(std::size_t slot) const;
  /// The plain name of the panel in @p slot, for the texts of answers; empty = free.
  const std::string & panel_title(std::size_t slot) const;
  /// The class id of the tool in @p slot of the grid; empty = free.
  const std::string & tool_class_id(std::size_t slot) const;
  /// The plain name of the tool in @p slot; empty = free.
  const std::string & tool_name(std::size_t slot) const;
  /// The key of the group in @p slot of the groups; empty = free.
  const std::string & group_key(std::size_t slot) const;
  /// The key of the group or topic in @p slot of the entries inside a group; empty = free.
  const std::string & entry_key(std::size_t slot) const;
  /// What the entry in @p slot of the entries inside a group was at the last update, as the plan of
  /// a press on its `Writable` switch needs it (@ref plan_topic_writable); all false for a free
  /// slot, a group and a slot beyond the last.
  TopicWritableFacts topic_writable_facts(std::size_t slot) const;

  /// The AR tools have no slots on the page any more; these return the empty text.
  const std::string & tool_panel_id(std::size_t slot) const;
  const std::string & tool_title(std::size_t slot) const;

  /// @brief True when the key that @p slot of @p list holds changed less than @p window before
  /// @p now (a press that was aimed at the old content must not act on the new one). A slot
  /// that never changed since the first update, or that is free, is not "changed".
  bool slot_changed_within(
    ControlList list, std::size_t slot, Clock::time_point now,
    std::chrono::milliseconds window = std::chrono::milliseconds(500)) const;

  /// The document as of the last update; null before the first.
  const qar_ui_model::UiValue & document() const { return document_; }

private:
  struct SlotMemory
  {
    std::string key;
    std::optional<Clock::time_point> changed_at;  ///< empty until the key changed once
  };

  void remember(ControlList list, std::size_t slot, const std::string & key, Clock::time_point now);

  std::array<std::string, ar_control::kPanelSlots> panel_keys_{};
  std::array<std::string, ar_control::kPanelSlots> panel_titles_{};
  std::array<std::string, ar_control::kToolSlots> tool_ids_{};
  std::array<std::string, ar_control::kToolSlots> tool_names_{};
  std::array<std::string, ar_control::kGroupSlots> group_keys_{};
  std::array<std::string, ar_control::kListSlots> entry_keys_{};
  std::array<TopicWritableFacts, ar_control::kListSlots> entry_writable_{};
  std::array<SlotMemory, ar_control::kPanelSlots> panel_memory_{};
  std::array<SlotMemory, ar_control::kToolSlots> tool_memory_{};
  std::array<SlotMemory, ar_control::kGroupSlots> group_memory_{};
  std::array<SlotMemory, ar_control::kListSlots> entry_memory_{};
  qar_ui_model::UiValue document_;
  bool published_once_ = false;
};

}  // namespace qar_rviz_streaming

#endif  // QAR_RVIZ_STREAMING__AR_CONTROL_PANEL_STATE_HPP_
