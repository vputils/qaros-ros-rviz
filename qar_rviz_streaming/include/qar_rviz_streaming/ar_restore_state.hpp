// Copyright 2026 QuaternAR
// SPDX-License-Identifier: MIT

#ifndef QAR_RVIZ_STREAMING__AR_RESTORE_STATE_HPP_
#define QAR_RVIZ_STREAMING__AR_RESTORE_STATE_HPP_

/// @file ar_restore_state.hpp
/// @brief What the panel keeps in the RViz configuration about the AR side of its work, and what
/// it restores from it: which AR panels are on, the size choices, the AR tools with their place in
/// the tab strip of the Topics panel or in a pop-out slot, the layout of that panel and the watched
/// topics. Standard library and the plugin's pure headers only.
///
/// ## The record
///
/// The configuration of the panel has a map "AR State":
///
/// @code
/// AR State:
///   Version: 2
///   Panels:
///     - Key: dock:Views
///       On: true
///       Size: native
///   Tools:
///     - Kind: topic
///       Name: /cmd_vel
///       Type: geometry_msgs/msg/Twist
///       Writable: true
///       Shown: true
///       Tab: 0
///       Auto Send: false
///     - Kind: topic
///       Name: /scan
///       Type: sensor_msgs/msg/LaserScan
///       Pop Out: 2
///   Layout:
///     - Topics Shown: true
///       Active Tab: topic:/cmd_vel
///       Main Tab: topics
///       Topics Filter: all
///       Help View: text
///       TF On: false
///   Watched Topics:
///     - Name: /scan
///       Type: sensor_msgs/msg/LaserScan
/// @endcode
///
/// A record that cannot be read is skipped with one warning and the rest is used. Nothing of the
/// pick (its mode, its confirmation, a waiting pick) and nothing of the selected tab of the
/// desktop is part of the record: a field of that name is not known and is ignored.
///
/// ## The tab strip and the pop-outs
///
/// A tool is a tab of the Topics panel. `Tab` is its 0-based position in the strip (absent: it
/// follows the tabs that have a position, in record order), `Pop Out` the ring slot 1 to 12 that
/// holds it as its own panel (absent: it is in the strip), `Shown` false a hidden tab, `Auto Send`
/// the switch of a page that sends a message by itself (absent: the global setting). The list
/// `Layout` has one record: the Topics panel shown or hidden, the active tab as `<kind>:<name>` or
/// `tf`, the words that seed every control page (`Main Tab`, `Topics Filter`, `Help View`), the TF
/// tree (`TF On`, its place as `TF Tab` or `TF Pop Out`, `TF Mode`, `TF List`, `TF Rotation`, the
/// frames `TF A` and `TF B`) and the places that differ from the circle slots (`Topics Place`,
/// `Ring 1 Place` to `Ring 4 Place`, each `<azimuth deg> <top below eyes m> <radius m>`; a pop-out
/// in a later slot has no saved place).
///
/// A record of version 1 has none of this: its tools become the tabs of the strip in record order,
/// and the Topics panel is shown when at least one tool was shown; nothing is popped out and the
/// TF tree is off. A record of a newer version is read for the fields that are known.
///
/// ## The tree
///
/// The configuration tree of RViz is not linked into the tests. @ref ConfigNode is a plain copy
/// of the part of it that the record needs; the plugin converts between the two and this unit
/// reads and writes the copy.

#include <array>
#include <cstddef>
#include <functional>
#include <map>
#include <optional>
#include <string>
#include <vector>

#include "qar_rviz_streaming/ar_copy_scale.hpp"
#include "qar_rviz_streaming/ar_ros_entity.hpp"

namespace qar_rviz_streaming
{

/// The version of the record that this plugin writes.
constexpr int kArStateVersion = 2;
/// The pop-out slots of the ring, one for every tab of the Topics panel: `Pop Out` is one of
/// 1 .. kArRingSlots.
constexpr int kArRingSlots = 12;
/// The ring slots that have a circle slot, and with it a place the record can hold (`Ring 1 Place`
/// to `Ring 4 Place`). A pop-out in a later slot stands where the ring puts it.
constexpr int kArRingPlaces = 4;
/// The key of the record in the configuration of the panel.
constexpr const char * kArStateKey = "AR State";
/// The key of the copy of RViz's Displays panel (the key the stream manager uses for it).
constexpr const char * kArStateDisplaysKey = "hidden:Displays";
/// The most records one list is read from; further records are ignored with one warning.
constexpr std::size_t kArStateMaxRecords = 256;

/// One element of a list, as text.
using ConfigRecord = std::map<std::string, std::string>;

/// The record as text, the way it stands in the configuration tree.
struct ArStateText
{
  std::string version;                ///< empty when the record has no Version
  std::vector<ConfigRecord> panels;   ///< "Panels"
  std::vector<ConfigRecord> tools;    ///< "Tools"
  std::vector<ConfigRecord> watched;  ///< "Watched Topics"
  std::vector<ConfigRecord> layout;   ///< "Layout": one record
};

/// One AR panel of the record.
struct ArPanelState
{
  std::string key;                    ///< the key of the panel in the stream manager
  bool on = false;                    ///< it was streamed and shown in AR
  std::optional<ArCopySize> size;     ///< its own size choice; none = the global choice
};

/// One AR tool of the record.
struct ArToolState
{
  RosEntityKind kind = RosEntityKind::Topic;
  std::string name;
  std::string type;
  bool writable = false;  ///< a topic tool offers a publish form
  bool shown = true;      ///< its AR panel is shown (false: hidden in AR)
  std::optional<int> tab;  ///< its position in the tab strip; none = after the tabs with one
  int pop_out = 0;         ///< its ring slot 1 .. kArRingSlots; 0 = in the strip
  /// The switch of the page for the message that it sends by itself: none = the tool has no such
  /// message, or the record has no value (a new page then starts with the global setting).
  std::optional<bool> auto_send;
};

/// A place of a panel round the head of the anchor person: the position on the circle of the
/// panels, as the text `<azimuth deg> <top below eyes m> <radius m>`.
struct ArPlace
{
  double azimuth_deg = 0.0;        ///< -180 .. 180, one decimal; positive = to the right
  double top_below_eyes_m = 0.0;   ///< -1 .. 3, two decimals
  double radius_m = 0.0;           ///< 0.3 .. 5, two decimals

  bool operator==(const ArPlace & other) const
  {
    return azimuth_deg == other.azimuth_deg && top_below_eyes_m == other.top_below_eyes_m &&
           radius_m == other.radius_m;
  }
};

/// The words that one field of the layout takes; the first of each list is the default.
namespace layout_word
{
constexpr const char * kMainTabs[] = {"panels", "tools", "topics"};
constexpr const char * kFilters[] = {"all", "view", "chosen"};
constexpr const char * kHelpViews[] = {"animation", "text"};
constexpr const char * kTfModes[] = {"one", "two"};
constexpr const char * kTfLists[] = {"tree", "az"};
constexpr const char * kTfRotations[] = {"rpy", "quat"};
/// The text of the active tab that is the TF tree.
constexpr const char * kTfTab = "tf";
}  // namespace layout_word

/// The layout of the Topics panel and its pop-outs: the one record of the list `Layout`. A text
/// field holds one of its words (see @ref layout_word) and the default is the first word.
struct ArLayoutState
{
  bool topics_shown = false;           ///< the Topics panel is shown
  std::string active_tab;              ///< `<kind>:<name>`, `tf` or empty (the first tab)
  std::string main_tab = "panels";     ///< seeds the tab of every control page
  std::string topics_filter = "all";   ///< seeds the filter of the chooser of every control page
  std::string help_view = "animation";  ///< seeds the help view of every control page
  bool tf_on = false;                  ///< the TF tree is chosen
  std::optional<int> tf_tab;           ///< its position in the strip (only while tf_on)
  int tf_pop_out = 0;                  ///< its ring slot, 0 = in the strip (only while tf_on)
  std::string tf_mode = "one";
  std::string tf_list = "tree";
  std::string tf_rotation = "rpy";
  std::string tf_a;                    ///< frame names, empty = none (only while tf_on)
  std::string tf_b;
  std::optional<ArPlace> topics_place;  ///< none = the circle slot of the Topics panel
  std::array<std::optional<ArPlace>, kArRingPlaces> ring_place;  ///< none = the circle slot
};

/// One pinned topic of the record.
struct WatchedTopicState
{
  std::string name;
  std::string type;
};

/// What is restored.
struct ArRestorePlan
{
  std::vector<ArPanelState> panels;
  std::vector<ArToolState> tools;
  std::vector<WatchedTopicState> watched;
  std::optional<ArLayoutState> layout;  ///< none = the record had none (and was not version 1)

  bool empty() const
  {
    return panels.empty() && tools.empty() && watched.empty() && !layout.has_value();
  }
};

/// @brief Whether @p key is the key of a panel that the record keeps: this panel
/// ("qar_streaming_panel"), a dock of the RViz window ("dock:<title>") or the copy of Displays.
/// The other AR panels (video, dialogs, the AR control panel, the tools) are made by their own
/// sources and are not part of the record.
bool ar_state_panel_key(const std::string & key);

/// @brief Reads @p text into a plan. A record with a missing or bad field is skipped; each skip,
/// each field that is not known and a Version that is not a number or is newer than
/// @ref kArStateVersion adds one sentence to @p warnings (without a prefix).
///
/// A value of `Tab`, `Pop Out` or of a layout field that is not acceptable is ignored with one
/// sentence and the record is kept: the tool is then in the strip, the field has its default. A
/// second record in `Layout` and a second tool or the TF tree in a slot that is taken have one
/// sentence as well. A record of version 1 (or with no Version) is migrated: see the file comment.
ArRestorePlan parse_ar_state(const ArStateText & text, std::vector<std::string> & warnings);

/// @brief The text of @p plan: the Version, a record for each panel, tool and watched topic in the
/// order of the plan, and the one record of `Layout` when the plan has a layout. A place that
/// holds a value is written with the fixed decimals of @ref ArPlace.
ArStateText make_ar_state(const ArRestorePlan & plan);

/// One panel that the stream manager knows, as far as the record cares.
struct ArPanelLive
{
  std::string key;
  bool on = false;  ///< streamed and shown in AR
};

/// @brief The panels the record keeps.
///
/// @param base the panels the record had (the plan of the configuration, or the last session),
/// and none while a session streams and the plan is applied: then @p streams are the whole truth
/// @param streams the panels the stream manager knows; only the keys of @ref ar_state_panel_key
/// count
/// @param queued the keys that wait to be restored: they are on
/// @param choices the size choices of single panels; the map is the truth for every size
/// @param displays_on_by_setting "Hidden Displays On Connect" in force
///
/// A panel is listed when it is on or has a size choice. The copy of Displays is listed when it
/// is on or off against the setting (an entry that agrees with the setting would keep a later
/// change of the setting from taking effect); it is the one panel whose "off" is kept.
std::vector<ArPanelState> merge_ar_panels(
  const std::vector<ArPanelState> & base, const std::vector<ArPanelLive> & streams,
  const std::vector<std::string> & queued, const std::map<std::string, ArCopySize> & choices,
  bool displays_on_by_setting);

/// @brief The panel of @p plan with @p key, or null.
const ArPanelState * find_ar_panel_state(const ArRestorePlan & plan, const std::string & key);

/// @brief The panels to start after the first connect: the plan's "on" panels in the saved
/// order, without the copy of Displays (its start follows @ref hidden_displays_starts) and
/// without a key of @p already (queued or streaming).
std::vector<std::string> panels_to_start(
  const ArRestorePlan & plan, const std::vector<std::string> & already);

/// @brief Whether the copy of Displays starts when the session connects: the plan's entry for it
/// when there is one, else @p setting_on.
bool hidden_displays_starts(const ArRestorePlan & plan, bool setting_on);

/// One tab of the Topics panel: a chosen tool or the TF tree.
struct ArTabRef
{
  bool tf = false;                          ///< the TF tree (kind and name are then unused)
  RosEntityKind kind = RosEntityKind::Topic;
  std::string name;

  bool operator==(const ArTabRef & other) const
  {
    return tf == other.tf && (tf || (kind == other.kind && name == other.name));
  }
};

/// @brief The text of a tab in `Active Tab`: `tf`, or `<kind>:<name>` (`topic:/cmd_vel`).
std::string ar_tab_word(const ArTabRef & tab);
/// @brief Reads @ref ar_tab_word back. @return false (and @p out unchanged) for a text that is
/// neither, including an empty one.
bool ar_tab_from_word(const std::string & text, ArTabRef & out);

/// @brief The circle slot of the Topics panel (@p slot 0) or of ring slot @p slot (1 .. 4): the
/// place that @ref make_topics_layout does not write. The same numbers as the placement of the
/// panels round the head (azimuth -30 for the Topics panel, then -62, 52, -94, 84; radius 1.06 m,
/// the top 0.10 m below the eyes). A slot outside 0 .. 4 gives slot 0.
ArPlace default_ar_place(int slot);

/// @brief What the host holds of the Topics panel when it saves: the tabs and the pop-outs by
/// order, not by number.
struct ArTopicsLayoutInput
{
  /// The chosen tools with kind, name, type, writable and shown (false = hidden tab); their
  /// `tab` and `pop_out` are not read: they follow from @p strip and @p ring.
  std::vector<ArToolState> tools;
  /// The tabs of the strip from left to right, hidden ones included; the TF tree is one of them
  /// when it is chosen and not popped out.
  std::vector<ArTabRef> strip;
  /// The tab held by each ring slot (index 0 = slot 1).
  std::array<std::optional<ArTabRef>, kArRingSlots> ring;
  /// The active tab, if any.
  std::optional<ArTabRef> active;
  /// The other fields of the layout: `tf_on` says whether the TF tree is chosen, the places are
  /// the places in force (a place equal to its circle slot is not written). `active_tab`,
  /// `tf_tab` and `tf_pop_out` are not read: they follow from the fields above.
  ArLayoutState layout;
};

/// @brief Puts the tabs of @p input into @p plan: `plan.tools` become @p input.tools with `tab`
/// (the position in the strip) and `pop_out` (the ring slot) set, and `plan.layout` the layout of
/// the input with the active tab, the place of the TF tree and the places that differ from the
/// circle slots. A tool or the TF tree that is in a slot and also in the strip is a slot only, a
/// tab in two slots keeps the first, a tab that is in neither is appended to the strip, a ring
/// entry that is not a chosen tool (or the chosen TF tree) is dropped. The panels and the
/// watched topics of @p plan are not touched. TF fields are written only while `tf_on`.
void make_topics_layout(const ArTopicsLayoutInput & input, ArRestorePlan & plan);

/// One tab of @ref ArTopicsLayoutResult.
struct ArTabPlan
{
  ArTabRef ref;
  std::size_t tool = 0;     ///< the index in `plan.tools`; unused for the TF tree
  bool hidden = false;      ///< a hidden tab (`shown` false)
  bool in_graph = true;     ///< the tool is in the graph; false = it waits (always true for TF)
};

/// What a plan says about the Topics panel, resolved: no host, no QAROS.
struct ArTopicsLayoutResult
{
  ArLayoutState layout;                          ///< the layout of the plan, or the defaults
  std::vector<ArTabPlan> strip;                  ///< left to right, hidden ones included
  std::array<std::optional<ArTabPlan>, kArRingSlots> ring;  ///< index 0 = slot 1
  /// The index in @ref strip of the tab to show: the active tab when it is a visible tab of the
  /// strip, else the first visible one; none when the strip has no visible tab.
  std::optional<std::size_t> active;
  /// The words (@ref ar_tab_word) of the tools that are not in the graph. They stay in the strip or
  /// the ring and wait.
  std::vector<std::string> missing;
  std::vector<std::string> warnings;             ///< one sentence for each oddity that was met
};

/// Whether a topic, service or action of a name is in the graph.
using ArGraphHas = std::function<bool(RosEntityKind kind, const std::string & name)>;

/// @brief The strip, the ring and the layout of @p plan.
///
/// The strip holds the tools that are not in a slot (a slot used twice keeps its first tool; the
/// others stay in the strip) and the TF tree when `tf_on` and it is not in a slot, ordered by
/// position: the tabs with a `tab` are put in at that position (a position beyond the end is the
/// end), in the order of their positions, the others follow in record order, the TF tree after
/// the tools. A tool that @p in_graph denies is kept and listed in `missing`. A null @p in_graph
/// says that everything is in the graph.
ArTopicsLayoutResult apply_topics_layout(const ArRestorePlan & plan, const ArGraphHas & in_graph);

/// @brief A plain copy of a configuration tree.
struct ConfigNode
{
  enum class Kind { Empty, Value, Map, List };

  Kind kind = Kind::Empty;
  std::string value;                    ///< Kind::Value
  std::vector<std::string> map_keys;    ///< Kind::Map: the keys in order ...
  std::vector<ConfigNode> map_values;   ///< ... and the children under them
  std::vector<ConfigNode> list;         ///< Kind::List

  /// The child of a map under @p key, or null (also for a node that is not a map).
  const ConfigNode * find(const std::string & key) const;
  /// Makes the node a map when it is not one, and sets @p key to a copy of @p child.
  void set(const std::string & key, ConfigNode child);

  static ConfigNode make_value(std::string text);
};

/// @brief Where the record is read from and written to; the plugin fills the two functions from
/// its RViz configuration, a test from a tree of its own.
struct ArStateConfigIo
{
  /// The map of the panel's configuration.
  std::function<ConfigNode()> read;
  /// Takes the map of the panel's configuration with the record set in it.
  std::function<void(const ConfigNode &)> write;
};

/// @brief The record in the map of the panel's configuration: none when there is no key
/// "AR State" (or it is empty, or not a map: the latter with a sentence in @p warnings). The
/// children that are not plain values (a field that holds a map or a list) are skipped, with
/// one sentence each.
std::optional<ArStateText> read_ar_state_text(
  const ConfigNode & panel_map, std::vector<std::string> & warnings);

/// @brief Sets the key "AR State" of @p panel_map to @p text, in the order of the example of the
/// file comment. A list with no record is left out.
void write_ar_state_text(ConfigNode & panel_map, const ArStateText & text);

/// @brief @ref read_ar_state_text through @p io.
std::optional<ArStateText> load_ar_state_text(
  const ArStateConfigIo & io, std::vector<std::string> & warnings);

/// @brief @ref write_ar_state_text through @p io.
void store_ar_state_text(const ArStateConfigIo & io, const ArStateText & text);

}  // namespace qar_rviz_streaming

#endif  // QAR_RVIZ_STREAMING__AR_RESTORE_STATE_HPP_
