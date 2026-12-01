// Copyright 2026 QuaternAR
// SPDX-License-Identifier: MIT

#ifndef QAR_RVIZ_STREAMING__AR_TOPICS_PANEL_STATE_HPP_
#define QAR_RVIZ_STREAMING__AR_TOPICS_PANEL_STATE_HPP_

/// @file ar_topics_panel_state.hpp
/// @brief What the Topics panel shows: the strip of tabs, the active tab, the topics that are
/// popped out into panels of their own, and the data document of the chrome. Pure: standard
/// library and qar_ui_model, no session, no clock.
///
/// ## Tabs
///
/// A topic that is chosen is a @ref TopicsTab. It is in the strip, popped out into one of four
/// ring slots, or hidden (the desktop kept it but takes it out of the strip). The TF tree is a
/// tab of its own with the content id @ref ar_topics::kTfContentId. At most
/// @ref ar_topics::kMaxTopics tabs exist, whatever their place.
///
/// The strip shows @ref ar_topics::kTabSlots tabs from the first visible one. The arrows scroll it
/// by two tabs and never change the active tab; only a tab press does that. The arrow on the side
/// where the active tab is scrolled out of view carries a dot.
///
/// A tab that leaves the strip (removed, popped out, hidden) passes the active place to its right
/// neighbour, else to its left one, else to none. A tab that returns from a pop-out goes back to
/// the index it had in the strip, or to the end when the strip became shorter, and becomes the
/// active tab.
///
/// ## The document
///
///  * `tabs.active`: the content id of the active tab, or "".
///  * `strip.left_on`, `strip.left_text`, `strip.right_on`, `strip.right_text`: the arrows; the
///    text is `<` or `< *`, `>` or `> *` while the active tab is out of view on that side.
///  * `strip.s<i>.show`, `.title`, `.detail`, `.active`: slot i of the strip. The title is the
///    last name segment and the detail the namespace, both cut at the left to 15 characters; a
///    stale tab has ` *` after its title.
///  * `act.show`, `act.title`, `act.detail`: the action row, the full name and for example
///    `Live - nav_msgs/msg/Odometry - tab 2 of 8 - writable`.
///  * `act.popout_on`, `act.popout_text`: the button `Pop out` (`Opening ...` while the panel for
///    it is made).
///  * `empty.show`, `empty.text`, `empty.detail`: the two empty states of the panel.
///
/// The document is shared by everyone who looks at the panel.
///
/// ## Frames
///
/// With @ref ArTopicsPanelState::set_frames_enabled the page of the panel is made once and holds
/// @ref ar_topics::kFrameSlots frames; a topic's own page (the page of its tool session) is shown
/// in the frame of its tab, so that adding or removing a topic changes the document and nothing
/// else. The document holds besides
///
///  * `tabs.slot`: the frame slot of the active tab as text (`"3"`), `"tf"` for the TF tree tab (it
///    has no frame) or "".
///  * `frames.f<i>.src`: the path of the page in slot i (`/p/<32 hex>/...`), or "" for a free slot
///    and until the host gives the page of the topic.
///  * `frames.f<i>.ready`: the frame is shown (see @ref FrameReadiness); until then it is
///    invisible and `frames.f<i>.loading` stands over its area.
///  * `frames.f<i>.loading`: `Loading <topic> ...`, then `Waiting for the first message on
///    <topic>`.
///
/// A tab takes the lowest free slot when it is added and keeps it, popped out or hidden included,
/// until it is removed; the TF tab takes none. In an update `tabs.slot` stands before the frame
/// leaves, so the slot of a removed tab moves out of sight before its page is cleared.

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "qar_ui_model/ui_protocol.hpp"
#include "qar_ui_model/ui_value.hpp"

namespace qar_rviz_streaming
{
namespace ar_topics
{

constexpr std::size_t kTabSlots = 3;     ///< tabs of the strip on show
constexpr std::size_t kMaxTopics = 12;   ///< tabs, pop-outs and hidden tabs together
/// panels a topic can be popped out into: one for every tab
constexpr int kRingSlots = static_cast<int>(kMaxTopics);
constexpr std::size_t kScrollStep = 2;   ///< tabs an arrow scrolls
constexpr std::size_t kTabChars = 15;    ///< characters of a tab's two lines
constexpr std::size_t kActionTitleChars = 30;

/// The content id of the TF tree tab.
constexpr const char * kTfContentId = "tf";

/// The frames of the page of the Frames policy: one for every tab that is not the TF tab.
constexpr std::size_t kFrameSlots = kMaxTopics;
/// A tool that sends nothing for this long (seconds) is ready as it stands: its page shows its own
/// stale state.
constexpr double kFrameStaleS = 5.0;
constexpr const char * kPathSlot = "tabs.slot";
/// The value of `tabs.slot` for the TF tab.
constexpr const char * kSlotTf = "tf";

// Action ids.
constexpr const char * kActionTab = "tp.tab";
constexpr const char * kActionScroll = "tp.scroll";
constexpr const char * kActionPopOut = "tp.popout";
constexpr const char * kActionRemove = "tp.remove";
constexpr const char * kActionBack = "tp.back";

// Widget ids.
constexpr const char * kIdLeft = "tp_left";
constexpr const char * kIdRight = "tp_right";
constexpr const char * kIdPopOut = "tp_popout";
constexpr const char * kIdRemove = "tp_remove";
constexpr const char * kIdBack = "tp_back";
constexpr const char * kIdTabPrefix = "tp_tab_";  ///< + slot: a tab of the strip

// Paths into the data document.
constexpr const char * kPathActive = "tabs.active";
constexpr const char * kPathLeftOn = "strip.left_on";
constexpr const char * kPathLeftText = "strip.left_text";
constexpr const char * kPathRightOn = "strip.right_on";
constexpr const char * kPathRightText = "strip.right_text";
constexpr const char * kPathActShow = "act.show";
constexpr const char * kPathActTitle = "act.title";
constexpr const char * kPathActDetail = "act.detail";
constexpr const char * kPathPopOutOn = "act.popout_on";
constexpr const char * kPathPopOutText = "act.popout_text";
constexpr const char * kPathEmptyShow = "empty.show";
constexpr const char * kPathEmptyText = "empty.text";
constexpr const char * kPathEmptyDetail = "empty.detail";
/// Of the tool's own page while it is popped out: shows the back bar.
constexpr const char * kPathPopOutShow = "popout.show";

/// "strip.s<slot>.<field>"; the fields are show, title, detail and active.
inline std::string strip_path(std::size_t slot, const char * field)
{
  return "strip.s" + std::to_string(slot) + "." + field;
}

/// "frames.f<slot>.<field>"; the fields are src, ready and loading.
inline std::string frame_path(std::size_t slot, const char * field)
{
  return "frames.f" + std::to_string(slot) + "." + field;
}

/// "tp_tab_<slot>"
inline std::string tab_button_id(std::size_t slot)
{
  return std::string(kIdTabPrefix) + std::to_string(slot);
}

// The words of the panel.
constexpr const char * kTextPopOut = "Pop out";
constexpr const char * kTextOpening = "Opening ...";
constexpr const char * kTextTf = "TF tree";
constexpr const char * kTextNoTopics = "No topics chosen yet";
constexpr const char * kTextNoTopicsDetail =
  "Open the Topics tab of the QAR control panel and switch a topic on";
constexpr const char * kTextAllOutDetail =
  "Press < Back to Topics on a popped-out panel to return it";
constexpr const char * kRefusalFull = "Topics panel is full (12): remove a topic first";
constexpr const char * kRefusalRingFull = "All 12 pop-out panels are in use: return one first";

/// Whether @p path is an address that a frame may load: `/p/` and 32 lower-case hex digits and `/`,
/// then optionally `?` and up to 64 of the characters A-Z a-z 0-9 _ = & . - (the rule of the
/// page's runtime).
bool is_frame_path(const std::string & path);

/// @brief The path of a page address: `http://127.0.0.1:7777/p/<32 hex>/` gives `/p/<32 hex>/`; a
/// query that does not pass @ref is_frame_path is dropped. "" for an address without such a path.
std::string frame_path_of_url(const std::string & url);

}  // namespace ar_topics

/// How far the page of a frame has got.
enum class FramePhase : std::uint8_t
{
  Empty = 0,  ///< no address given
  Loading,    ///< the address is given; the tool session has no viewer yet
  Waiting,    ///< a viewer joined; no message of the topic since
  Ready       ///< the frame is shown
};
/// "empty", "loading", "waiting", "ready"
const char * to_string(FramePhase phase);

/// @brief When the frame of a tab is shown: a pure rule over what the host observes, with a clock
/// the caller gives.
///
/// The frame starts with the viewer count of the tool session at the time its address was given.
/// One more viewer (the frame's page connected) ends Loading. The page shows the tool's current
/// document at once, so the frame is ready when the tool has a message, whenever it came (a latched
/// or slow topic is ready as soon as its page connected); a tool that has sent none ends Waiting
/// with its first message, and so does silence: @ref ar_topics::kFrameStaleS seconds after the
/// viewer came without a message, a stale topic is ready as it stands.
class FrameReadiness
{
public:
  /// The address was given.
  void start(std::size_t viewers, double now_s);
  /// Back to Empty.
  void clear();
  /// What the host sees now: the viewer count of the tool session and its last-data time (none
  /// before its first message).
  void observe(std::size_t viewers, const std::optional<double> & last_data_s, double now_s);

  FramePhase phase() const { return phase_; }
  /// Milliseconds from the start to the viewer, to the ready state, and to the tool's last message
  /// seen at the ready state (0 when it came before the start); -1 until they are known.
  double viewer_ms() const { return viewer_ms_; }
  double ready_ms() const { return ready_ms_; }
  double data_ms() const { return data_ms_; }

private:
  FramePhase phase_ = FramePhase::Empty;
  std::size_t baseline_ = 0;
  double started_s_ = 0.0;
  double viewer_s_ = 0.0;
  double viewer_ms_ = -1.0;
  double ready_ms_ = -1.0;
  double data_ms_ = -1.0;
};

/// One topic (or service, action, or the TF tree) of the Topics panel.
struct TopicsTab
{
  /// "c<n>", stable for the session and never reused; "tf" for the TF tree.
  std::string content_id;
  std::string tool_panel_id;  ///< the AR tool that serves its page
  bool is_tf = false;
  int ring_slot = -1;         ///< 0 .. kRingSlots - 1 while popped out, else -1 (in the strip)
  bool hidden = false;        ///< kept by the desktop's Hide: not in the strip
  std::string name;           ///< "/qar_demo/odom"
  std::string type;           ///< "nav_msgs/msg/Odometry"
  std::string kind = "topic";  ///< "topic", "service" or "action"
  bool stale = false;         ///< no data for 5 s
  bool in_graph = true;
  bool writable = false;
  /// The frame slot (0 .. kFrameSlots - 1) of the tab, given when it is added; -1 for the TF tab.
  int frame_slot = -1;
};

class ArTopicsPanelState
{
public:
  /// A content id that was not given out before in this object: "c1", "c2", ...
  std::string next_content_id();

  /// Appends @p tab to the strip, makes it the active tab and scrolls to it. A tab that comes with
  /// a ring slot (a restore) is appended popped out and changes neither the strip nor the active
  /// tab; one that comes hidden is kept out of the strip. Refused (@p why, nothing changes): a
  /// content id that is empty or already in the panel, a ring slot that is not free or out of
  /// range, and a 13th tab (@ref ar_topics::kRefusalFull).
  bool add(TopicsTab tab, std::string & why);

  /// Removes a tab wherever it is. Unknown ids do nothing.
  void remove(const std::string & content_id);

  /// Makes a tab of the strip the active one and scrolls to it. False for a tab that is popped
  /// out, hidden or unknown.
  bool set_active(const std::string & content_id);

  /// Scrolls the strip by two tabs: @p direction < 0 to the left, > 0 to the right. The active
  /// tab does not change.
  void scroll(int direction);

  /// Takes a tab out of the strip into the lowest free ring slot, or into @p wanted_slot (0 ..
  /// kRingSlots - 1) when that is not -1. @return the slot, or -1 with the reason in @p why:
  /// @ref ar_topics::kRefusalRingFull, "no such topic", "already popped out" or "that panel is in
  /// use".
  int pop_out(const std::string & content_id, std::string & why, int wanted_slot = -1);

  /// Returns a popped-out tab to the strip at the index it had (the end when the strip is
  /// shorter) and makes it the active tab. Does nothing for a tab that is not popped out.
  void back(const std::string & content_id);

  /// The desktop's Hide and Show. A hidden tab leaves the strip and is kept; a tab that is popped
  /// out is returned first (the caller moves the ring panel). Shown, it comes back at the index it
  /// had and becomes the active tab. False for an unknown id.
  bool set_hidden(const std::string & content_id, bool hidden);

  /// The marks of a tab. Unknown ids do nothing.
  void set_stale(const std::string & content_id, bool stale);
  void set_in_graph(const std::string & content_id, bool in_graph);
  void set_writable(const std::string & content_id, bool writable);
  /// The number of frames the TF tab names on its second line.
  void set_tf_frames(std::size_t frames);
  /// The `Pop out` button reads `Opening ...` while the panel for the pop-out is made.
  void set_popout_pending(bool pending);

  /// @name Frames
  /// @{
  /// With this on, the document holds `tabs.slot` and `frames.f<i>.*` (see the file comment); off,
  /// the default, it is the document of the composed page. Slots are kept either way.
  void set_frames_enabled(bool enabled) { frames_enabled_ = enabled; }
  bool frames_enabled() const { return frames_enabled_; }
  /// The tab in frame slot @p slot, or "".
  std::string frame_content(std::size_t slot) const;
  /// The address given to the frame of @p content_id, or "".
  std::string frame_source(const std::string & content_id) const;
  /// @brief Gives the frame of @p content_id the page at @p path (a path that passes
  /// ar_topics::is_frame_path) and starts its readiness at @p viewers viewers of the tool session.
  /// The same path again changes nothing. False (nothing changes) for an unknown tab, the TF tab
  /// and a path that is not acceptable.
  bool set_frame_source(
    const std::string & content_id, const std::string & path, std::size_t viewers, double now_s);
  /// Feeds the readiness of the frame of @p content_id; does nothing for a tab without an address.
  void observe_frame(
    const std::string & content_id, std::size_t viewers, const std::optional<double> & last_data_s,
    double now_s);
  FramePhase frame_phase(const std::string & content_id) const;
  /// The readiness of a tab's frame, or null for an unknown tab and the TF tab.
  const FrameReadiness * frame_readiness(const std::string & content_id) const;
  /// @}

  const TopicsTab * find(const std::string & content_id) const;
  const std::string & active() const { return active_; }
  /// The content ids of the strip from left to right.
  const std::vector<std::string> & strip() const { return strip_; }
  /// The content id of the tab on slot @p slot of the strip on show, or "".
  std::string tab_in_slot(std::size_t slot) const;
  /// The index in the strip of the first tab on show.
  std::size_t first_visible() const { return first_; }
  /// The content id popped out into ring slot @p slot, or "".
  std::string ring_content(int slot) const;
  std::size_t count() const { return tabs_.size(); }
  std::size_t popped_count() const;

  /// The content ids the composed page must hold: every tab, popped out or hidden ones included,
  /// in the order they were added.
  std::vector<std::string> composition() const;
  /// Rises when a tab is added or @ref touch_composition is called; a removal does not change it,
  /// because the page keeps the content of a removed tab until the next addition.
  std::uint64_t composition_version() const { return composition_version_; }
  /// Marks the composed page as out of date (a tool's widgets changed).
  void touch_composition() { ++composition_version_; }

  /// The paths of the chrome document whose value changed since the last call; the first call
  /// returns every path.
  std::vector<qar_ui_model::PatchEntry> update();
  /// One entry with the empty path that replaces the whole document; empty before the first
  /// @ref update.
  std::vector<qar_ui_model::PatchEntry> resync_patch() const;
  const qar_ui_model::UiValue & full_document() const { return document_; }

private:
  struct Entry
  {
    TopicsTab tab;
    std::size_t strip_index = 0;  ///< where it stood in the strip when it left it
    std::string frame_src;        ///< the path given to its frame
    FrameReadiness frame;
  };

  Entry * entry(const std::string & content_id);
  const Entry * entry(const std::string & content_id) const;
  std::size_t index_in_strip(const std::string & content_id) const;
  void leave_strip(const std::string & content_id);
  void enter_strip(Entry & e);
  void pass_active_on(std::size_t old_index);
  void show_in_strip(const std::string & content_id);
  void clamp_first();
  std::string tab_title(const TopicsTab & tab) const;
  std::string tab_detail(const TopicsTab & tab) const;
  std::string action_detail(const TopicsTab & tab) const;
  std::string frame_loading_text(const Entry & e) const;
  int lowest_free_frame_slot() const;

  std::vector<Entry> tabs_;          ///< in the order they were added
  std::vector<std::string> strip_;   ///< content ids on the strip, left to right
  std::string active_;
  std::size_t first_ = 0;
  std::size_t tf_frames_ = 0;
  bool popout_pending_ = false;
  bool frames_enabled_ = false;
  std::uint64_t composition_version_ = 0;
  std::uint64_t next_id_ = 0;
  qar_ui_model::UiValue document_;
  bool published_once_ = false;
};

}  // namespace qar_rviz_streaming

#endif  // QAR_RVIZ_STREAMING__AR_TOPICS_PANEL_STATE_HPP_
