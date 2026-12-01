// Copyright 2026 QuaternAR
// SPDX-License-Identifier: MIT

#ifndef QAR_RVIZ_STREAMING__AR_TOPICS_BUFFER_HPP_
#define QAR_RVIZ_STREAMING__AR_TOPICS_BUFFER_HPP_

/// @file ar_topics_buffer.hpp
/// @brief How the web panel of the Topics panel gets a page that differs from the one it shows:
/// two panels taking turns, or one panel that is redirected where it stands. A state machine over
/// qar_ar_core::IQarUrlPanelAdapter; no Qt, no clock of its own, no wait.
///
/// The page of the Topics panel is fixed when it is served. A topic that is added needs another
/// page, and a page change of a web panel that is on show can crash the QarOS browser. Three
/// policies, @ref WebPanelUpdate, answer that; the last two log the same counters so that a check
/// can compare them.
///
/// ## Frames (the default)
///
/// One panel, one page. The page holds a frame for every topic that can be chosen, so adding or
/// removing a topic changes the document of the page and nothing else: the panel is never
/// navigated and the second panel is never made. @ref ArTopicsBuffer::show_page makes the panel
/// at the first call; a later page is ignored (and counted by @ref
/// ArTopicsBuffer::ignored_pages) and no composition is ever due. A new session starts again.
///
/// ## Buffer
///
/// Two panels, a and b, stand at the same pose. One is visible and shows the page. When the page
/// changes, only the HIDDEN one is navigated; when the new page has a viewer, or when five
/// seconds have passed, the hidden panel is placed at the pose of the Topics panel and shown, and
/// the other one is hidden. A navigate never reaches a panel that is not hidden. The first show
/// makes a visible, and b hidden once a exists: two creations in a session and no more.
///
/// ## InPlace
///
/// One panel. A new page navigates that panel while it is visible. Nothing is made in a swap and
/// the second panel does not exist.
///
/// ## Both
///
/// A change of the composition is noted with @ref ArTopicsBuffer::note_composition_change; after
/// 300 ms without another change @ref ArTopicsBuffer::compose_due is true, unless a page change
/// is still running. The host then composes the page and gives its address to @ref
/// ArTopicsBuffer::show_page. Nothing here waits: every call on the panels only queues work for
/// the thread that owns the QarOS session.

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <string_view>
#include <vector>

#include "qar_ar_core/qar_url_panel.hpp"

namespace qar_rviz_streaming
{

using Clock = std::chrono::steady_clock;

/// How the Topics panel gets the page of a topic that was added: by a page that holds a frame for
/// every topic (Frames, the default), or, when a web panel is given a page that differs from the
/// one it holds, by a second panel that takes turns or by a navigate where it stands.
enum class WebPanelUpdate : std::uint8_t
{
  Buffer = 0,  ///< a second panel is navigated while hidden, then swapped in
  InPlace,     ///< the panel is navigated where it stands
  Frames       ///< one page, made once: a tab is a frame of it; the panel is never navigated
};
/// "buffer", "inplace", "frames"
const char * to_string(WebPanelUpdate update);
/// @return false (and @p out unchanged) unless @p text is exactly one of the three words.
bool web_panel_update_from_string(std::string_view text, WebPanelUpdate & out);

/// The policy the host works with once the browser of the Topics page has been probed: the
/// configured one, except that Frames becomes Buffer (the composition of one page for all topics,
/// served by a second panel that takes turns) when the page reported that its frames do not load
/// (@p frames_do_not_load: the probe's frame_load is `no`). A probe that was not made or has not
/// answered keeps Frames.
WebPanelUpdate topics_policy_for_probe(WebPanelUpdate configured, bool frames_do_not_load);

/// What the web panels of this part made in a session; the host sums the parts of the Topics
/// panel and the ring into the line `AR PANELS: web panels made this session ...`.
struct WebPanelCounters
{
  std::size_t made = 0;        ///< panels made (their Create result was OK)
  std::size_t attempts = 0;    ///< Create calls that the factory accepted, whatever came of them
  std::size_t reattached = 0;  ///< of the made ones, panels of an earlier session found again
  std::size_t navigates = 0;   ///< calls of navigate
  std::size_t swaps = 0;       ///< page changes that ended with the page connected
  std::size_t timeouts = 0;    ///< page changes that ended by the time limit
};

/// Tells when the viewer count of a page session rose: a page that is loading in a panel has
/// connected when it has one viewer more than before. A viewer that leaves (a browser on the same
/// page) is no connection.
class ViewerRise
{
public:
  /// @return true when @p count is higher than the count given last (0 before the first call).
  bool update(std::size_t count)
  {
    const bool rose = count > last_;
    last_ = count;
    return rose;
  }

private:
  std::size_t last_ = 0;
};

/// The page the Topics panel is to show.
struct TopicsPageInfo
{
  std::string url;          ///< the address of the page session
  std::size_t topics = 0;   ///< the topics composed into it
  bool tf = false;          ///< and the TF tree
  std::size_t bytes = 0;    ///< the size of the rendered page
  std::string session;      ///< the short token of the session, for the log
};

struct TopicsBufferConfig
{
  WebPanelUpdate policy = WebPanelUpdate::Buffer;
  std::string common_name_a;  ///< the stable name of panel a (`topics:a`)
  std::string common_name_b;  ///< of panel b (`topics:b`); only Buffer makes it
  std::string display_name = "Topics";
  std::chrono::milliseconds debounce{300};
  std::chrono::milliseconds swap_timeout{5000};
  std::chrono::milliseconds retry{5000};  ///< after a panel could not be made
};

class ArTopicsBuffer
{
public:
  /// @p factory makes the panels and must outlive this object.
  ArTopicsBuffer(qar_ar_core::IQarUrlPanelFactory & factory, TopicsBufferConfig config);

  /// The pose and size of the Topics panel. Read when a panel is made and when one is shown.
  void set_placement(const qar_ar_core::UrlPanelPlacement & placement);
  const qar_ar_core::UrlPanelPlacement & placement() const { return placement_; }

  /// @brief The page to show. The first call makes the panel (Buffer: panel a visible, and b
  /// hidden when a exists); a later call changes the page as the policy says. A call while a page
  /// change runs keeps the newest page and applies it when that change ends.
  void show_page(const TopicsPageInfo & page, Clock::time_point now);

  /// A topic was added or a page changed in another way: the composition is out of date.
  void note_composition_change(Clock::time_point now);
  /// True when the host should compose the page now: a change was noted, 300 ms passed without
  /// another one and no page change runs. Cleared by @ref show_page.
  bool compose_due(Clock::time_point now) const;
  /// A change is noted and has not been shown yet.
  bool composition_dirty() const { return dirty_; }
  /// Frames: the pages that @ref show_page was given after the first and ignored.
  std::size_t ignored_pages() const { return ignored_pages_; }

  /// @brief Changes the policy of a buffer that is running, keeping the panels it holds. The Frames
  /// policy ends when the browser cannot load frames: the panel that shows the frames page stays
  /// where it is, and the composed page reaches it by the other policy (Buffer: a second panel,
  /// made hidden, is navigated and swapped in; InPlace: a navigate). The composition is noted as
  /// changed, so that the host composes the page after the debounce. Nothing happens when
  /// @p policy is the policy already.
  void switch_policy(WebPanelUpdate policy, Clock::time_point now);
  WebPanelUpdate policy() const { return config_.policy; }

  /// The session of the page that was last given to @ref show_page got a viewer: the page is
  /// loaded and the swap (or the in-place change) is done.
  void page_connected(Clock::time_point now);

  /// The switch `Topics panel` of the chooser: shows or hides the panel. A page change that runs
  /// ends as usual and then leaves the panel as it was.
  void set_shown(bool shown, Clock::time_point now);
  bool shown() const { return shown_; }

  /// The end of the session: every panel is hidden and let go, so that the Hub keeps it by name.
  /// The next @ref show_page starts again with the first show; after a lost session the host makes
  /// a new buffer, which finds the panels again by name.
  void detach_all();

  /// Drains the results of the panels, makes a panel that is missing and ends a page change that
  /// ran out of time. Call it every tick.
  void tick(Clock::time_point now);

  /// A page change runs (the new page loads, or the in-place navigate has not ended).
  bool swapping() const { return swapping_; }
  /// 'a' or 'b' for the buffer that is current, '-' before the first show.
  char current_buffer() const;
  /// The panel states, for tests and the log: whether panel @p index (0 = a, 1 = b) exists and
  /// whether it is hidden.
  bool exists(std::size_t index) const;
  bool visible(std::size_t index) const;

  const WebPanelCounters & counters() const { return counters_; }
  /// The lines to log since the last call.
  std::vector<std::string> take_log();

private:
  enum class Role : std::uint8_t { None = 0, Creating, Visible, Hidden, Loading };
  struct Buffer
  {
    std::shared_ptr<qar_ar_core::IQarUrlPanelAdapter> adapter;
    Role role = Role::None;
    std::string url;
    Clock::time_point retry_at{};
    bool create_failed = false;
    bool made_hidden = false;  ///< it was made hidden (start_hidden)
  };

  bool make(std::size_t index, bool hidden, Clock::time_point now);
  void apply_page(const TopicsPageInfo & page, Clock::time_point now);
  void start_change(const TopicsPageInfo & page, Clock::time_point now);
  void finish_change(Clock::time_point now, bool connected);
  void apply_shown();
  void drain(std::size_t index, Clock::time_point now);
  const char * name_of(std::size_t index) const;
  std::string log_page() const;

  qar_ar_core::IQarUrlPanelFactory & factory_;
  TopicsBufferConfig config_;
  qar_ar_core::UrlPanelPlacement placement_;
  Buffer buffers_[2];
  std::size_t current_ = 0;
  bool started_ = false;
  bool shown_ = true;
  bool swapping_ = false;
  Clock::time_point change_since_{};
  TopicsPageInfo page_;          ///< the page of the change that runs (or ran last)
  TopicsPageInfo queued_;        ///< a newer page that waits for the change to end
  bool has_queued_ = false;
  bool dirty_ = false;
  Clock::time_point dirty_since_{};
  WebPanelCounters counters_;
  std::size_t in_place_navigates_ = 0;
  std::size_t ignored_pages_ = 0;
  std::vector<std::string> log_;
};

}  // namespace qar_rviz_streaming

#endif  // QAR_RVIZ_STREAMING__AR_TOPICS_BUFFER_HPP_
