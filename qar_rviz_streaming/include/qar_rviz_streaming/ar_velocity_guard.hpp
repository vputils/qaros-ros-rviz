// Copyright 2026 QuaternAR
// SPDX-License-Identifier: MIT

#ifndef QAR_RVIZ_STREAMING__AR_VELOCITY_GUARD_HPP_
#define QAR_RVIZ_STREAMING__AR_VELOCITY_GUARD_HPP_

/// @file ar_velocity_guard.hpp
/// @brief When a velocity page that AR drove owes the robot a zero, and the timing of a jog.
///
/// A Twist or TwistStamped topic holds its last command until something replaces it. The rule:
/// every time the page of such a tool stops being shown, ONE zero velocity is sent if the last
/// message AR sent on the topic was not zero - whichever control sent it - and the page switch
/// ("Stop when this page goes away") is on. With the switch off nothing is sent and the fact
/// "the last message was not zero" stays, so a later page loss with the switch on still sends the
/// zero. Only a successful send of the tool changes that fact; a skipped zero never does.
///
/// The decision is an EDGE (the place where the page is shown changes), not a level, and every
/// edge yields exactly one decision and one log line. One more decision is taken when a not-zero
/// message is sent while the page is not shown at all (a click that arrives just after a tab
/// switch, a second viewer of the page): once per such message, never per tick. A jog (a bounded
/// motion that a tap on an arrow of the pad starts) is timed by the host: it sends at once,
/// re-sends at 10 Hz and ends with one zero 1 s after the last tap. The end zero is sent by the
/// tick of the GUI thread; a stall of that thread would delay it, so a worker thread
/// (JogDeadline) publishes the zero 0.5 s after the planned end when the GUI thread has not.
/// Pure standard library: no Qt, no ROS, no clock of its own (the caller passes the time), so a
/// test runs the whole sequence with a fake clock.

#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>

namespace qar_rviz_streaming
{

/// Where the page of a velocity tool is shown: not at all, in the strip of the Topics panel, or
/// in the pop-out panel of a ring slot n (>= 0).
constexpr int kVelocityPlaceNone = -2;
constexpr int kVelocityPlaceStrip = -1;

/// How long a jog goes on after the last tap, and the gap between its messages.
constexpr std::chrono::milliseconds kJogLength{1000};
constexpr std::chrono::milliseconds kJogResend{100};

/// The key of the Topics panel for PanelWatch (a ring slot n >= 0 is the key of its pop-out
/// panel; the two panels of the Topics panel are 1000 and 1001).
constexpr int kPanelWatchTopicsKey = 1000;

/// How long after the planned end of a jog the worker thread publishes the zero when the GUI
/// thread has not, and how many times the GUI thread tries a zero that did not go out.
constexpr std::chrono::milliseconds kJogDeadlineGrace{500};
constexpr std::size_t kJogZeroTries = 3;

/// @brief What the runtime last reported for the panel that shows a page: the state of the
/// panel in AR, as the person left it (minimising, hiding or closing it) or as the plugin set it.
enum class PanelSeen : std::uint8_t { Unknown, Visible, Minimized, Hidden, Closed };

/// "unknown", "VISIBLE", "MINIMIZED", "HIDDEN", "CLOSED".
const char * panel_seen_name(PanelSeen seen);

/// How long a HIDDEN report must stand before it counts as the person's doing: the runtime can
/// report a stale HIDDEN for a panel that was just shown.
constexpr std::chrono::milliseconds kPanelHiddenGrace{3000};

/// @brief Follows what the runtime reports for the one panel that shows the page of a tool, and
/// says which state counts for the guard. Pure: no clock of its own, no call into QarOS.
class PanelWatch
{
public:
  using Clock = std::chrono::steady_clock;

  /// A reported state that differs from the one before.
  struct Change
  {
    PanelSeen from = PanelSeen::Unknown;
    PanelSeen to = PanelSeen::Unknown;
  };

  /// @brief One tick. @p key names the panel that shows the page (kVelocityPlaceNone: none, a
  /// negative key is not a panel; a ring slot n >= 0: its pop-out panel; kPanelWatchTopicsKey + n:
  /// panel n of the Topics panel). A new key forgets the earlier panel without a change.
  /// @p reported is the last state the runtime reported for that panel, Unknown when it reported
  /// none.
  /// @return the change, when the reported state is not the one of the tick before; leaving a
  /// reported state for Unknown (the panel is gone) is no change.
  std::optional<Change> update(int key, PanelSeen reported, Clock::time_point now);

  /// @brief The state that counts at @p now: MINIMIZED and CLOSED as soon as they are reported,
  /// HIDDEN once it has stood for kPanelHiddenGrace, else VISIBLE or Unknown.
  PanelSeen effective(Clock::time_point now) const;

  /// The state reported at the last update().
  PanelSeen last() const { return seen_; }

private:
  int key_ = -2;
  PanelSeen seen_ = PanelSeen::Unknown;
  Clock::time_point since_{};
};

/// @brief The log line of a change, without the time: `AR VELOCITY: /cmd_vel pop-out panel state
/// VISIBLE -> MINIMIZED`. @p where names the panel: `pop-out` or `Topics`.
std::string panel_watch_line(
  const std::string & topic, const std::string & where, const PanelWatch::Change & change);

/// @brief What the host reads off the tool each tick.
struct VelocityPlace
{
  /// kVelocityPlaceNone, kVelocityPlaceStrip or the ring slot of the pop-out panel.
  int place = kVelocityPlaceNone;
  /// Why the page is not shown (only read when `place` is kVelocityPlaceNone): "its tab left the
  /// Topics panel", "its tab is hidden", "another tab is on show (/goal_pose)", "the Topics
  /// panel is hidden".
  std::string absent_reason;
};

/// @brief What the host knows about the tab of a velocity tool when it asks where the page is.
struct VelocityPlaceFacts
{
  bool tab_found = false;     ///< the tool still has a tab in the Topics panel
  bool tab_hidden = false;    ///< the tab is hidden
  int ring_slot = -1;         ///< the pop-out slot of the tab (< 0: it is in the strip)
  bool topics_shown = false;  ///< the Topics panel is shown
  bool tab_active = false;    ///< the tab is the active one of the strip
  std::string active_name;    ///< the name of the active tab (empty: unknown)
  /// The state of the pop-out panel that shows the page, as the watch of the panel counts it.
  /// Unknown when the runtime reported none. Read only for a popped-out tab.
  PanelSeen panel_seen = PanelSeen::Unknown;
  /// The state of the Topics panel (the panel that shows the strip), counted the same way.
  /// Unknown when the runtime reported none or the panel is not on show. Read only for a tab of
  /// the strip.
  PanelSeen topics_panel_seen = PanelSeen::Unknown;
};

/// @brief Where the page of a tool is shown: a popped-out tab at its ring slot, a tab of the
/// strip while the panel is shown and the tab is the active one, else nowhere (with the reason).
/// A pop-out panel, or the Topics panel for a tab of the strip, that the runtime reports
/// MINIMIZED, HIDDEN (see PanelWatch) or CLOSED shows nothing: the page of the tab is then not
/// shown.
VelocityPlace velocity_place(const VelocityPlaceFacts & facts);

/// @brief What the host knows when the decision is taken.
struct VelocityContext
{
  bool switch_on = true;       ///< the page switch ("Stop when this page goes away")
  bool has_publisher = true;   ///< the tool can publish a zero at all
  bool jog_running = false;    ///< a jog was still going (the host cancels it either way)
};

/// @brief What the page leave amounts to.
enum class VelocityOwed : std::uint8_t
{
  NothingSent,   ///< nothing was ever sent from AR on this tool
  LastWasZero,   ///< the last message was zero: nothing is owed
  SwitchedOff,   ///< not zero, but the switch is off: nothing is sent, the fact stays
  NoPublisher,   ///< not zero, but the tool has no publisher
  SendZero       ///< not zero: the host publishes ONE zero velocity
};

/// @brief One decision of the guard.
struct VelocityLeave
{
  VelocityOwed owed = VelocityOwed::NothingSent;
  std::string why;          ///< "its tab was popped out", "RViz is closing", ...
  bool jog_running = false; ///< a jog was running (it is ended by this leave)
};

/// @brief The log line of a decision, without the time:
/// `AR VELOCITY: /cmd_vel page left (its tab was popped out) - last command not zero: sent one
/// zero velocity`. @p failure is the error text when the zero could not go out (empty when it
/// went out); only VelocityOwed::SendZero reads it.
std::string velocity_leave_line(
  const std::string & topic, const VelocityLeave & leave, const std::string & failure = {});

/// @brief The state per velocity tool and the rule above.
class VelocityGuard
{
public:
  /// A message AR sent on the tool went out (the host calls this after every successful
  /// publish: Publish, STOP, a jog message, the automatic zero). @p page and @p client name the
  /// viewer that sent it and are only kept for a message that is not zero.
  void on_sent(bool nonzero, const std::string & page, std::uint64_t client);

  /// True when the browser that sent the last not-zero message still has to be looked up: the
  /// host calls on_tick() with `browser_present` only meaningful then.
  bool wants_browser_check() const { return last_sent_nonzero_ && !browser_loss_reported_; }

  /// One tick. @p place is where the page is shown now; @p browser_present is false when the
  /// browser of the last not-zero message is gone (read it only when wants_browser_check()).
  /// Returns a decision at the moment the page stops being shown at the place it was at, once
  /// for a not-zero message that was sent while the page is not shown, or when the driving
  /// browser is gone (once per not-zero message), else nothing.
  std::optional<VelocityLeave> on_tick(
    const VelocityPlace & place, bool browser_present, const VelocityContext & context);

  /// An event that ends the page for good or for now (the tool is retired or replaced, the link
  /// reconnects, the session ended, RViz closes): always one decision.
  VelocityLeave on_event(const std::string & why, const VelocityContext & context);

  /// The host says that a jog ended or stopped without its own zero having gone out: the zero is
  /// owed like the one of a running jog (whatever the page switch says) until a zero is sent.
  void set_jog_zero_owed(bool owed) { jog_zero_owed_ = owed; }
  bool jog_zero_owed() const { return jog_zero_owed_; }

  bool ever_sent() const { return ever_sent_; }
  bool last_sent_nonzero() const { return last_sent_nonzero_; }
  const std::string & last_page() const { return last_page_; }
  std::uint64_t last_client() const { return last_client_; }
  int page_place() const { return page_place_; }

private:
  VelocityLeave decide(const std::string & why, const VelocityContext & context) const;

  bool ever_sent_ = false;
  bool last_sent_nonzero_ = false;
  bool browser_loss_reported_ = false;
  bool absent_reported_ = false;
  bool jog_zero_owed_ = false;
  int page_place_ = kVelocityPlaceNone;
  std::string last_page_;
  std::uint64_t last_client_ = 0;
};

/// @brief What a tap on the pad started, from the point of view of the log.
enum class JogStart : std::uint8_t
{
  Started,   ///< no jog was running
  Extended,  ///< the same direction again: the end moves 1 s after this tap
  Replaced   ///< another direction replaces the running one
};

/// @brief What the jog wants done on a tick.
enum class JogStep : std::uint8_t
{
  None,    ///< nothing is due
  Resend,  ///< publish the jog message again (fresh stamp)
  End,     ///< the jog is over: publish ONE zero (whatever the page switch says)
  RetryZero  ///< a zero that did not go out is tried again (`JogFacts::tries` of kJogZeroTries)
};

/// @brief The facts for a log line of a jog that went on or ended.
struct JogFacts
{
  std::string direction;
  std::chrono::milliseconds elapsed{0};  ///< from the first tap to the end
  std::size_t messages = 0;              ///< jog messages sent (the zero not counted)
  std::size_t tries = 0;                 ///< RetryZero: the number of this try (the last: 3)
};

/// @brief The timing of one jog: send at once, re-send at 10 Hz, one zero 1 s after the last tap.
///
/// The end is decided by tick(), which the host calls from its GUI thread: while that thread
/// stalls nothing is re-sent and no zero goes out. A robot with a command timeout stops by itself;
/// for one without, JogDeadline (a worker thread) publishes the zero 0.5 s after the planned end.
class VelocityJog
{
public:
  using Clock = std::chrono::steady_clock;

  /// A tap on an arrow at @p now. The host publishes the jog message at once (it counts as one
  /// message of the jog).
  JogStart start(const std::string & direction, Clock::time_point now);

  /// At most one step per call; End also stops the jog. Never waits. A jog that is not running
  /// returns RetryZero while a zero is owed (owe_zero()), at most kJogZeroTries times.
  JogStep tick(Clock::time_point now, JogFacts * facts = nullptr);

  /// The jog is cancelled without an end zero (STOP and Publish send their own message, a page
  /// leave decides the zero itself); a zero that was owed is forgotten too. Returns whether a
  /// jog was running; @p facts is filled then.
  bool cancel(Clock::time_point now, JogFacts * facts = nullptr);

  /// The jog ended or stopped without its zero having gone out: tick() asks for it again every
  /// kJogResend, kJogZeroTries times.
  void owe_zero(Clock::time_point now);
  /// A zero went out (by the host or by the worker): no more tries.
  void zero_sent() { zero_owed_ = false; }
  bool zero_owed() const { return zero_owed_; }

  bool running() const { return running_; }
  const std::string & direction() const { return direction_; }
  /// The planned end of the running jog (1 s after the last tap).
  Clock::time_point until() const { return until_; }
  /// When the worker thread sends the zero if the GUI thread has not: the planned end plus
  /// kJogDeadlineGrace.
  Clock::time_point deadline() const { return until_ + kJogDeadlineGrace; }

private:
  JogFacts facts_at(Clock::time_point now) const;

  bool running_ = false;
  std::string direction_;
  Clock::time_point first_tap_{};
  Clock::time_point until_{};
  Clock::time_point next_send_{};
  std::size_t messages_ = 0;
  bool zero_owed_ = false;
  std::size_t tries_ = 0;
  Clock::time_point next_try_{};
};

/// @brief A zero velocity that does not depend on the GUI thread.
///
/// The host arms it with the deadline of a jog and an action that publishes one zero; a worker
/// thread (started by the first arm) runs the action when the deadline passes and the host has not
/// disarmed it. The GUI thread never waits for the worker: arm(), disarm() and take_fired() hold
/// the state lock for a few instructions, and the worker never holds it while the action runs.
/// The destructor waits at most 250 ms for the worker to leave. A worker that is still inside its
/// action is let go of (it owns its state and ends by itself); the library that holds the code is
/// pinned in memory first, so that the action can finish even when the plugin is unloaded.
/// The action must own everything it touches (it runs on another thread, possibly after the host
/// object that armed it has gone on).
class JogDeadline
{
public:
  using Clock = std::chrono::steady_clock;
  /// Publishes the zero; returns the reason it did not go out (empty: it went out).
  using Action = std::function<std::string()>;

  /// What the GUI thread reads after the worker acted.
  struct Fired
  {
    bool fired = false;
    std::string failure;
  };

  JogDeadline();
  ~JogDeadline();
  JogDeadline(const JogDeadline &) = delete;
  JogDeadline & operator=(const JogDeadline &) = delete;

  /// Arms the worker for @p deadline; a non-empty @p action replaces the one kept. A result that
  /// the GUI thread has not taken yet is dropped (a new jog supersedes it).
  void arm(Clock::time_point deadline, Action action = {});
  /// The worker does nothing until the next arm(). An action that already runs is not stopped.
  void disarm();
  /// The result of the action that ran since the last call, once.
  Fired take_fired();
  bool armed() const;

  /// How many workers were let go of at a destructor, in this process.
  static int detached_workers();

private:
  struct State
  {
    std::mutex mutex;
    std::condition_variable wake;
    bool stop = false;
    bool done = false;
    bool armed = false;
    Clock::time_point deadline{};
    Action action;
    Fired fired;
  };

  static void run(const std::shared_ptr<State> & state);

  std::shared_ptr<State> state_;
  std::thread thread_;
};

}  // namespace qar_rviz_streaming

#endif  // QAR_RVIZ_STREAMING__AR_VELOCITY_GUARD_HPP_
