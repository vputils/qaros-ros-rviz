// Copyright 2026 QuaternAR
// SPDX-License-Identifier: MIT

#ifndef QAR_RVIZ_STREAMING__AR_POPOUT_RING_HPP_
#define QAR_RVIZ_STREAMING__AR_POPOUT_RING_HPP_

/// @file ar_popout_ring.hpp
/// @brief The web panels that a topic of the Topics panel can be popped out into: made one at a
/// time before they are needed, kept hidden, moved out of the Topics panel and back. A state
/// machine over qar_ar_core::IQarUrlPanelAdapter; no Qt, no clock of its own, no wait.
///
/// A ring panel shows the topic's own page. A page change of a panel that is on show can crash the
/// QarOS browser, so with the policy @ref WebPanelUpdate::Buffer a panel is made hidden BEFORE it
/// is needed (never at a press), navigated while it is hidden, shown when the page has a viewer
/// (or 1.5 s have passed) and hidden again, with its page, when the topic comes back. With
/// @ref WebPanelUpdate::InPlace nothing is made ahead: a panel is made at the first pop-out that
/// needs it, kept, and reused by navigating it.
///
/// ## Panels on demand
///
/// There is room for one panel per tab of the Topics panel (@ref kRingPanels). With Buffer one
/// hidden spare is kept ready: it is made when the Topics panel is shown and again, by the next
/// tick, when a pop-out has taken it (@ref pop_out), never at a press; the ring grows by one
/// panel for every pop-out that is on show. A panel that went back is a spare again and is reused
/// before a new one is made (@ref pick_slot).
///
/// ## Place of a pop-out
///
/// A pop-out reserves its place when it is asked for (@ref reserve_place, or its first
/// @ref pop_out): the next pop-out is placed beside the reserved one, even before the first panel
/// is on show. A reservation ends when its pop-out starts, is refused, goes back or is removed
/// (@ref cancel_reservation), or when nobody asked about it for RingConfig::reservation_ttl.
///
/// ## Pop-out and back
///
///  * pop_out: with Buffer the spare is navigated while it is hidden and named. With InPlace a
///    panel that does not exist is made at the press, visible at the pose of the Topics panel
///    with the topic's page; one that exists is navigated, then shown (or shown, then navigated:
///    @ref RingConfig::navigate_visible).
///  * page connected, or 1.5 s: the panel is placed at the pose of the Topics panel and shown
///    (InPlace: unless it is on show already).
///  * motion: five pose updates 50 ms apart at 36, 64, 84, 96 and 100 % of the way, or one update
///    at the slot (Step).
///  * back: the panel moves to the pose of the Topics panel, then is hidden and is a spare again.
///
/// The steps are the ones of qar_qt_streaming::PoseMotion, with the same fractions and the same
/// rule: the step is chosen by the time of the call, a late call sends the newest step.
///
/// Both policies log the same lines and count the same events.

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "qar_ar_core/qar_url_panel.hpp"

#include "qar_rviz_streaming/ar_topics_buffer.hpp"

namespace qar_rviz_streaming
{

/// Panels the ring can hold: one for every tab of the Topics panel (ar_topics::kMaxTopics).
constexpr int kRingPanels = 12;
constexpr const char * kRefusalPopOutNotReady = "The pop-out panel is not ready yet: press again";
constexpr const char * kRefusalRestoreNotReady = "The pop-out panel was not made in time";
/// How long a pop-out that nobody pressed (a restore of the layout, a re-join) waits for its
/// panel: the panels are made one at a time behind every other QarOS task, so the 3 s of a press
/// do not apply.
constexpr std::chrono::milliseconds kRestoreWait{90000};

enum class RingSlotState : std::uint8_t
{
  None = 0,   ///< no panel
  Creating,   ///< the factory made it and its Create result is not in
  Spare,      ///< hidden, ready for the next topic
  Loading,    ///< navigated or made with the topic's page, waiting for the page to connect
  Showing,    ///< shown, moving out to its slot
  Shown,      ///< at its slot
  Returning   ///< moving back to the Topics pose
};
/// "none", "creating", "spare", "loading", "showing", "shown", "returning"
const char * to_string(RingSlotState state);

/// How the pose of a panel changes: in five steps, or in one.
enum class RingMotion : std::uint8_t { Animated = 0, Step };

enum class PopOutResult : std::uint8_t
{
  Started = 0,  ///< the panel takes the topic
  NotReady,     ///< the panel is still being made: ask again
  Refused       ///< see the reason
};

struct RingConfig
{
  WebPanelUpdate policy = WebPanelUpdate::Buffer;
  /// The stable names of the panels (`topics-ring:1` .. `topics-ring:12`); an empty entry reads
  /// `topics-ring:<slot + 1>`.
  std::array<std::string, kRingPanels> common_names;
  std::string display_name = "Topic";   ///< until a page is set
  std::chrono::milliseconds load_timeout{1500};
  /// A press waits this long for its panel, counted from the moment the Create of that panel is
  /// asked (the panels are made one at a time: a press behind others waits for its turn first).
  std::chrono::milliseconds not_ready_after{3000};
  /// A press never waits longer than this in all, its turn included (a panel that cannot be made).
  std::chrono::milliseconds press_wait_cap{30000};
  std::chrono::milliseconds restore_wait = kRestoreWait;   ///< a restore waits this long
  std::chrono::milliseconds retry{5000};
  float spare_behind_m = 0.02f;   ///< a spare is made this far behind the Topics panel
  /// InPlace, a panel that exists: show it first and navigate it while it is visible. The default
  /// navigates it while it is hidden and shows it when the page has a viewer.
  bool navigate_visible = false;
  /// A reserved place that nobody asked about for this long is given up.
  std::chrono::milliseconds reservation_ttl{10000};
};

class ArPopoutRing
{
public:
  /// @p factory makes the panels and must outlive this object.
  ArPopoutRing(qar_ar_core::IQarUrlPanelFactory & factory, RingConfig config);

  /// The pose and size of the Topics panel: where a spare is made (a little behind it) and where a
  /// move starts and ends. The ring panels have its size.
  void set_topics_placement(const qar_ar_core::UrlPanelPlacement & placement);
  /// The position of the head the pop-outs are laid out for, or none when no head is known; the
  /// host gives the head of the person who pressed (choose_presser()), read at every pop-out.
  /// With a head a pop-out stands beside the left-most panel as that head sees it (place_beside())
  /// and faces the head; without one it stands in the plane of the Topics panel (popout_place()).
  void set_viewer(const std::optional<QarVector3> & viewer) { set_presser(viewer, std::string()); }
  /// As @ref set_viewer, with the words the log says the pop-outs are placed for (for example
  /// `peer 1f3a (gesture)`).
  void set_presser(const std::optional<QarVector3> & head, const std::string & who)
  {
    viewer_ = head;
    presser_ = who;
  }
  /// The pose of the pop-out in @p slot as the Hub reports it now: a panel that the person moved
  /// stands there, not where the ring put it. It is the reference of the next pop-out and is
  /// forgotten when the panel goes back. The pose of the Topics panel comes the same way, through
  /// @ref set_topics_placement.
  void note_pose_read(int slot, const QarPose & pose);
  /// The address of the page a spare shows until it is given a topic's (Buffer).
  void set_spare_url(const std::string & url);

  /// A spare is wanted: the Topics panel was shown, or a spare was taken into use. The panel is
  /// made by the next tick, one at a time, never while one is made and never when every slot is
  /// in use. A no-op with InPlace.
  void want_spare(Clock::time_point now);

  /// Reserves the place of the pop-out of @p cid now, before its panel is on show (the press): the
  /// place @ref pop_out would take, @p saved when a layout holds one, else beside the left-most
  /// panel as the head of @ref set_presser sees it (or in the plane of the Topics panel without a
  /// head), counting every panel on show and every reservation. A second call for the same topic
  /// changes nothing and only keeps the reservation alive. @return false for an empty @p cid, a
  /// topic that is popped out already or a place that cannot be worked out.
  bool reserve_place(
    const std::string & cid, const std::optional<QarPose> & saved, Clock::time_point now);
  /// Gives the reservation of @p cid up (the press failed, was refused or was cancelled); a no-op
  /// without one. @ref remove and @ref back do the same.
  void cancel_reservation(const std::string & cid);
  /// The reserved place of @p cid.
  std::optional<QarPose> reserved_place(const std::string & cid) const;
  /// Reservations that are held now.
  std::size_t reserved_count() const { return reservations_.size(); }

  /// The slot a pop-out should take: with Buffer the lowest hidden spare, else the lowest slot
  /// that is free (its panel is made by the next tick and the press asks again); with InPlace the
  /// lowest free slot. A slot is free when no topic is in it, it is not being made for one and
  /// @p free_in_state (when given) says so; the host passes the test of ArTopicsPanelState.
  /// -1 when there is none.
  int pick_slot(const std::function<bool(int)> & free_in_state = nullptr) const;

  /// @brief Takes the topic @p cid into ring panel @p slot (0 .. kRingPanels - 1; the slot that
  /// ArTopicsPanelState chose, see @ref pick_slot).
  ///
  /// @p url is the topic's own page, @p display_name its name and @p from the pose of the Topics
  /// panel. @p to is the place a saved layout holds for the slot, and the panel keeps it; it wins
  /// over every other rule. Without one the reservation of @p cid is used (made now when there is
  /// none, so a press that waits for its panel keeps its place): with a head (@ref set_presser)
  /// the panel stands left of the panel that is left-most as that head sees it - the Topics panel,
  /// a pop-out on show or a reserved place, at the pose the Hub reported last - turned to face the
  /// head (the line `AR POP-OUT: <topic> for <who> left of '<reference>' (x, y, z) yaw <deg>`
  /// says where). Without a head it stands in the plane of the Topics panel, one step to the left
  /// of the left-most pop-out on show (popout_place(); the line `AR POP-OUT: <topic> place step
  /// <k> left = +X (x, y, z)`). A restore without a saved place appears at its place at once.
  ///
  /// NotReady while the panel of the slot is not made yet (the button reads `Opening ...`); the
  /// same press is Refused with @ref kRefusalPopOutNotReady when 3 s passed since the Create of its
  /// panel was asked (RingConfig::not_ready_after), or when RingConfig::press_wait_cap passed since
  /// the press, whichever comes first. Refused as well: a slot
  /// that is out of range or in use, and a topic that is popped out already.
  ///
  /// With @p restore (a pop-out that nobody pressed: the layout of the RViz configuration, or a
  /// re-join) the 3 s do not apply: the slot stays wanted, and the host asks again at every tick
  /// until the panel takes the topic. The wait ends after RingConfig::restore_wait (Refused with
  /// @ref kRefusalRestoreNotReady), or when the Create result of the panel fails (the topic is then
  /// in @ref take_failed). The reservation of @p cid ends with Started or Refused.
  PopOutResult pop_out(
    int slot, const std::string & cid, const std::string & url, const std::string & display_name,
    const qar_ar_core::UrlPanelPlacement & from, const std::optional<QarPose> & to,
    Clock::time_point now, std::string & why, bool restore = false);

  /// The tab of @p cid returns: the panel moves to @p to_topics (the pose of the Topics panel) and
  /// is hidden. A panel that is still loading is hidden at once. Nothing is navigated or closed.
  void back(const std::string & cid, const QarPose & to_topics, Clock::time_point now);

  /// The topic is gone (removed): its panel is hidden at once and is a spare.
  void remove(const std::string & cid, Clock::time_point now);

  /// The page session of @p cid got a viewer.
  void on_page_connected(const std::string & cid, Clock::time_point now);

  /// Drains the results, makes the panel that is needed, ends a load that ran out of time and
  /// sends the steps of the motions that run.
  void tick(Clock::time_point now, RingMotion mode);

  /// The end of the session: every panel is hidden and let go.
  void detach_all();

  RingSlotState state(int slot) const;
  /// The topic of a slot, or "".
  std::string content(int slot) const;
  /// The slot a topic is popped out into, or -1.
  int slot_of(const std::string & cid) const;
  /// A pop_out into @p slot would start now.
  bool slot_ready(int slot) const;
  /// Panels in use: loading, showing, shown or returning.
  std::size_t in_use() const;
  /// The panels made in this session (the Create results that were OK).
  std::size_t made() const { return counters_.made; }
  const WebPanelCounters & counters() const { return counters_; }
  /// The topics that were taken into a panel which was then not made (InPlace makes it at the
  /// press), and the topics of a restore whose panel could not be made; since the last call. The
  /// host returns their tabs.
  std::vector<std::string> take_failed();
  /// The lines to log since the last call.
  std::vector<std::string> take_log();

private:
  struct Motion
  {
    bool active = false;
    bool animated = true;
    QarPose from{};
    QarPose to{};
    Clock::time_point start{};
    int reached = 0;
    int sent = 0;
  };
  /// The place of a pop-out that is asked for and whose panel is not on show yet.
  struct Reservation
  {
    std::string cid;
    QarPose place{};
    int step = 0;               ///< the step of popout_place() it stands at; 0 = a saved place
    double left_sign = 1.0;
    std::string note;           ///< the log line's words of a place beside a panel, else ""
    Clock::time_point until{};  ///< given up after this
    std::uint64_t order = 0;    ///< the order the places were asked for in (1, 2, ...)
  };
  struct Slot
  {
    std::shared_ptr<qar_ar_core::IQarUrlPanelAdapter> adapter;
    RingSlotState state = RingSlotState::None;
    std::string cid;
    std::string url;
    std::string display;        ///< the title the panel gets when it is made at the press
    std::string how;            ///< what the log says of the load: "page connected" or "timeout"
    QarPose from{};
    QarPose to{};
    QarPose current{};
    int step = 0;               ///< the step of popout_place() it stands at; 0 = a saved place
    double left_sign = 1.0;     ///< +1: laid out along +X of the Topics panel, -1: along -X
    std::uint64_t order = 0;    ///< the order of its place, as of the reservation it came from
    std::string place_note;     ///< the log line's words of a place beside a panel, else ""
    std::optional<QarPose> read_pose;   ///< where the Hub says the panel is, when it said
    Motion motion;
    Clock::time_point pressed{};
    Clock::time_point load_since{};
    Clock::time_point retry_at{};
    Clock::time_point not_ready_since{};   ///< the 3 s of a press count from here
    Clock::time_point not_ready_first{};   ///< the first NotReady of the press
    bool not_ready = false;
    std::string restore_cid;    ///< a restore that waits for this panel
    bool wanted = false;        ///< a pop-out asked for it
    bool create_failed = false;
    bool made_hidden = false;
    bool on_show = false;       ///< the panel is visible while it loads
    std::string note;           ///< the InPlace way, for the log
  };

  bool make(int slot, bool hidden, const std::string & url, const qar_ar_core::UrlPanelPlacement &
    placement, Clock::time_point now);
  void drain(int slot, Clock::time_point now);
  void make_needed(Clock::time_point now);
  void begin_show(int slot, Clock::time_point now, const std::string & how);
  void send_pose(Slot & s, const QarPose & pose);
  void start_motion(Slot & s, const QarPose & from, const QarPose & to, Clock::time_point now);
  bool step_motion(Slot & s, Clock::time_point now, QarPose & out);
  void finish_return(int slot, Clock::time_point now);
  void hide_now(int slot);
  void forget_restore(const std::string & cid);
  std::string name_of(int slot) const;
  void log_place(int slot);
  /// The place beside the left-most panel as the head sees it, the Topics panel, the pop-outs on
  /// show and the reservations of other topics than @p cid counting; false when there is no head
  /// or no circle to stand on.
  bool place_by_head(const std::string & cid, QarPose & place, std::string & note) const;
  /// The steps that the pop-outs on show and the reservations of other topics than @p cid stand
  /// at.
  std::vector<int> occupied_steps(const std::string & cid) const;
  /// Works the place of @p cid out and keeps it; the one that is held already when there is one.
  Reservation & ensure_reservation(
    const std::string & cid, const std::optional<QarPose> & saved, Clock::time_point now);
  Reservation * find_reservation(const std::string & cid);
  const Reservation * find_reservation(const std::string & cid) const;

  qar_ar_core::IQarUrlPanelFactory & factory_;
  RingConfig config_;
  qar_ar_core::UrlPanelPlacement topics_;
  std::string spare_url_;
  std::optional<QarVector3> viewer_;
  std::string presser_;
  std::array<Slot, kRingPanels> slots_;
  std::vector<Reservation> reservations_;
  std::uint64_t next_order_ = 1;
  bool spare_wanted_ = false;
  RingMotion mode_ = RingMotion::Animated;
  WebPanelCounters counters_;
  std::vector<std::string> log_;
  std::vector<std::string> failed_;
};

}  // namespace qar_rviz_streaming

#endif  // QAR_RVIZ_STREAMING__AR_POPOUT_RING_HPP_
