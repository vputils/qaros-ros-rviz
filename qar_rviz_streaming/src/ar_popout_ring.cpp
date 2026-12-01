// Copyright 2026 QuaternAR
// SPDX-License-Identifier: MIT

#include "qar_rviz_streaming/ar_popout_ring.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>
#include <utility>

#include "qar_rviz_streaming/ar_control_panel_placement.hpp"

namespace qar_rviz_streaming
{
namespace
{

/// The updates of an animated move and the time between them: the rule of
/// qar_qt_streaming::PoseMotion.
constexpr int kAnimatedSteps = 5;
constexpr double kStepSeconds = 0.05;
constexpr double kFractions[kAnimatedSteps] = {0.36, 0.64, 0.84, 0.96, 1.0};

long long milliseconds_between(Clock::time_point from, Clock::time_point to)
{
  return static_cast<long long>(
    std::chrono::duration_cast<std::chrono::milliseconds>(to - from).count());
}

/// The panels closer to the head than this are not placed round it.
constexpr double kMinRingRadiusM = 0.05;
constexpr double kPi = 3.14159265358979323846;

/// The distance from @p head to @p at in the floor plane.
double floor_distance(const QarVector3 & head, const QarVector3 & at)
{
  const double dx = static_cast<double>(at.x) - head.x;
  const double dz = static_cast<double>(at.z) - head.z;
  return std::sqrt(dx * dx + dz * dz);
}

/// One panel the place of the next pop-out is worked out from, in the order the places were asked
/// for.
struct Standing
{
  std::uint64_t order = 0;
  const QarPose * pose = nullptr;
  std::string name;
};

/// The pose a fraction @p f of the way from @p a to @p b: the position linearly, the orientation
/// by a normalised linear interpolation of the quaternion along the shorter arc.
QarPose lerp_pose(const QarPose & a, const QarPose & b, double f)
{
  const double t = std::isfinite(f) ? std::clamp(f, 0.0, 1.0) : 1.0;
  QarPose out{};
  out.position.x = static_cast<float>(a.position.x + (b.position.x - a.position.x) * t);
  out.position.y = static_cast<float>(a.position.y + (b.position.y - a.position.y) * t);
  out.position.z = static_cast<float>(a.position.z + (b.position.z - a.position.z) * t);
  const double dot = static_cast<double>(a.orientation.x) * b.orientation.x +
    static_cast<double>(a.orientation.y) * b.orientation.y +
    static_cast<double>(a.orientation.z) * b.orientation.z +
    static_cast<double>(a.orientation.w) * b.orientation.w;
  const double sign = dot < 0.0 ? -1.0 : 1.0;
  double x = a.orientation.x + (sign * b.orientation.x - a.orientation.x) * t;
  double y = a.orientation.y + (sign * b.orientation.y - a.orientation.y) * t;
  double z = a.orientation.z + (sign * b.orientation.z - a.orientation.z) * t;
  double w = a.orientation.w + (sign * b.orientation.w - a.orientation.w) * t;
  const double length = std::sqrt(x * x + y * y + z * z + w * w);
  if (length > 1e-12) {
    x /= length;
    y /= length;
    z /= length;
    w /= length;
  } else {
    x = a.orientation.x;
    y = a.orientation.y;
    z = a.orientation.z;
    w = a.orientation.w;
  }
  out.orientation = QarQuaternion{
    static_cast<float>(x), static_cast<float>(y), static_cast<float>(z), static_cast<float>(w)};
  return out;
}

/// @p pose moved @p meters along the +Z axis of its panel space: away from a viewer who faces the
/// panel.
QarPose behind(const QarPose & pose, float meters)
{
  const double x = pose.orientation.x;
  const double y = pose.orientation.y;
  const double z = pose.orientation.z;
  const double w = pose.orientation.w;
  QarPose out = pose;
  out.position.x += static_cast<float>(meters * 2.0 * (x * z + w * y));
  out.position.y += static_cast<float>(meters * 2.0 * (y * z - w * x));
  out.position.z += static_cast<float>(meters * (1.0 - 2.0 * (x * x + y * y)));
  return out;
}

bool holds_topic(RingSlotState state)
{
  return state == RingSlotState::Loading || state == RingSlotState::Showing ||
         state == RingSlotState::Shown || state == RingSlotState::Returning;
}

}  // namespace

const char * to_string(RingSlotState state)
{
  switch (state) {
    case RingSlotState::Creating: return "creating";
    case RingSlotState::Spare: return "spare";
    case RingSlotState::Loading: return "loading";
    case RingSlotState::Showing: return "showing";
    case RingSlotState::Shown: return "shown";
    case RingSlotState::Returning: return "returning";
    case RingSlotState::None: break;
  }
  return "none";
}

ArPopoutRing::ArPopoutRing(qar_ar_core::IQarUrlPanelFactory & factory, RingConfig config)
: factory_(factory), config_(std::move(config))
{
  // The ring panels are made ahead and navigated while hidden, whichever way the Topics panel
  // gets its pages.
  if (config_.policy == WebPanelUpdate::Frames) {
    config_.policy = WebPanelUpdate::Buffer;
  }
}

void ArPopoutRing::set_topics_placement(const qar_ar_core::UrlPanelPlacement & placement)
{
  topics_ = placement;
}

void ArPopoutRing::note_pose_read(int slot, const QarPose & pose)
{
  if (slot >= 0 && slot < kRingPanels) {
    slots_[static_cast<std::size_t>(slot)].read_pose = pose;
  }
}

void ArPopoutRing::set_spare_url(const std::string & url)
{
  spare_url_ = url;
}

void ArPopoutRing::want_spare(Clock::time_point now)
{
  (void)now;
  if (config_.policy == WebPanelUpdate::Buffer) {
    spare_wanted_ = true;
  }
}

std::string ArPopoutRing::name_of(int slot) const
{
  const std::string & named = config_.common_names[static_cast<std::size_t>(slot)];
  return named.empty() ? "topics-ring:" + std::to_string(slot + 1) : named;
}

std::vector<int> ArPopoutRing::occupied_steps(const std::string & cid) const
{
  std::vector<int> steps;
  for (const Slot & s : slots_) {
    const bool taken = holds_topic(s.state) ||
      (s.state == RingSlotState::Creating && !s.cid.empty());
    if (taken && s.cid != cid && s.step > 0) {
      steps.push_back(s.step);
    }
  }
  for (const Reservation & r : reservations_) {
    if (r.cid != cid && r.step > 0) {
      steps.push_back(r.step);
    }
  }
  return steps;
}

ArPopoutRing::Reservation * ArPopoutRing::find_reservation(const std::string & cid)
{
  for (Reservation & r : reservations_) {
    if (r.cid == cid) {
      return &r;
    }
  }
  return nullptr;
}

const ArPopoutRing::Reservation * ArPopoutRing::find_reservation(const std::string & cid) const
{
  for (const Reservation & r : reservations_) {
    if (r.cid == cid) {
      return &r;
    }
  }
  return nullptr;
}

ArPopoutRing::Reservation & ArPopoutRing::ensure_reservation(
  const std::string & cid, const std::optional<QarPose> & saved, Clock::time_point now)
{
  if (Reservation * held = find_reservation(cid)) {
    held->until = now + config_.reservation_ttl;
    return *held;
  }
  Reservation r;
  r.cid = cid;
  r.order = next_order_++;
  r.until = now + config_.reservation_ttl;
  if (saved.has_value()) {
    r.place = *saved;
  } else if (place_by_head(cid, r.place, r.note)) {
    r.step = static_cast<int>(occupied_steps(cid).size()) + 1;
  } else {
    r.place = popout_place(
      topics_.pose, topics_.size, occupied_steps(cid), &r.step, viewer_, &r.left_sign);
  }
  reservations_.push_back(std::move(r));
  return reservations_.back();
}

bool ArPopoutRing::reserve_place(
  const std::string & cid, const std::optional<QarPose> & saved, Clock::time_point now)
{
  if (cid.empty() || slot_of(cid) >= 0) {
    return false;
  }
  ensure_reservation(cid, saved, now);
  return true;
}

void ArPopoutRing::cancel_reservation(const std::string & cid)
{
  reservations_.erase(
    std::remove_if(
      reservations_.begin(), reservations_.end(),
      [&cid](const Reservation & r) {return r.cid == cid;}),
    reservations_.end());
}

std::optional<QarPose> ArPopoutRing::reserved_place(const std::string & cid) const
{
  const Reservation * held = find_reservation(cid);
  return held != nullptr ? std::optional<QarPose>(held->place) : std::nullopt;
}

int ArPopoutRing::pick_slot(const std::function<bool(int)> & free_in_state) const
{
  const bool in_place = config_.policy == WebPanelUpdate::InPlace;
  int fallback = -1;
  for (int slot = 0; slot < kRingPanels; ++slot) {
    const Slot & s = slots_[static_cast<std::size_t>(slot)];
    const bool busy =
      holds_topic(s.state) || (s.state == RingSlotState::Creating && !s.cid.empty());
    if (busy || (free_in_state && !free_in_state(slot))) {
      continue;
    }
    if (!in_place && s.state == RingSlotState::Spare) {
      return slot;
    }
    if (fallback < 0) {
      fallback = slot;
    }
  }
  return fallback;
}

RingSlotState ArPopoutRing::state(int slot) const
{
  return slot >= 0 && slot < kRingPanels ? slots_[static_cast<std::size_t>(slot)].state :
         RingSlotState::None;
}

std::string ArPopoutRing::content(int slot) const
{
  if (slot < 0 || slot >= kRingPanels) {
    return std::string();
  }
  const Slot & s = slots_[static_cast<std::size_t>(slot)];
  return holds_topic(s.state) ? s.cid : std::string();
}

int ArPopoutRing::slot_of(const std::string & cid) const
{
  for (int slot = 0; slot < kRingPanels; ++slot) {
    const Slot & s = slots_[static_cast<std::size_t>(slot)];
    const bool popped = holds_topic(s.state) || s.state == RingSlotState::Creating;
    if (!cid.empty() && s.cid == cid && popped) {
      return slot;
    }
  }
  return -1;
}

bool ArPopoutRing::slot_ready(int slot) const
{
  if (slot < 0 || slot >= kRingPanels) {
    return false;
  }
  const RingSlotState current = slots_[static_cast<std::size_t>(slot)].state;
  return current == RingSlotState::Spare ||
         (config_.policy == WebPanelUpdate::InPlace && current == RingSlotState::None);
}

std::size_t ArPopoutRing::in_use() const
{
  std::size_t count = 0;
  for (const Slot & s : slots_) {
    const bool made_for_topic = s.state == RingSlotState::Creating && !s.cid.empty();
    count += (holds_topic(s.state) || made_for_topic) ? 1u : 0u;
  }
  return count;
}

bool ArPopoutRing::make(
  int slot, bool hidden, const std::string & url, const qar_ar_core::UrlPanelPlacement & placement,
  Clock::time_point now)
{
  Slot & s = slots_[static_cast<std::size_t>(slot)];
  qar_ar_core::UrlPanelDesc desc;
  desc.url = url;
  desc.display_name = config_.display_name;
  desc.placement = placement;
  desc.common_name = name_of(slot);
  desc.start_hidden = hidden;
  std::shared_ptr<qar_ar_core::IQarUrlPanelAdapter> adapter = factory_.create_url_panel(desc);
  if (!adapter) {
    s.retry_at = now + config_.retry;
    if (!s.create_failed) {
      s.create_failed = true;
      log_.push_back(
        "AR PANELS: could not make '" + desc.common_name + "' - " + factory_.last_error() +
        "; trying again every " + std::to_string(config_.retry.count() / 1000) + " s");
    }
    return false;
  }
  s.adapter = std::move(adapter);
  s.state = RingSlotState::Creating;
  s.url = url;
  s.made_hidden = hidden;
  s.create_failed = false;
  ++counters_.attempts;
  return true;
}

void ArPopoutRing::send_pose(Slot & s, const QarPose & pose)
{
  qar_ar_core::UrlPanelPlacement placement = topics_;
  placement.pose = pose;
  s.adapter->set_placement(placement);
  s.current = pose;
}

void ArPopoutRing::start_motion(
  Slot & s, const QarPose & from, const QarPose & to, Clock::time_point now)
{
  s.motion = Motion{};
  s.motion.active = true;
  s.motion.animated = mode_ == RingMotion::Animated;
  s.motion.from = from;
  s.motion.to = to;
  s.motion.start = now;
}

bool ArPopoutRing::step_motion(Slot & s, Clock::time_point now, QarPose & out)
{
  Motion & m = s.motion;
  if (!m.active) {
    return false;
  }
  if (!m.animated) {
    out = m.to;
    m.reached = 1;
    m.sent = 1;
    m.active = false;
    return true;
  }
  const double elapsed = std::chrono::duration<double>(now - m.start).count();
  int step = 0;
  if (elapsed > 0.0) {
    step = static_cast<int>(std::floor(elapsed / kStepSeconds + 1e-6));
  }
  step = std::min(step, kAnimatedSteps);
  if (step <= m.reached) {
    return false;
  }
  m.reached = step;
  ++m.sent;
  out = step >= kAnimatedSteps ? m.to : lerp_pose(m.from, m.to, kFractions[step - 1]);
  if (step >= kAnimatedSteps) {
    m.active = false;
  }
  return true;
}

PopOutResult ArPopoutRing::pop_out(
  int slot, const std::string & cid, const std::string & url, const std::string & display_name,
  const qar_ar_core::UrlPanelPlacement & from, const std::optional<QarPose> & to,
  Clock::time_point now, std::string & why, bool restore)
{
  why.clear();
  if (slot < 0 || slot >= kRingPanels) {
    why = "no such pop-out panel";
    return PopOutResult::Refused;
  }
  if (cid.empty()) {
    why = "a topic needs a content id";
    return PopOutResult::Refused;
  }
  if (slot_of(cid) >= 0) {
    cancel_reservation(cid);
    why = "already popped out";
    return PopOutResult::Refused;
  }
  Slot & s = slots_[static_cast<std::size_t>(slot)];
  if (holds_topic(s.state) || (s.state == RingSlotState::Creating && !s.cid.empty())) {
    why = "that panel is in use";
    return PopOutResult::Refused;
  }
  const bool in_place = config_.policy == WebPanelUpdate::InPlace;
  // The place: the saved one, or the reserved one (worked out now when the press did not reserve
  // it): left of the left-most panel as the head sees it, or the first step left of the pop-outs
  // on show in the plane of the Topics panel. It is kept until the pop-out starts or is refused, so
  // that the next press stands beside it.
  const Reservation reserved = ensure_reservation(cid, to, now);
  int step = to.has_value() ? 0 : reserved.step;
  double left_sign = to.has_value() ? 1.0 : reserved.left_sign;
  std::string note = to.has_value() ? std::string() : reserved.note;
  const QarPose place = to.has_value() ? *to : reserved.place;
  qar_ar_core::UrlPanelPlacement start = from;
  if (restore && !to.has_value()) {
    start.pose = place;  // a restore appears where it belongs: no motion to see
  }
  const auto take = [&]() {
      s.cid = cid;
      s.from = start.pose;
      s.to = place;
      s.step = step;
      s.left_sign = left_sign;
      s.order = reserved.order;
      s.place_note = note;
      s.read_pose.reset();
      s.current = start.pose;
      s.pressed = now;
      s.how.clear();
      s.not_ready = false;
      s.restore_cid.clear();
      s.wanted = false;
      s.motion = Motion{};
    };
  if (in_place && s.state == RingSlotState::None) {
    // A panel that does not exist is made at the press, visible at the pose of the Topics panel
    // with the topic's page.
    qar_ar_core::UrlPanelPlacement placement = start;
    if (!make(slot, false, url, placement, now)) {
      cancel_reservation(cid);
      why = "the pop-out panel could not be made: " + factory_.last_error();
      return PopOutResult::Refused;
    }
    take();
    cancel_reservation(cid);
    s.on_show = true;
    s.note = "made at the press";
    s.url = url;
    s.display = display_name;
    log_place(slot);
    return PopOutResult::Started;
  }
  if (s.state != RingSlotState::Spare) {
    // Made ahead, not ready yet.
    s.wanted = true;
    spare_wanted_ = true;
    if (!s.not_ready) {
      s.not_ready = true;
      s.not_ready_since = now;
      s.not_ready_first = now;
      s.restore_cid = restore ? cid : std::string();
      return PopOutResult::NotReady;
    }
    // A press waits 3 s from the moment the Create of ITS panel is asked (the panels are made one
    // at a time, so a slot that waits for the turn behind another Create does not count), within
    // press_wait_cap in all; a restore (nobody pressed) waits for its own bound.
    if (!restore && s.state == RingSlotState::None &&
      std::any_of(
        slots_.begin(), slots_.end(),
        [](const Slot & other) {return other.state == RingSlotState::Creating;}))
    {
      s.not_ready_since = now;
    }
    const std::chrono::milliseconds bound = restore ? config_.restore_wait :
      config_.not_ready_after;
    const bool capped = !restore && now - s.not_ready_first >= config_.press_wait_cap;
    if (capped || now - s.not_ready_since >= bound) {
      const Clock::time_point began = capped ? s.not_ready_first : s.not_ready_since;
      s.not_ready = false;
      s.restore_cid.clear();
      cancel_reservation(cid);
      why = restore ? kRefusalRestoreNotReady : kRefusalPopOutNotReady;
      log_.push_back(
        "AR POP-OUT: " + name_of(slot) + " not ready after " +
        std::to_string(milliseconds_between(began, now)) + " ms" +
        (restore ? " (restore)" : ""));
      return PopOutResult::Refused;
    }
    return PopOutResult::NotReady;
  }
  take();
  cancel_reservation(cid);
  s.state = RingSlotState::Loading;
  s.load_since = now;
  s.on_show = false;
  s.note.clear();
  if (in_place && config_.navigate_visible) {
    // The experiment: the panel is shown with its old page and navigated while it is visible.
    s.adapter->set_placement(start);
    s.adapter->set_state(QAR_GUI_PANEL_STATE_VISIBLE);
    s.on_show = true;
    s.note = "show then navigate";
  } else if (in_place) {
    s.note = "navigate then show";
  }
  bool navigated = false;
  if (s.url != url || (in_place && config_.navigate_visible)) {
    s.adapter->navigate(url);
    ++counters_.navigates;
    s.url = url;
    navigated = true;
  }
  s.adapter->set_display_name(display_name);
  if (!in_place) {
    spare_wanted_ = true;
  }
  log_place(slot);
  if (!navigated) {
    // The panel still holds the page of this topic: no viewer will report, nothing to wait for.
    begin_show(slot, now, "page kept");
  }
  return PopOutResult::Started;
}

void ArPopoutRing::log_place(int slot)
{
  const Slot & s = slots_[static_cast<std::size_t>(slot)];
  char numbers[96];
  std::snprintf(
    numbers, sizeof(numbers), "(%.2f, %.2f, %.2f)", static_cast<double>(s.to.position.x),
    static_cast<double>(s.to.position.y), static_cast<double>(s.to.position.z));
  if (!s.place_note.empty()) {
    char yaw[32];
    std::snprintf(yaw, sizeof(yaw), " yaw %.0f", yaw_degrees(s.to));
    log_.push_back("AR POP-OUT: " + s.cid + " " + s.place_note + " " + numbers + yaw);
    return;
  }
  log_.push_back(
    "AR POP-OUT: " + s.cid + " place " +
    (s.step > 0 ? "step " + std::to_string(s.step) + " left = " +
    (s.left_sign < 0.0 ? "-X" : "+X") : std::string("saved")) + " " + numbers);
}

bool ArPopoutRing::place_by_head(const std::string & cid, QarPose & place, std::string & note) const
{
  if (!viewer_.has_value()) {
    return false;
  }
  const double width = topics_.size.width_meters;
  // The pop-outs that are, or are about to be, on show, and the places that are reserved for
  // pop-outs whose panel is not on show yet (they stand as if it were), in the order the places
  // were asked for.
  std::vector<Standing> standing;
  for (int other = 0; other < kRingPanels; ++other) {
    const Slot & s = slots_[static_cast<std::size_t>(other)];
    const bool present = s.cid != cid && !s.cid.empty() && s.state != RingSlotState::Returning &&
      (holds_topic(s.state) || s.state == RingSlotState::Creating);
    if (present) {
      const QarPose * pose = s.read_pose.has_value() ? &*s.read_pose : &s.to;
      standing.push_back({s.order, pose, name_of(other)});
    }
  }
  for (const Reservation & r : reservations_) {
    if (r.cid != cid) {
      standing.push_back({r.order, &r.place, "reserved " + r.cid});
    }
  }
  std::stable_sort(
    standing.begin(), standing.end(),
    [](const Standing & a, const Standing & b) {return a.order < b.order;});
  // The angle of each panel round the head, in degrees to its left of the Topics panel, counted
  // past the half turn and past the full turn: each is read as the turn from the left-most so far
  // (the Topics panel at first) that is within half a turn, so a ring of pop-outs round a close
  // head keeps counting up, and a panel the person moved to the right keeps a negative angle
  // however far, without shifting the reference of the ones after it. The left-most is the one
  // with the largest angle.
  const QarPose * reference = &topics_.pose;
  std::string name = "topics";
  double leftmost = 0.0;
  for (const Standing & other : standing) {
    double angle = left_angle_deg(*viewer_, topics_.pose.position, other.pose->position);
    while (angle - leftmost > 180.0) {
      angle -= 360.0;
    }
    while (leftmost - angle > 180.0) {
      angle += 360.0;
    }
    if (angle > leftmost) {
      leftmost = angle;
      reference = other.pose;
      name = other.name;
    }
  }
  // Past a full turn the next panel would stand on the Topics panel: it stands one panel height
  // and gap higher instead (a second ring), the same angle and radius round the head, so no
  // panel hides another. The reference of a panel on a further ring is worked out on the first.
  const double pitch = width + kBesideGapM;
  const double rise = static_cast<double>(topics_.size.height_meters) + kBesideGapM;
  const double base_radius = floor_distance(*viewer_, topics_.pose.position);
  const double nominal_turn_deg =
    std::min(pitch / std::max(base_radius, kMinRingRadiusM), 0.5 * kPi) * 180.0 / kPi;
  const auto ring_of = [&](double angle) {
      return angle <= 0.0 ? 0 :
             static_cast<int>(std::floor((angle + 0.9 * nominal_turn_deg) / 360.0));
    };
  QarPose base_reference = *reference;
  const int reference_ring = ring_of(leftmost);
  if (reference_ring > 0) {
    base_reference.position.y -= static_cast<float>(reference_ring * rise);
  }
  if (!place_beside(*viewer_, base_reference, width, width, BesideSide::Left, place)) {
    return false;
  }
  const int ring = ring_of(
    leftmost + left_angle_deg(*viewer_, base_reference.position, place.position));
  if (ring > 0) {
    place.position.y += static_cast<float>(ring * rise);
  }
  note = "for " + (presser_.empty() ? std::string("the viewer") : presser_) + " left of '" + name +
    "'";
  return true;
}

void ArPopoutRing::begin_show(int slot, Clock::time_point now, const std::string & how)
{
  Slot & s = slots_[static_cast<std::size_t>(slot)];
  s.how = how;
  if (how == "timeout") {
    ++counters_.timeouts;
  } else {
    ++counters_.swaps;
  }
  if (mode_ == RingMotion::Step) {
    // One update before the show: the panel appears at its slot.
    send_pose(s, s.to);
    if (!s.on_show) {
      s.adapter->set_state(QAR_GUI_PANEL_STATE_VISIBLE);
      s.on_show = true;
    }
    s.state = RingSlotState::Shown;
    std::string line = "AR POP-OUT: " + s.cid + " -> slot " + std::to_string(slot + 1) + " in " +
      std::to_string(milliseconds_between(s.pressed, now)) + " ms (" + how + ")";
    if (!s.note.empty()) {
      line += " [" + s.note + "]";
    }
    log_.push_back(line);
    log_.push_back(
      "AR MOTION: " + name_of(slot) + " 1 steps in 0 ms (step)");
    return;
  }
  send_pose(s, s.from);
  if (!s.on_show) {
    s.adapter->set_state(QAR_GUI_PANEL_STATE_VISIBLE);
    s.on_show = true;
  }
  s.state = RingSlotState::Showing;
  start_motion(s, s.from, s.to, now);
}

void ArPopoutRing::on_page_connected(const std::string & cid, Clock::time_point now)
{
  const int slot = slot_of(cid);
  if (slot >= 0 && slots_[static_cast<std::size_t>(slot)].state == RingSlotState::Loading) {
    begin_show(slot, now, "page connected");
  }
}

void ArPopoutRing::hide_now(int slot)
{
  Slot & s = slots_[static_cast<std::size_t>(slot)];
  if (s.adapter) {
    s.adapter->set_state(QAR_GUI_PANEL_STATE_HIDDEN);
  }
  s.state = s.adapter ? RingSlotState::Spare : RingSlotState::None;
  s.cid.clear();
  s.on_show = false;
  s.motion = Motion{};
  s.note.clear();
  s.place_note.clear();
  s.read_pose.reset();
  s.step = 0;
  s.order = 0;
}

void ArPopoutRing::finish_return(int slot, Clock::time_point now)
{
  Slot & s = slots_[static_cast<std::size_t>(slot)];
  const std::string cid = s.cid;
  const long long ms = milliseconds_between(s.pressed, now);
  hide_now(slot);
  log_.push_back(
    "AR POP-OUT: " + cid + " back from slot " + std::to_string(slot + 1) + " after " +
    std::to_string(ms) + " ms");
}

void ArPopoutRing::forget_restore(const std::string & cid)
{
  for (Slot & s : slots_) {
    if (!cid.empty() && s.restore_cid == cid) {
      s.restore_cid.clear();
      s.not_ready = false;
    }
  }
}

void ArPopoutRing::back(const std::string & cid, const QarPose & to_topics, Clock::time_point now)
{
  forget_restore(cid);
  cancel_reservation(cid);
  const int slot = slot_of(cid);
  if (slot < 0) {
    return;
  }
  Slot & s = slots_[static_cast<std::size_t>(slot)];
  s.pressed = now;
  if (s.state == RingSlotState::Creating) {
    // Made at the press and not yet reported: the panel is hidden when its result comes.
    s.cid.clear();
    s.step = 0;
    return;
  }
  if (s.state == RingSlotState::Loading || mode_ == RingMotion::Step) {
    const std::string moved = s.cid;
    hide_now(slot);
    log_.push_back("AR POP-OUT: " + moved + " back from slot " + std::to_string(slot + 1));
    return;
  }
  if (s.state == RingSlotState::Returning) {
    return;
  }
  s.state = RingSlotState::Returning;
  start_motion(s, s.current, to_topics, now);
}

void ArPopoutRing::remove(const std::string & cid, Clock::time_point now)
{
  (void)now;
  forget_restore(cid);
  cancel_reservation(cid);
  const int slot = slot_of(cid);
  if (slot < 0) {
    return;
  }
  Slot & s = slots_[static_cast<std::size_t>(slot)];
  if (s.state == RingSlotState::Creating) {
    s.cid.clear();
    s.step = 0;
    return;
  }
  hide_now(slot);
  log_.push_back("AR POP-OUT: " + cid + " removed from slot " + std::to_string(slot + 1));
}

void ArPopoutRing::drain(int slot, Clock::time_point now)
{
  Slot & s = slots_[static_cast<std::size_t>(slot)];
  if (!s.adapter) {
    return;
  }
  std::vector<qar_ar_core::PanelOpResult> results;
  s.adapter->drain_results(results);
  for (const qar_ar_core::PanelOpResult & result : results) {
    if (result.op != qar_ar_core::PanelOpResult::Op::Create) {
      continue;
    }
    if (!result.ok) {
      log_.push_back(
        "AR PANELS: '" + name_of(slot) + "' could not be made - " + result.error);
      s.adapter.reset();
      s.state = RingSlotState::None;
      if (!s.cid.empty()) {
        cancel_reservation(s.cid);
        failed_.push_back(s.cid);
      }
      if (!s.restore_cid.empty()) {
        // A restore that waits for this panel ends with the failure: its tab returns.
        cancel_reservation(s.restore_cid);
        failed_.push_back(s.restore_cid);
        s.restore_cid.clear();
        s.wanted = false;
        s.not_ready = false;
      }
      s.cid.clear();
      s.step = 0;
      s.retry_at = now + config_.retry;
      s.create_failed = true;
      return;
    }
    // A panel counts as made when its Create result is OK, not when the factory gave the adapter.
    ++counters_.made;
    if (result.reattached) {
      ++counters_.reattached;
    }
    log_.push_back(
      "AR PANELS: made '" + name_of(slot) + "' " + (s.made_hidden ? "hidden" : "visible") + " (" +
      std::to_string(counters_.made) + " web panels in the ring)");
    if (s.cid.empty()) {
      s.state = RingSlotState::Spare;
      if (!s.made_hidden) {
        s.adapter->set_state(QAR_GUI_PANEL_STATE_HIDDEN);
        s.on_show = false;
      }
    } else {
      // Made at the press: it shows the topic's page already.
      s.state = RingSlotState::Loading;
      s.load_since = now;
      s.adapter->set_display_name(s.display);
    }
  }
}

void ArPopoutRing::make_needed(Clock::time_point now)
{
  if (config_.policy != WebPanelUpdate::Buffer || spare_url_.empty()) {
    return;
  }
  for (const Slot & s : slots_) {
    if (s.state == RingSlotState::Creating) {
      return;  // one creation at a time
    }
  }
  qar_ar_core::UrlPanelPlacement placement = topics_;
  placement.pose = behind(topics_.pose, config_.spare_behind_m);
  for (int slot = 0; slot < kRingPanels; ++slot) {
    const Slot & s = slots_[static_cast<std::size_t>(slot)];
    if (s.state == RingSlotState::None && s.wanted && now >= s.retry_at) {
      make(slot, true, spare_url_, placement, now);
      return;
    }
  }
  if (!spare_wanted_ || in_use() >= static_cast<std::size_t>(kRingPanels)) {
    return;
  }
  for (const Slot & s : slots_) {
    if (s.state == RingSlotState::Spare) {
      return;  // one is ready
    }
  }
  for (int slot = 0; slot < kRingPanels; ++slot) {
    const Slot & s = slots_[static_cast<std::size_t>(slot)];
    if (s.state == RingSlotState::None && now >= s.retry_at) {
      make(slot, true, spare_url_, placement, now);
      return;
    }
  }
}

void ArPopoutRing::tick(Clock::time_point now, RingMotion mode)
{
  mode_ = mode;
  reservations_.erase(
    std::remove_if(
      reservations_.begin(), reservations_.end(),
      [now](const Reservation & r) {return now >= r.until;}),
    reservations_.end());
  for (int slot = 0; slot < kRingPanels; ++slot) {
    drain(slot, now);
  }
  make_needed(now);
  for (int slot = 0; slot < kRingPanels; ++slot) {
    Slot & s = slots_[static_cast<std::size_t>(slot)];
    if (s.state == RingSlotState::Loading && now - s.load_since >= config_.load_timeout) {
      begin_show(slot, now, "timeout");
    }
    QarPose pose{};
    if ((s.state == RingSlotState::Showing || s.state == RingSlotState::Returning) &&
      step_motion(s, now, pose))
    {
      send_pose(s, pose);
      if (!s.motion.active) {
        if (s.state == RingSlotState::Showing) {
          s.state = RingSlotState::Shown;
          std::string line = "AR POP-OUT: " + s.cid + " -> slot " + std::to_string(slot + 1) +
            " in " + std::to_string(milliseconds_between(s.pressed, now)) + " ms (" + s.how + ")";
          if (!s.note.empty()) {
            line += " [" + s.note + "]";
          }
          log_.push_back(line);
          log_.push_back(
            "AR MOTION: " + name_of(slot) + " " + std::to_string(s.motion.sent) + " steps in " +
            std::to_string(milliseconds_between(s.motion.start, now)) + " ms (" +
            (s.motion.animated ? "animated" : "step") + ")");
        } else {
          finish_return(slot, now);
        }
      }
    }
  }
}

void ArPopoutRing::detach_all()
{
  for (Slot & s : slots_) {
    if (s.adapter) {
      s.adapter->set_state(QAR_GUI_PANEL_STATE_HIDDEN);
      s.adapter->detach();
      s.adapter.reset();
    }
    s = Slot{};
  }
  spare_wanted_ = false;
  reservations_.clear();
}

std::vector<std::string> ArPopoutRing::take_failed()
{
  std::vector<std::string> out;
  out.swap(failed_);
  return out;
}

std::vector<std::string> ArPopoutRing::take_log()
{
  std::vector<std::string> out;
  out.swap(log_);
  return out;
}

}  // namespace qar_rviz_streaming
