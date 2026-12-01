// Copyright 2026 QuaternAR
// SPDX-License-Identifier: MIT

#include "qar_rviz_streaming/ar_velocity_guard.hpp"

#include <algorithm>
#include <atomic>
#include <exception>
#include <utility>

#if defined(_WIN32)
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#endif

namespace qar_rviz_streaming
{
namespace
{

/// Workers that were let go of at the destructor because their action was still running.
std::atomic<int> g_detached_workers{0};

/// Keeps the library that holds this code loaded for the rest of the process, so that a worker that
/// was let go of can finish its action even when the plugin is unloaded meanwhile. It runs only on
/// that rare path, on the thread of the destructor, never under the loader lock. Only Windows has
/// it; elsewhere the library stays as the loader keeps it.
void pin_this_library()
{
#if defined(_WIN32)
  HMODULE module = nullptr;
  GetModuleHandleExW(
    GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS | GET_MODULE_HANDLE_EX_FLAG_PIN,
    reinterpret_cast<LPCWSTR>(&pin_this_library), &module);
#endif
}

std::string leave_reason(const VelocityPlace & place, int previous)
{
  if (place.place == kVelocityPlaceNone) {
    return place.absent_reason.empty() ? std::string("its page is not shown") : place.absent_reason;
  }
  if (previous == kVelocityPlaceStrip) {
    return "its tab was popped out";
  }
  if (place.place == kVelocityPlaceStrip) {
    return "its tab was popped back";
  }
  return "its tab moved to another pop-out panel";
}

}  // namespace

std::string velocity_leave_line(
  const std::string & topic, const VelocityLeave & leave, const std::string & failure)
{
  std::string line = "AR VELOCITY: " + topic + " page left (" + leave.why + ") - ";
  switch (leave.owed) {
    case VelocityOwed::NothingSent:
      line += "nothing sent from AR, nothing to send";
      break;
    case VelocityOwed::LastWasZero:
      line += "last command zero, nothing to send";
      break;
    case VelocityOwed::SwitchedOff:
      line += "last command not zero, switched off on its page: nothing sent";
      break;
    case VelocityOwed::NoPublisher:
      line += "last command not zero, but there is no publisher";
      break;
    case VelocityOwed::SendZero:
      line += failure.empty() ? "last command not zero: sent one zero velocity"
        : "last command not zero: could not send the zero velocity (" + failure + ")";
      break;
  }
  if (leave.jog_running) {
    line += " (a jog was running)";
  }
  return line;
}

const char * panel_seen_name(PanelSeen seen)
{
  switch (seen) {
    case PanelSeen::Visible:
      return "VISIBLE";
    case PanelSeen::Minimized:
      return "MINIMIZED";
    case PanelSeen::Hidden:
      return "HIDDEN";
    case PanelSeen::Closed:
      return "CLOSED";
    case PanelSeen::Unknown:
      break;
  }
  return "unknown";
}

std::optional<PanelWatch::Change> PanelWatch::update(
  int key, PanelSeen reported, Clock::time_point now)
{
  if (key != key_) {
    key_ = key;
    seen_ = PanelSeen::Unknown;
    since_ = now;
  }
  if (reported == seen_) {
    return std::nullopt;
  }
  Change change;
  change.from = seen_;
  change.to = reported;
  seen_ = reported;
  since_ = now;
  if (reported == PanelSeen::Unknown) {
    return std::nullopt;
  }
  return change;
}

PanelSeen PanelWatch::effective(Clock::time_point now) const
{
  if (seen_ == PanelSeen::Hidden && now - since_ < kPanelHiddenGrace) {
    return PanelSeen::Visible;
  }
  return seen_;
}

std::string panel_watch_line(
  const std::string & topic, const std::string & where, const PanelWatch::Change & change)
{
  return "AR VELOCITY: " + topic + " " + where + " panel state " + panel_seen_name(change.from) +
         " -> " + panel_seen_name(change.to);
}

namespace
{

/// Why a panel that the runtime reports MINIMIZED, HIDDEN or CLOSED shows no page; empty for any
/// other state.
std::string panel_absent_reason(PanelSeen seen, const char * what)
{
  switch (seen) {
    case PanelSeen::Minimized:
      return std::string(what) + " is minimized in AR";
    case PanelSeen::Hidden:
      return std::string(what) + " is hidden in AR";
    case PanelSeen::Closed:
      return std::string(what) + " is closed in AR";
    case PanelSeen::Visible:
    case PanelSeen::Unknown:
      break;
  }
  return {};
}

}  // namespace

VelocityPlace velocity_place(const VelocityPlaceFacts & facts)
{
  VelocityPlace place;
  if (!facts.tab_found) {
    place.absent_reason = "its tab left the Topics panel";
  } else if (facts.tab_hidden) {
    place.absent_reason = "its tab is hidden";
  } else if (facts.ring_slot >= 0) {
    place.absent_reason = panel_absent_reason(facts.panel_seen, "its pop-out panel");
    if (place.absent_reason.empty()) {
      place.place = facts.ring_slot;
    }
  } else if (!facts.topics_shown) {
    place.absent_reason = "the Topics panel is hidden";
  } else if (!facts.tab_active) {
    // The composed page shows the frame of the active tab only: another tab on show means the
    // page that drove the tool is out of the person's sight.
    place.absent_reason = "another tab is on show" +
      (facts.active_name.empty() ? std::string() : " (" + facts.active_name + ")");
  } else {
    place.absent_reason = panel_absent_reason(facts.topics_panel_seen, "the Topics panel");
    if (place.absent_reason.empty()) {
      place.place = kVelocityPlaceStrip;
    }
  }
  return place;
}

void VelocityGuard::on_sent(bool nonzero, const std::string & page, std::uint64_t client)
{
  ever_sent_ = true;
  last_sent_nonzero_ = nonzero;
  jog_zero_owed_ = false;  // a message went out after the jog: it replaces what the jog owed
  if (nonzero) {
    last_page_ = page;
    last_client_ = client;
    browser_loss_reported_ = false;
    absent_reported_ = false;
  }
}

VelocityLeave VelocityGuard::decide(const std::string & why, const VelocityContext & context) const
{
  VelocityLeave leave;
  leave.why = why;
  leave.jog_running = context.jog_running;
  // A jog whose own zero did not go out is owed that zero like a jog that is still running.
  const bool jog = context.jog_running || jog_zero_owed_;
  const bool nonzero = last_sent_nonzero_ || jog;
  if (!ever_sent_ && !jog) {
    leave.owed = VelocityOwed::NothingSent;
  } else if (!nonzero) {
    leave.owed = VelocityOwed::LastWasZero;
  } else if (!context.has_publisher) {
    leave.owed = VelocityOwed::NoPublisher;
  } else if (!context.switch_on && !jog) {
    // A jog is a bounded motion that always ends with its own zero; the switch governs only the
    // zero of a latched command.
    leave.owed = VelocityOwed::SwitchedOff;
  } else {
    leave.owed = VelocityOwed::SendZero;
  }
  return leave;
}

std::optional<VelocityLeave> VelocityGuard::on_tick(
  const VelocityPlace & place, bool browser_present, const VelocityContext & context)
{
  const int previous = page_place_;
  page_place_ = place.place;
  if (previous != kVelocityPlaceNone && place.place != previous) {
    if (place.place == kVelocityPlaceNone) {
      absent_reported_ = true;
    }
    return decide(leave_reason(place, previous), context);
  }
  if (last_sent_nonzero_ && place.place == kVelocityPlaceNone && !absent_reported_) {
    // A not-zero message went out while the page is not shown (a click that came just after a
    // tab switch, a second viewer): no edge will follow, so this is the one decision for it. The
    // loss of its browser is part of the same decision.
    absent_reported_ = true;
    browser_loss_reported_ = true;
    return decide(leave_reason(place, previous) + ", when its last command came", context);
  }
  if (wants_browser_check() && !browser_present) {
    browser_loss_reported_ = true;
    return decide("its browser is gone", context);
  }
  return std::nullopt;
}

VelocityLeave VelocityGuard::on_event(const std::string & why, const VelocityContext & context)
{
  return decide(why, context);
}

JogStart VelocityJog::start(const std::string & direction, Clock::time_point now)
{
  JogStart result = JogStart::Started;
  zero_owed_ = false;  // this jog ends with its own zero
  if (running_) {
    result = direction == direction_ ? JogStart::Extended : JogStart::Replaced;
  } else {
    running_ = true;
    first_tap_ = now;
    messages_ = 0;
  }
  direction_ = direction;
  until_ = now + kJogLength;
  next_send_ = now + kJogResend;
  ++messages_;  // the host publishes at once
  return result;
}

JogFacts VelocityJog::facts_at(Clock::time_point now) const
{
  JogFacts facts;
  facts.direction = direction_;
  facts.elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
    std::max(now, first_tap_) - first_tap_);
  facts.messages = messages_;
  return facts;
}

JogStep VelocityJog::tick(Clock::time_point now, JogFacts * facts)
{
  if (!running_) {
    if (!zero_owed_ || now < next_try_) {
      return JogStep::None;
    }
    ++tries_;
    if (tries_ >= kJogZeroTries) {
      zero_owed_ = false;  // the last try: the guard keeps the debt for the next page leave
    }
    next_try_ = now + kJogResend;
    if (facts != nullptr) {
      *facts = facts_at(now);
      facts->tries = tries_;
    }
    return JogStep::RetryZero;
  }
  if (now >= until_) {
    running_ = false;
    if (facts != nullptr) {
      *facts = facts_at(until_);
    }
    return JogStep::End;
  }
  if (now >= next_send_) {
    ++messages_;
    next_send_ += kJogResend;
    if (next_send_ <= now) {
      next_send_ = now + kJogResend;  // a stalled tick re-sends once, not in a burst
    }
    if (facts != nullptr) {
      *facts = facts_at(now);
    }
    return JogStep::Resend;
  }
  return JogStep::None;
}

bool VelocityJog::cancel(Clock::time_point now, JogFacts * facts)
{
  zero_owed_ = false;
  if (!running_) {
    return false;
  }
  running_ = false;
  if (facts != nullptr) {
    *facts = facts_at(now);
  }
  return true;
}

void VelocityJog::owe_zero(Clock::time_point now)
{
  zero_owed_ = true;
  tries_ = 0;
  next_try_ = now + kJogResend;
}

JogDeadline::JogDeadline()
: state_(std::make_shared<State>())
{
}

JogDeadline::~JogDeadline()
{
  {
    std::lock_guard<std::mutex> lock(state_->mutex);
    state_->stop = true;
    state_->armed = false;
  }
  state_->wake.notify_all();
  if (!thread_.joinable()) {
    return;
  }
  // The worker leaves at once unless the action is stuck in a publish; waiting for it is bounded,
  // so the GUI thread never hangs here. A worker that is still inside the action is let go: it
  // owns its state and ends by itself when the action returns.
  std::unique_lock<std::mutex> lock(state_->mutex);
  if (state_->wake.wait_for(lock, std::chrono::milliseconds(250), [this] {return state_->done;})) {
    lock.unlock();
    thread_.join();
  } else {
    lock.unlock();
    // The action may outlive the destructor, and even the plugin: the library stays loaded.
    pin_this_library();
    ++g_detached_workers;
    thread_.detach();
  }
}

int JogDeadline::detached_workers()
{
  return g_detached_workers.load();
}

void JogDeadline::arm(Clock::time_point deadline, Action action)
{
  {
    std::lock_guard<std::mutex> lock(state_->mutex);
    state_->armed = true;
    state_->deadline = deadline;
    if (action) {
      state_->action = std::move(action);
    }
    state_->fired = Fired{};
  }
  if (!thread_.joinable()) {
    const std::shared_ptr<State> state = state_;
    thread_ = std::thread([state] {run(state);});
  }
  state_->wake.notify_all();
}

void JogDeadline::disarm()
{
  std::lock_guard<std::mutex> lock(state_->mutex);
  state_->armed = false;
}

JogDeadline::Fired JogDeadline::take_fired()
{
  std::lock_guard<std::mutex> lock(state_->mutex);
  Fired result = std::move(state_->fired);
  state_->fired = Fired{};
  return result;
}

bool JogDeadline::armed() const
{
  std::lock_guard<std::mutex> lock(state_->mutex);
  return state_->armed;
}

void JogDeadline::run(const std::shared_ptr<State> & state)
{
  std::unique_lock<std::mutex> lock(state->mutex);
  while (!state->stop) {
    if (!state->armed) {
      state->wake.wait(lock);
      continue;
    }
    if (Clock::now() < state->deadline) {
      state->wake.wait_until(lock, state->deadline);
      continue;
    }
    // The deadline has passed: one action, run without the lock so that the GUI thread never
    // waits for a publish.
    state->armed = false;
    const Action action = state->action;
    lock.unlock();
    std::string failure;
    try {
      failure = action ? action() : std::string("no action");
    } catch (const std::exception & error) {
      failure = error.what();
    } catch (...) {
      failure = "unknown error";
    }
    lock.lock();
    state->fired.fired = true;
    state->fired.failure = std::move(failure);
  }
  state->done = true;
  state->wake.notify_all();
}

}  // namespace qar_rviz_streaming
