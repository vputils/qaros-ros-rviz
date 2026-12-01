// Copyright 2026 QuaternAR
// SPDX-License-Identifier: MIT

#include "qar_rviz_streaming/ar_topics_buffer.hpp"

#include <utility>

namespace qar_rviz_streaming
{
namespace
{

long long milliseconds_between(Clock::time_point from, Clock::time_point to)
{
  return static_cast<long long>(
    std::chrono::duration_cast<std::chrono::milliseconds>(to - from).count());
}

}  // namespace

const char * to_string(WebPanelUpdate update)
{
  switch (update) {
    case WebPanelUpdate::InPlace: return "inplace";
    case WebPanelUpdate::Frames: return "frames";
    case WebPanelUpdate::Buffer: break;
  }
  return "buffer";
}

bool web_panel_update_from_string(std::string_view text, WebPanelUpdate & out)
{
  if (text == "buffer") {
    out = WebPanelUpdate::Buffer;
    return true;
  }
  if (text == "inplace") {
    out = WebPanelUpdate::InPlace;
    return true;
  }
  if (text == "frames") {
    out = WebPanelUpdate::Frames;
    return true;
  }
  return false;
}

WebPanelUpdate topics_policy_for_probe(WebPanelUpdate configured, bool frames_do_not_load)
{
  return configured == WebPanelUpdate::Frames && frames_do_not_load ? WebPanelUpdate::Buffer :
         configured;
}

ArTopicsBuffer::ArTopicsBuffer(
  qar_ar_core::IQarUrlPanelFactory & factory, TopicsBufferConfig config)
: factory_(factory), config_(std::move(config))
{
}

void ArTopicsBuffer::set_placement(const qar_ar_core::UrlPanelPlacement & placement)
{
  placement_ = placement;
}

char ArTopicsBuffer::current_buffer() const
{
  return !started_ ? '-' : (current_ == 0 ? 'a' : 'b');
}

const char * ArTopicsBuffer::name_of(std::size_t index) const
{
  return index == 0 ? "a" : "b";
}

bool ArTopicsBuffer::exists(std::size_t index) const
{
  return index < 2 && buffers_[index].adapter != nullptr;
}

bool ArTopicsBuffer::visible(std::size_t index) const
{
  return index < 2 && buffers_[index].role == Role::Visible;
}

std::string ArTopicsBuffer::log_page() const
{
  return std::to_string(page_.topics) + " topics" + (page_.tf ? " + TF tree" : "") + " into " +
         std::to_string(page_.bytes) + " bytes (session " + page_.session + ")";
}

bool ArTopicsBuffer::make(std::size_t index, bool hidden, Clock::time_point now)
{
  Buffer & buffer = buffers_[index];
  qar_ar_core::UrlPanelDesc desc;
  desc.url = page_.url;
  desc.display_name = config_.display_name;
  desc.placement = placement_;
  desc.common_name = index == 0 ? config_.common_name_a : config_.common_name_b;
  desc.start_hidden = hidden;
  std::shared_ptr<qar_ar_core::IQarUrlPanelAdapter> adapter = factory_.create_url_panel(desc);
  if (!adapter) {
    buffer.retry_at = now + config_.retry;
    if (!buffer.create_failed) {
      buffer.create_failed = true;
      log_.push_back(
        std::string("AR TOPICS: could not make panel ") + name_of(index) + " - " +
        factory_.last_error() + "; trying again every " +
        std::to_string(config_.retry.count() / 1000) + " s");
    }
    return false;
  }
  buffer.adapter = std::move(adapter);
  buffer.role = Role::Creating;
  buffer.made_hidden = hidden;
  buffer.url = desc.url;
  buffer.create_failed = false;
  ++counters_.attempts;
  return true;
}

void ArTopicsBuffer::show_page(const TopicsPageInfo & page, Clock::time_point now)
{
  dirty_ = false;
  apply_page(page, now);
}

void ArTopicsBuffer::apply_page(const TopicsPageInfo & page, Clock::time_point now)
{
  if (!started_) {
    started_ = true;
    page_ = page;
    log_.push_back("AR TOPICS: composed " + log_page());
    make(0, !shown_, now);
    return;
  }
  if (config_.policy == WebPanelUpdate::Frames) {
    // The page is made once; a topic is a frame of it and never a new page.
    if (++ignored_pages_ == 1) {
      log_.push_back("AR TOPICS: frames - a later page is ignored, the panel is made once");
    }
    return;
  }
  const Role other = buffers_[1 - current_].role;
  const bool ready = config_.policy == WebPanelUpdate::InPlace ?
    (buffers_[0].role == Role::Visible || buffers_[0].role == Role::Hidden) :
    other == Role::Hidden;
  if (swapping_ || !ready) {
    queued_ = page;
    has_queued_ = true;
    return;
  }
  start_change(page, now);
}

void ArTopicsBuffer::start_change(const TopicsPageInfo & page, Clock::time_point now)
{
  page_ = page;
  has_queued_ = false;
  log_.push_back("AR TOPICS: composed " + log_page());
  swapping_ = true;
  change_since_ = now;
  if (config_.policy == WebPanelUpdate::InPlace) {
    Buffer & panel = buffers_[0];
    ++in_place_navigates_;
    ++counters_.navigates;
    log_.push_back(
      "AR TOPICS: in-place navigate #" + std::to_string(in_place_navigates_) + " " +
      (panel.role == Role::Visible ? "visible" : "hidden"));
    panel.adapter->navigate(page.url);
    panel.url = page.url;
    return;
  }
  Buffer & hidden = buffers_[1 - current_];
  ++counters_.navigates;
  hidden.adapter->navigate(page.url);
  hidden.url = page.url;
  hidden.role = Role::Loading;
}

void ArTopicsBuffer::finish_change(Clock::time_point now, bool connected)
{
  const long long ms = milliseconds_between(change_since_, now);
  const std::string how = connected ? "page connected" : "timeout";
  swapping_ = false;
  if (connected) {
    ++counters_.swaps;
  } else {
    ++counters_.timeouts;
  }
  if (config_.policy == WebPanelUpdate::InPlace) {
    log_.push_back(
      "AR TOPICS: in-place navigate #" + std::to_string(in_place_navigates_) + " done after " +
      std::to_string(ms) + " ms (" + how + ")");
    return;
  }
  const std::size_t next = 1 - current_;
  Buffer & incoming = buffers_[next];
  Buffer & outgoing = buffers_[current_];
  if (shown_) {
    incoming.adapter->set_placement(placement_);
    incoming.adapter->set_state(QAR_GUI_PANEL_STATE_VISIBLE);
    if (outgoing.adapter) {
      outgoing.adapter->set_state(QAR_GUI_PANEL_STATE_HIDDEN);
    }
    incoming.role = Role::Visible;
  } else {
    incoming.role = Role::Hidden;
  }
  outgoing.role = Role::Hidden;
  log_.push_back(
    std::string("AR TOPICS: swap ") + name_of(current_) + "->" + name_of(next) + " after " +
    std::to_string(ms) + " ms (" + how + ")");
  current_ = next;
}

void ArTopicsBuffer::switch_policy(WebPanelUpdate policy, Clock::time_point now)
{
  if (policy == config_.policy) {
    return;
  }
  log_.push_back(
    std::string("AR TOPICS: policy ") + to_string(config_.policy) + " -> " + to_string(policy) +
    "; the panel is kept");
  config_.policy = policy;
  if (policy != WebPanelUpdate::Frames) {
    dirty_ = true;
    dirty_since_ = now;
  }
}

void ArTopicsBuffer::note_composition_change(Clock::time_point now)
{
  if (config_.policy == WebPanelUpdate::Frames) {
    return;
  }
  dirty_ = true;
  dirty_since_ = now;
}

bool ArTopicsBuffer::compose_due(Clock::time_point now) const
{
  return dirty_ && !swapping_ && !has_queued_ && now - dirty_since_ >= config_.debounce;
}

void ArTopicsBuffer::page_connected(Clock::time_point now)
{
  if (swapping_) {
    finish_change(now, true);
  }
}

void ArTopicsBuffer::apply_shown()
{
  Buffer & panel = buffers_[current_];
  if (!started_ || !panel.adapter || (panel.role != Role::Visible && panel.role != Role::Hidden)) {
    return;
  }
  if (shown_ && panel.role == Role::Hidden) {
    panel.adapter->set_placement(placement_);
    panel.adapter->set_state(QAR_GUI_PANEL_STATE_VISIBLE);
    panel.role = Role::Visible;
  } else if (!shown_ && panel.role == Role::Visible) {
    panel.adapter->set_state(QAR_GUI_PANEL_STATE_HIDDEN);
    panel.role = Role::Hidden;
  }
}

void ArTopicsBuffer::set_shown(bool shown, Clock::time_point now)
{
  (void)now;
  shown_ = shown;
  apply_shown();
}

void ArTopicsBuffer::detach_all()
{
  for (Buffer & buffer : buffers_) {
    if (buffer.adapter) {
      buffer.adapter->set_state(QAR_GUI_PANEL_STATE_HIDDEN);
      buffer.adapter->detach();
      buffer.adapter.reset();
    }
    buffer.role = Role::None;
  }
  started_ = false;
  swapping_ = false;
  has_queued_ = false;
  current_ = 0;
}

void ArTopicsBuffer::drain(std::size_t index, Clock::time_point now)
{
  Buffer & buffer = buffers_[index];
  if (!buffer.adapter) {
    return;
  }
  std::vector<qar_ar_core::PanelOpResult> results;
  buffer.adapter->drain_results(results);
  for (const qar_ar_core::PanelOpResult & result : results) {
    if (result.op != qar_ar_core::PanelOpResult::Op::Create) {
      continue;
    }
    if (!result.ok) {
      log_.push_back(
        std::string("AR TOPICS: panel ") + name_of(index) + " could not be made - " + result.error);
      buffer.adapter.reset();
      buffer.role = Role::None;
      buffer.retry_at = now + config_.retry;
      buffer.create_failed = true;
      return;
    }
    // A panel counts as made when its Create result is OK, not when the factory gave the adapter.
    ++counters_.made;
    if (result.reattached) {
      ++counters_.reattached;
    }
    const std::string & common_name = index == 0 ? config_.common_name_a : config_.common_name_b;
    log_.push_back(
      "AR PANELS: made '" + common_name + "' " + (buffer.made_hidden ? "hidden" : "visible") +
      " (" + std::to_string(counters_.made) + " web panels of the Topics panel)");
    // A panel is made with the state the switch had then; the switch may have turned since.
    buffer.role = Role::Hidden;
    if (index == current_) {
      if (shown_ && buffer.made_hidden) {
        buffer.adapter->set_placement(placement_);
        buffer.adapter->set_state(QAR_GUI_PANEL_STATE_VISIBLE);
      } else if (!shown_ && !buffer.made_hidden) {
        buffer.adapter->set_state(QAR_GUI_PANEL_STATE_HIDDEN);
      }
      buffer.role = shown_ ? Role::Visible : Role::Hidden;
    }
  }
}

void ArTopicsBuffer::tick(Clock::time_point now)
{
  if (!started_) {
    return;
  }
  for (std::size_t index = 0; index < 2; ++index) {
    drain(index, now);
  }
  // Panel a is always needed; panel b once a exists and the policy has two.
  if (!buffers_[0].adapter && now >= buffers_[0].retry_at) {
    make(0, !shown_, now);
  }
  if (config_.policy == WebPanelUpdate::Buffer && !buffers_[1].adapter &&
    (buffers_[0].role == Role::Visible || buffers_[0].role == Role::Hidden) &&
    now >= buffers_[1].retry_at)
  {
    make(1, true, now);
  }
  if (swapping_ && now - change_since_ >= config_.swap_timeout) {
    finish_change(now, false);
  }
  if (has_queued_ && !swapping_) {
    const TopicsPageInfo queued = queued_;
    apply_page(queued, now);
  }
}

std::vector<std::string> ArTopicsBuffer::take_log()
{
  std::vector<std::string> out;
  out.swap(log_);
  return out;
}

}  // namespace qar_rviz_streaming
