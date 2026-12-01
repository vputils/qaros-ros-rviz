// Copyright 2026 QuaternAR
// SPDX-License-Identifier: MIT

#include "qar_rviz_streaming/ar_topics_panel_state.hpp"

#include <algorithm>
#include <utility>

#include "qar_rviz_streaming/ar_topic_chooser.hpp"

namespace qar_rviz_streaming
{
namespace
{

using qar_ui_model::PatchEntry;
using qar_ui_model::UiValue;

void add_leaf(std::vector<PatchEntry> & leaves, std::string path, UiValue value)
{
  leaves.push_back(PatchEntry{std::move(path), std::move(value)});
}

/// The last name segment of a topic, or the whole name when it has none.
std::string last_segment(const std::string & name)
{
  const std::vector<std::string> segments = topic_segments(name);
  return segments.empty() ? name : segments.back();
}

/// The namespace of a topic: the name without its last segment, "/" for a topic at the root.
std::string namespace_of(const std::string & name)
{
  const std::vector<std::string> segments = topic_segments(name);
  if (segments.size() < 2) {
    return "/";
  }
  std::string text;
  for (std::size_t i = 0; i + 1 < segments.size(); ++i) {
    text += "/" + segments[i];
  }
  return text;
}

bool is_hex_digit(char c)
{
  return (c >= '0' && c <= '9') || (c >= 'a' && c <= 'f');
}

bool is_query_char(char c)
{
  return (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') ||
         c == '_' || c == '=' || c == '&' || c == '.' || c == '-';
}

}  // namespace

namespace ar_topics
{

bool is_frame_path(const std::string & path)
{
  // "/p/" + 32 hex digits + "/" is 36 characters.
  constexpr std::size_t kHead = 36;
  constexpr std::size_t kMaxQuery = 64;
  if (path.size() < kHead || path.compare(0, 3, "/p/") != 0 || path[kHead - 1] != '/') {
    return false;
  }
  for (std::size_t i = 3; i < kHead - 1; ++i) {
    if (!is_hex_digit(path[i])) {
      return false;
    }
  }
  if (path.size() == kHead) {
    return true;
  }
  if (path[kHead] != '?' || path.size() - kHead - 1 > kMaxQuery) {
    return false;
  }
  return std::all_of(path.begin() + kHead + 1, path.end(), is_query_char);
}

std::string frame_path_of_url(const std::string & url)
{
  std::size_t start = 0;
  const std::size_t scheme = url.find("://");
  if (scheme != std::string::npos) {
    start = url.find('/', scheme + 3);
    if (start == std::string::npos) {
      return std::string();
    }
  }
  std::string path = url.substr(start);
  const std::size_t fragment = path.find('#');
  if (fragment != std::string::npos) {
    path.erase(fragment);
  }
  if (is_frame_path(path)) {
    return path;
  }
  const std::size_t query = path.find('?');
  if (query != std::string::npos) {
    path.erase(query);
    if (is_frame_path(path)) {
      return path;
    }
  }
  return std::string();
}

}  // namespace ar_topics

const char * to_string(FramePhase phase)
{
  switch (phase) {
    case FramePhase::Loading: return "loading";
    case FramePhase::Waiting: return "waiting";
    case FramePhase::Ready: return "ready";
    case FramePhase::Empty: break;
  }
  return "empty";
}

void FrameReadiness::start(std::size_t viewers, double now_s)
{
  *this = FrameReadiness();
  phase_ = FramePhase::Loading;
  baseline_ = viewers;
  started_s_ = now_s;
}

void FrameReadiness::clear()
{
  *this = FrameReadiness();
}

void FrameReadiness::observe(
  std::size_t viewers, const std::optional<double> & last_data_s, double now_s)
{
  if (phase_ == FramePhase::Empty || phase_ == FramePhase::Ready) {
    return;
  }
  if (phase_ == FramePhase::Loading) {
    if (viewers < baseline_) {
      baseline_ = viewers;  // a viewer that was there left: the next one is the frame's
    }
    if (viewers <= baseline_) {
      return;
    }
    phase_ = FramePhase::Waiting;
    viewer_s_ = now_s;
    viewer_ms_ = (now_s - started_s_) * 1000.0;
  }
  // The page of the frame connects to the session of the tool, which hands it the whole current
  // document: a message that came before the page connected is shown at once, so the last message
  // counts whenever it came. Without any message the frame waits for the first one, or for the
  // stale limit.
  const bool data = last_data_s.has_value();
  if (data || now_s - viewer_s_ >= ar_topics::kFrameStaleS) {
    phase_ = FramePhase::Ready;
    ready_ms_ = (now_s - started_s_) * 1000.0;
    if (data) {
      data_ms_ = std::max(0.0, (*last_data_s - started_s_) * 1000.0);
    }
  }
}

std::string ArTopicsPanelState::next_content_id()
{
  return "c" + std::to_string(++next_id_);
}

ArTopicsPanelState::Entry * ArTopicsPanelState::entry(const std::string & content_id)
{
  for (Entry & e : tabs_) {
    if (e.tab.content_id == content_id) {
      return &e;
    }
  }
  return nullptr;
}

const ArTopicsPanelState::Entry * ArTopicsPanelState::entry(const std::string & content_id) const
{
  for (const Entry & e : tabs_) {
    if (e.tab.content_id == content_id) {
      return &e;
    }
  }
  return nullptr;
}

const TopicsTab * ArTopicsPanelState::find(const std::string & content_id) const
{
  const Entry * e = entry(content_id);
  return e == nullptr ? nullptr : &e->tab;
}

std::size_t ArTopicsPanelState::index_in_strip(const std::string & content_id) const
{
  const auto it = std::find(strip_.begin(), strip_.end(), content_id);
  return static_cast<std::size_t>(it - strip_.begin());
}

void ArTopicsPanelState::clamp_first()
{
  const std::size_t last_first =
    strip_.size() > ar_topics::kTabSlots ? strip_.size() - ar_topics::kTabSlots : 0;
  first_ = std::min(first_, last_first);
}

void ArTopicsPanelState::show_in_strip(const std::string & content_id)
{
  const std::size_t index = index_in_strip(content_id);
  if (index < strip_.size()) {
    if (index < first_) {
      first_ = index;
    } else if (index >= first_ + ar_topics::kTabSlots) {
      first_ = index + 1 - ar_topics::kTabSlots;
    }
  }
  clamp_first();
}

void ArTopicsPanelState::leave_strip(const std::string & content_id)
{
  const std::size_t index = index_in_strip(content_id);
  if (index >= strip_.size()) {
    return;
  }
  if (Entry * e = entry(content_id)) {
    e->strip_index = index;
  }
  strip_.erase(strip_.begin() + static_cast<std::ptrdiff_t>(index));
  if (active_ == content_id) {
    // The right neighbour now stands on the place of the one that left; else the left one.
    active_ = index < strip_.size() ? strip_[index] :
      (index > 0 ? strip_[index - 1] : std::string());
    if (!active_.empty()) {
      show_in_strip(active_);
    }
  }
  clamp_first();
}

void ArTopicsPanelState::enter_strip(Entry & e)
{
  const std::size_t index = std::min(e.strip_index, strip_.size());
  strip_.insert(strip_.begin() + static_cast<std::ptrdiff_t>(index), e.tab.content_id);
  active_ = e.tab.content_id;
  show_in_strip(active_);
}

bool ArTopicsPanelState::add(TopicsTab tab, std::string & why)
{
  why.clear();
  if (tab.content_id.empty()) {
    why = "a topic needs a content id";
    return false;
  }
  if (entry(tab.content_id) != nullptr) {
    why = "that topic is already in the panel";
    return false;
  }
  if (tabs_.size() >= ar_topics::kMaxTopics) {
    why = ar_topics::kRefusalFull;
    return false;
  }
  if (tab.ring_slot >= 0 && tab.hidden) {
    why = "a topic is either popped out or hidden";
    return false;
  }
  if (tab.ring_slot >= ar_topics::kRingSlots) {
    why = "no such pop-out panel";
    return false;
  }
  if (tab.ring_slot >= 0 && !ring_content(tab.ring_slot).empty()) {
    why = "that panel is in use";
    return false;
  }
  tab.is_tf = tab.is_tf || tab.content_id == ar_topics::kTfContentId;
  Entry e;
  e.tab = std::move(tab);
  e.tab.frame_slot = e.tab.is_tf ? -1 : lowest_free_frame_slot();
  e.strip_index = strip_.size();
  tabs_.push_back(std::move(e));
  Entry & added = tabs_.back();
  if (added.tab.ring_slot < 0 && !added.tab.hidden) {
    strip_.push_back(added.tab.content_id);
    active_ = added.tab.content_id;
    show_in_strip(active_);
  }
  ++composition_version_;
  return true;
}

void ArTopicsPanelState::remove(const std::string & content_id)
{
  const Entry * e = entry(content_id);
  if (e == nullptr) {
    return;
  }
  leave_strip(content_id);
  tabs_.erase(tabs_.begin() + (e - tabs_.data()));
}

bool ArTopicsPanelState::set_active(const std::string & content_id)
{
  if (index_in_strip(content_id) >= strip_.size()) {
    return false;
  }
  active_ = content_id;
  show_in_strip(active_);
  return true;
}

void ArTopicsPanelState::scroll(int direction)
{
  if (strip_.size() <= ar_topics::kTabSlots || direction == 0) {
    return;
  }
  if (direction > 0) {
    first_ += ar_topics::kScrollStep;
  } else {
    first_ = first_ >= ar_topics::kScrollStep ? first_ - ar_topics::kScrollStep : 0;
  }
  clamp_first();
}

int ArTopicsPanelState::pop_out(const std::string & content_id, std::string & why, int wanted_slot)
{
  why.clear();
  Entry * e = entry(content_id);
  if (e == nullptr) {
    why = "no such topic";
    return -1;
  }
  if (e->tab.ring_slot >= 0) {
    why = "already popped out";
    return -1;
  }
  int slot = wanted_slot;
  if (slot < 0) {
    for (int candidate = 0; candidate < ar_topics::kRingSlots && slot < 0; ++candidate) {
      if (ring_content(candidate).empty()) {
        slot = candidate;
      }
    }
    if (slot < 0) {
      why = ar_topics::kRefusalRingFull;
      return -1;
    }
  } else if (slot >= ar_topics::kRingSlots || !ring_content(slot).empty()) {
    why = slot >= ar_topics::kRingSlots ? "no such pop-out panel" : "that panel is in use";
    return -1;
  }
  leave_strip(content_id);
  e->tab.ring_slot = slot;
  return slot;
}

void ArTopicsPanelState::back(const std::string & content_id)
{
  Entry * e = entry(content_id);
  if (e == nullptr || e->tab.ring_slot < 0) {
    return;
  }
  e->tab.ring_slot = -1;
  if (!e->tab.hidden) {
    enter_strip(*e);
  }
}

bool ArTopicsPanelState::set_hidden(const std::string & content_id, bool hidden)
{
  Entry * e = entry(content_id);
  if (e == nullptr) {
    return false;
  }
  if (e->tab.hidden == hidden) {
    return true;
  }
  if (hidden) {
    e->tab.hidden = true;
    if (e->tab.ring_slot >= 0) {
      e->tab.ring_slot = -1;  // returned first; it does not enter the strip
    } else {
      leave_strip(content_id);
    }
  } else {
    e->tab.hidden = false;
    if (e->tab.ring_slot < 0) {
      enter_strip(*e);
    }
  }
  return true;
}

void ArTopicsPanelState::set_stale(const std::string & content_id, bool stale)
{
  if (Entry * e = entry(content_id)) {
    e->tab.stale = stale;
  }
}

void ArTopicsPanelState::set_in_graph(const std::string & content_id, bool in_graph)
{
  if (Entry * e = entry(content_id)) {
    e->tab.in_graph = in_graph;
  }
}

void ArTopicsPanelState::set_writable(const std::string & content_id, bool writable)
{
  if (Entry * e = entry(content_id)) {
    e->tab.writable = writable;
  }
}

void ArTopicsPanelState::set_tf_frames(std::size_t frames)
{
  tf_frames_ = frames;
}

void ArTopicsPanelState::set_popout_pending(bool pending)
{
  popout_pending_ = pending;
}

std::string ArTopicsPanelState::tab_in_slot(std::size_t slot) const
{
  const std::size_t index = first_ + slot;
  return slot < ar_topics::kTabSlots && index < strip_.size() ? strip_[index] : std::string();
}

std::string ArTopicsPanelState::ring_content(int slot) const
{
  for (const Entry & e : tabs_) {
    if (e.tab.ring_slot == slot && slot >= 0) {
      return e.tab.content_id;
    }
  }
  return std::string();
}

std::size_t ArTopicsPanelState::popped_count() const
{
  return static_cast<std::size_t>(std::count_if(
    tabs_.begin(), tabs_.end(), [](const Entry & e) {return e.tab.ring_slot >= 0;}));
}

std::vector<std::string> ArTopicsPanelState::composition() const
{
  std::vector<std::string> ids;
  for (const Entry & e : tabs_) {
    ids.push_back(e.tab.content_id);
  }
  return ids;
}

int ArTopicsPanelState::lowest_free_frame_slot() const
{
  for (std::size_t slot = 0; slot < ar_topics::kFrameSlots; ++slot) {
    if (frame_content(slot).empty()) {
      return static_cast<int>(slot);
    }
  }
  return -1;  // not reached: a panel holds at most kMaxTopics tabs and the TF tab has no frame
}

std::string ArTopicsPanelState::frame_content(std::size_t slot) const
{
  for (const Entry & e : tabs_) {
    if (e.tab.frame_slot >= 0 && static_cast<std::size_t>(e.tab.frame_slot) == slot) {
      return e.tab.content_id;
    }
  }
  return std::string();
}

std::string ArTopicsPanelState::frame_source(const std::string & content_id) const
{
  const Entry * e = entry(content_id);
  return e == nullptr ? std::string() : e->frame_src;
}

bool ArTopicsPanelState::set_frame_source(
  const std::string & content_id, const std::string & path, std::size_t viewers, double now_s)
{
  Entry * e = entry(content_id);
  if (e == nullptr || e->tab.frame_slot < 0 || !ar_topics::is_frame_path(path)) {
    return false;
  }
  if (e->frame_src != path) {
    e->frame_src = path;
    e->frame.start(viewers, now_s);
  }
  return true;
}

void ArTopicsPanelState::observe_frame(
  const std::string & content_id, std::size_t viewers, const std::optional<double> & last_data_s,
  double now_s)
{
  if (Entry * e = entry(content_id)) {
    e->frame.observe(viewers, last_data_s, now_s);
  }
}

FramePhase ArTopicsPanelState::frame_phase(const std::string & content_id) const
{
  const Entry * e = entry(content_id);
  return e == nullptr ? FramePhase::Empty : e->frame.phase();
}

const FrameReadiness * ArTopicsPanelState::frame_readiness(const std::string & content_id) const
{
  const Entry * e = entry(content_id);
  return e == nullptr || e->tab.frame_slot < 0 ? nullptr : &e->frame;
}

std::string ArTopicsPanelState::frame_loading_text(const Entry & e) const
{
  const std::string name = cut_left(e.tab.name, ar_topics::kActionTitleChars);
  switch (e.frame.phase()) {
    case FramePhase::Waiting: return "Waiting for the first message on " + name;
    case FramePhase::Ready: return std::string();
    case FramePhase::Empty:
    case FramePhase::Loading: break;
  }
  return "Loading " + name + " ...";
}

std::string ArTopicsPanelState::tab_title(const TopicsTab & tab) const
{
  if (tab.is_tf) {
    return ar_topics::kTextTf;
  }
  const std::string name = last_segment(tab.name);
  return tab.stale ? cut_left(name, ar_topics::kTabChars - 2) + " *" :
         cut_left(name, ar_topics::kTabChars);
}

std::string ArTopicsPanelState::tab_detail(const TopicsTab & tab) const
{
  if (tab.is_tf) {
    return std::to_string(tf_frames_) + (tf_frames_ == 1 ? " frame" : " frames");
  }
  if (tab.kind == "service" || tab.kind == "action") {
    return tab.kind;
  }
  return cut_left(namespace_of(tab.name), ar_topics::kTabChars);
}

std::string ArTopicsPanelState::action_detail(const TopicsTab & tab) const
{
  const std::string place = "tab " + std::to_string(index_in_strip(tab.content_id) + 1) +
    " of " + std::to_string(strip_.size());
  if (tab.is_tf) {
    return std::to_string(tf_frames_) + (tf_frames_ == 1 ? " frame - " : " frames - ") + place;
  }
  std::string text = tab.stale ? "Stale" : "Live";
  if (!tab.type.empty()) {
    text += " - " + tab.type;
  }
  if (!tab.in_graph) {
    text += " - not in the graph";
  }
  text += " - " + place;
  if (tab.writable) {
    text += " - writable";
  }
  return text;
}

std::vector<PatchEntry> ArTopicsPanelState::update()
{
  const TopicsTab * active_tab = active_.empty() ? nullptr : find(active_);
  std::vector<PatchEntry> leaves;
  add_leaf(leaves, ar_topics::kPathActive, active_);
  if (frames_enabled_) {
    // The slot of the active tab comes before the frames: a removed tab's frame is cleared only
    // after the page has moved to another one.
    add_leaf(
      leaves, ar_topics::kPathSlot,
      active_tab == nullptr ? std::string() :
      (active_tab->is_tf ? std::string(ar_topics::kSlotTf) :
      (active_tab->frame_slot >= 0 ? std::to_string(active_tab->frame_slot) : std::string())));
    for (std::size_t slot = 0; slot < ar_topics::kFrameSlots; ++slot) {
      const Entry * owner = nullptr;
      for (const Entry & e : tabs_) {
        if (e.tab.frame_slot >= 0 && static_cast<std::size_t>(e.tab.frame_slot) == slot) {
          owner = &e;
        }
      }
      add_leaf(leaves, ar_topics::frame_path(slot, "src"), owner ? owner->frame_src : "");
      add_leaf(
        leaves, ar_topics::frame_path(slot, "ready"),
        owner != nullptr && owner->frame.phase() == FramePhase::Ready);
      add_leaf(
        leaves, ar_topics::frame_path(slot, "loading"),
        owner ? frame_loading_text(*owner) : std::string());
    }
  }

  const std::size_t shown = strip_.size();
  const std::size_t active_index = active_tab != nullptr ? index_in_strip(active_) : shown;
  const bool out_left = active_index < shown && active_index < first_;
  const bool out_right = active_index < shown && active_index >= first_ + ar_topics::kTabSlots;
  add_leaf(leaves, ar_topics::kPathLeftOn, first_ > 0);
  add_leaf(leaves, ar_topics::kPathLeftText, out_left ? "< *" : "<");
  add_leaf(leaves, ar_topics::kPathRightOn, first_ + ar_topics::kTabSlots < shown);
  add_leaf(leaves, ar_topics::kPathRightText, out_right ? "> *" : ">");

  for (std::size_t slot = 0; slot < ar_topics::kTabSlots; ++slot) {
    const TopicsTab * tab = find(tab_in_slot(slot));
    add_leaf(leaves, ar_topics::strip_path(slot, "show"), tab != nullptr);
    add_leaf(leaves, ar_topics::strip_path(slot, "title"), tab != nullptr ? tab_title(*tab) : "");
    add_leaf(leaves, ar_topics::strip_path(slot, "detail"), tab != nullptr ? tab_detail(*tab) : "");
    add_leaf(
      leaves, ar_topics::strip_path(slot, "active"), tab != nullptr && tab->content_id == active_);
  }

  add_leaf(leaves, ar_topics::kPathActShow, active_tab != nullptr);
  add_leaf(
    leaves, ar_topics::kPathActTitle,
    active_tab == nullptr ? "" :
    (active_tab->is_tf ? std::string(ar_topics::kTextTf) :
    cut_left(active_tab->name, ar_topics::kActionTitleChars)));
  add_leaf(
    leaves, ar_topics::kPathActDetail,
    active_tab == nullptr ? "" : action_detail(*active_tab));
  add_leaf(leaves, ar_topics::kPathPopOutOn, active_tab != nullptr);
  add_leaf(
    leaves, ar_topics::kPathPopOutText,
    popout_pending_ ? ar_topics::kTextOpening : ar_topics::kTextPopOut);

  const std::size_t popped = popped_count();
  add_leaf(leaves, ar_topics::kPathEmptyShow, active_tab == nullptr);
  add_leaf(
    leaves, ar_topics::kPathEmptyText,
    active_tab != nullptr ? std::string() :
    (popped > 0 ? "All chosen topics are popped out (" + std::to_string(popped) + ")" :
    std::string(ar_topics::kTextNoTopics)));
  add_leaf(
    leaves, ar_topics::kPathEmptyDetail,
    active_tab != nullptr ? std::string() :
    std::string(popped > 0 ? ar_topics::kTextAllOutDetail : ar_topics::kTextNoTopicsDetail));

  UiValue next = UiValue::object();
  std::vector<PatchEntry> changed;
  for (PatchEntry & leaf : leaves) {
    qar_ui_model::FieldPath path;
    std::string error;
    if (!qar_ui_model::FieldPath::parse(leaf.path, path, error)) {
      continue;
    }
    const UiValue * previous = published_once_ ? qar_ui_model::get_path(document_, path) : nullptr;
    if (previous == nullptr || *previous != leaf.value) {
      changed.push_back(leaf);
    }
    qar_ui_model::set_path(next, path, std::move(leaf.value), error);
  }
  document_ = std::move(next);
  published_once_ = true;
  return changed;
}

std::vector<PatchEntry> ArTopicsPanelState::resync_patch() const
{
  std::vector<PatchEntry> patch;
  if (published_once_) {
    patch.push_back(PatchEntry{std::string(), document_});
  }
  return patch;
}

}  // namespace qar_rviz_streaming
