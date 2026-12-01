// Copyright 2026 QuaternAR
// SPDX-License-Identifier: MIT

#include "qar_rviz_streaming/tf_tree_model.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <deque>
#include <utility>

namespace qar_rviz_streaming
{
namespace
{

char lower_ascii(char c)
{
  return (c >= 'A' && c <= 'Z') ? static_cast<char>(c - 'A' + 'a') : c;
}

}  // namespace

bool TfNameLess::operator()(const std::string & a, const std::string & b) const
{
  const std::size_t common = std::min(a.size(), b.size());
  for (std::size_t i = 0; i < common; ++i) {
    const char x = lower_ascii(a[i]);
    const char y = lower_ascii(b[i]);
    if (x != y) {
      return static_cast<unsigned char>(x) < static_cast<unsigned char>(y);
    }
  }
  if (a.size() != b.size()) {
    return a.size() < b.size();
  }
  return a < b;
}

std::string tf_normalize_name(const std::string & name)
{
  return (!name.empty() && name[0] == '/') ? name.substr(1) : name;
}

bool TfTreeModel::apply(const TfTransformRecord & record)
{
  const std::string child = tf_normalize_name(record.child);
  const std::string parent = tf_normalize_name(record.parent);
  if (child.empty() || parent.empty() || child == parent) {
    return false;
  }
  if (is_ancestor(child, parent)) {
    return false;  // the parent stands below the child: the tree would loop
  }
  if (frames_.find(parent) == frames_.end()) {
    frames_[parent].info.name = parent;
    ++structure_version_;
  }
  if (frames_.find(child) == frames_.end()) {
    frames_[child].info.name = child;
    ++structure_version_;
  }
  Node & node = frames_[child];
  if (node.info.parent != parent) {
    if (!node.info.parent.empty()) {
      const auto old = frames_.find(node.info.parent);
      if (old != frames_.end()) {
        old->second.children.erase(child);
      }
    }
    node.info.parent = parent;
    frames_[parent].children.insert(child);
    ++structure_version_;
  }
  node.info.count += 1;
  node.info.last_stamp_ns = record.stamp_ns;
  node.info.last_received_s = record.received_s;
  if (!record.is_static) {
    node.info.ever_dynamic = true;
  }
  node.info.is_static = !node.info.ever_dynamic;
  return true;
}

bool TfTreeModel::contains(const std::string & frame) const
{
  return frames_.find(tf_normalize_name(frame)) != frames_.end();
}

const TfFrameInfo * TfTreeModel::find(const std::string & frame) const
{
  const auto it = frames_.find(tf_normalize_name(frame));
  return it == frames_.end() ? nullptr : &it->second.info;
}

std::vector<std::string> TfTreeModel::roots() const
{
  std::vector<std::string> out;
  for (const auto & entry : frames_) {
    if (entry.second.info.parent.empty()) {
      out.push_back(entry.first);
    }
  }
  return out;
}

std::vector<std::string> TfTreeModel::children(const std::string & frame) const
{
  const auto it = frames_.find(tf_normalize_name(frame));
  if (it == frames_.end()) {
    return {};
  }
  return std::vector<std::string>(it->second.children.begin(), it->second.children.end());
}

std::vector<std::string> TfTreeModel::names() const
{
  std::vector<std::string> out;
  out.reserve(frames_.size());
  for (const auto & entry : frames_) {
    out.push_back(entry.first);
  }
  return out;
}

std::vector<std::string> TfTreeModel::ancestors(const std::string & frame) const
{
  std::vector<std::string> out;
  const auto start = frames_.find(tf_normalize_name(frame));
  if (start == frames_.end()) {
    return out;
  }
  std::string parent = start->second.info.parent;
  while (!parent.empty() && out.size() <= frames_.size()) {
    out.push_back(parent);
    const auto it = frames_.find(parent);
    if (it == frames_.end()) {
      break;
    }
    parent = it->second.info.parent;
  }
  return out;
}

std::string TfTreeModel::root_of(const std::string & frame) const
{
  const std::string name = tf_normalize_name(frame);
  if (frames_.find(name) == frames_.end()) {
    return std::string();
  }
  const std::vector<std::string> up = ancestors(name);
  return up.empty() ? name : up.back();
}

int TfTreeModel::depth_of(const std::string & frame) const
{
  if (!contains(frame)) {
    return -1;
  }
  return static_cast<int>(ancestors(frame).size());
}

bool TfTreeModel::is_ancestor(const std::string & ancestor, const std::string & frame) const
{
  const std::string name = tf_normalize_name(ancestor);
  for (const std::string & up : ancestors(frame)) {
    if (up == name) {
      return true;
    }
  }
  return false;
}

std::size_t TfTreeModel::descendant_count(const std::string & frame) const
{
  std::size_t count = 0;
  std::vector<std::string> pending{tf_normalize_name(frame)};
  while (!pending.empty()) {
    const std::string name = std::move(pending.back());
    pending.pop_back();
    const auto it = frames_.find(name);
    if (it == frames_.end()) {
      continue;
    }
    for (const std::string & child : it->second.children) {
      ++count;
      pending.push_back(child);
    }
  }
  return count;
}

TfTreeModel TfTreeModel::limited(std::size_t max_frames) const
{
  TfTreeModel out;
  out.structure_version_ = structure_version_;
  std::deque<std::string> queue;
  for (const std::string & root : roots()) {
    queue.push_back(root);
  }
  while (!queue.empty() && out.frames_.size() < max_frames) {
    const std::string name = std::move(queue.front());
    queue.pop_front();
    const auto it = frames_.find(name);
    if (it == frames_.end()) {
      continue;
    }
    Node node;
    node.info = it->second.info;
    out.frames_.emplace(name, std::move(node));
    if (!it->second.info.parent.empty()) {
      out.frames_[it->second.info.parent].children.insert(name);
    }
    for (const std::string & child : it->second.children) {
      queue.push_back(child);
    }
  }
  return out;
}

double tf_age_s(const TfFrameInfo & frame, double now_s)
{
  if (frame.count == 0 || !frame.ever_dynamic) {
    return -1.0;
  }
  return std::max(0.0, now_s - frame.last_received_s);
}

bool tf_is_stale(const TfFrameInfo & frame, double now_s)
{
  return tf_age_s(frame, now_s) > kTfStaleS;
}

std::string tf_age_tag(const TfFrameInfo & frame, double now_s)
{
  if (frame.count == 0) {
    return std::string();
  }
  if (!frame.ever_dynamic) {
    return "static";
  }
  const double age = tf_age_s(frame, now_s);
  char text[48];
  if (age > kTfStaleS) {
    std::snprintf(text, sizeof(text), "stale %d s", static_cast<int>(std::floor(age)));
    return text;
  }
  if (age > kTfAgeShownS) {
    std::snprintf(text, sizeof(text), "%.1f s", age);
    return text;
  }
  return std::string();
}

const char * to_string(TfList list)
{
  return list == TfList::AZ ? "az" : "tree";
}

bool tf_is_expanded(
  const TfTreeModel & model, const std::string & frame, const std::set<std::string> & toggled)
{
  if (model.children(frame).empty()) {
    return false;
  }
  const bool open_by_default = model.depth_of(frame) < kTfOpenDepth;
  return toggled.count(frame) != 0 ? !open_by_default : open_by_default;
}

namespace
{

TfRow make_row(const TfTreeModel & model, const std::string & frame, int depth, double now_s)
{
  TfRow row;
  row.frame = frame;
  row.depth = depth;
  const TfFrameInfo * info = model.find(frame);
  if (info != nullptr) {
    row.tag = tf_age_tag(*info, now_s);
    row.stale = tf_is_stale(*info, now_s);
  }
  return row;
}

}  // namespace

std::vector<TfRow> tf_rows(
  const TfTreeModel & model, TfList list, const std::set<std::string> & toggled, double now_s)
{
  std::vector<TfRow> rows;
  if (list == TfList::AZ) {
    for (const std::string & name : model.names()) {
      rows.push_back(make_row(model, name, 0, now_s));
    }
    return rows;
  }
  struct Pending
  {
    std::string frame;
    int depth;
  };
  std::vector<Pending> stack;
  const std::vector<std::string> roots = model.roots();
  for (auto it = roots.rbegin(); it != roots.rend(); ++it) {
    stack.push_back(Pending{*it, 0});
  }
  while (!stack.empty()) {
    const Pending item = std::move(stack.back());
    stack.pop_back();
    TfRow row = make_row(model, item.frame, item.depth, now_s);
    row.indent = std::min(item.depth, kTfMaxIndent);
    const std::vector<std::string> kids = model.children(item.frame);
    row.has_children = !kids.empty();
    row.expanded = tf_is_expanded(model, item.frame, toggled);
    row.below = row.has_children ? model.descendant_count(item.frame) : 0;
    rows.push_back(row);
    if (row.expanded) {
      for (auto it = kids.rbegin(); it != kids.rend(); ++it) {
        stack.push_back(Pending{*it, item.depth + 1});
      }
    }
  }
  return rows;
}

}  // namespace qar_rviz_streaming
