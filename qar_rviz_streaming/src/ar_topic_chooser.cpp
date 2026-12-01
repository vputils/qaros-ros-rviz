// Copyright 2026 QuaternAR
// SPDX-License-Identifier: MIT

#include "qar_rviz_streaming/ar_topic_chooser.hpp"

#include <map>
#include <set>
#include <utility>

#include "qar_rviz_streaming/ar_semantic_templates.hpp"

namespace qar_rviz_streaming
{
namespace
{

/// A topic that passed the filter, with its name taken apart.
struct Picked
{
  const ChooserTopic * topic = nullptr;
  std::vector<std::string> segments;
};

bool passes(const ChooserTopic & topic, TopicsFilter filter)
{
  switch (filter) {
    case TopicsFilter::Chosen:
      return topic.chosen;
    case TopicsFilter::WithView:
      return topic.has_view();
    case TopicsFilter::All:
      break;
  }
  return true;
}

/// The group of the first level: "/robot1" for "/robot1/odom", "/" for "/clock".
std::string group_of(const std::vector<std::string> & segments)
{
  return segments.size() < 2 ? std::string(kChooserRootKey) : "/" + segments.front();
}

ControlPanelListEntry group_entry(const std::string & key, std::size_t count)
{
  ControlPanelListEntry entry;
  entry.is_group = true;
  entry.key = key;
  entry.title = cut_left(key, kChooserGroupChars) + " (" + std::to_string(count) + ")";
  return entry;
}

ControlPanelListEntry topic_entry(const ChooserTopic & topic)
{
  ControlPanelListEntry entry;
  entry.key = topic.name;
  entry.title = cut_left(topic.name, kChooserTopicChars);
  entry.detail = chooser_topic_detail(topic);
  entry.on = topic.chosen;
  entry.can_write = topic.can_write;
  entry.writable = topic.chosen && topic.writable;
  return entry;
}

/// The path as the heading shows it: "/robot1/sensors", "/", "other".
std::string path_text(const std::vector<std::string> & path)
{
  std::string text = path.front();
  for (std::size_t i = 1; i < path.size(); ++i) {
    text += (text == kChooserRootKey ? "" : "/") + path[i];
  }
  return text;
}

}  // namespace

bool topic_offers_writable_view(RosEntityKind kind, const std::string & type)
{
  return kind == RosEntityKind::Topic && !type.empty() &&
         write_rule_for(RosEntityKind::Topic, type).may_write;
}

ChooserTopic make_chooser_topic(
  const std::string & name, const std::string & type, bool chosen, bool in_graph, bool writable,
  RosEntityKind kind)
{
  ChooserTopic topic;
  topic.name = name;
  topic.type = type;
  topic.view_name = type.empty() ? std::string() : semantic_template_for_type(type);
  topic.chosen = chosen;
  topic.in_graph = in_graph;
  topic.can_write = topic_offers_writable_view(kind, type);
  topic.writable = writable;
  return topic;
}

std::vector<std::string> topic_segments(std::string_view name)
{
  std::vector<std::string> segments;
  std::string current;
  for (const char c : name) {
    if (c == '/') {
      if (!current.empty()) {
        segments.push_back(current);
        current.clear();
      }
    } else {
      current.push_back(c);
    }
  }
  if (!current.empty()) {
    segments.push_back(current);
  }
  return segments;
}

std::string cut_left(std::string_view text, std::size_t max_chars)
{
  if (text.size() <= max_chars || max_chars < 4) {
    return std::string(text);
  }
  return "..." + std::string(text.substr(text.size() - (max_chars - 3)));
}

std::string chooser_topic_detail(const ChooserTopic & topic)
{
  std::string detail;
  if (!topic.type.empty()) {
    const std::size_t slash = topic.type.rfind('/');
    detail = (slash == std::string::npos ? topic.type : topic.type.substr(slash + 1)) + " - ";
  }
  detail += topic.view_name.empty() ? "generic view" : topic.view_name + " view";
  if (!topic.in_graph) {
    detail += " - not in the graph";
  }
  return detail;
}

std::size_t chooser_count(const std::vector<ChooserTopic> & topics, TopicsFilter filter)
{
  std::size_t count = 0;
  for (const ChooserTopic & topic : topics) {
    count += passes(topic, filter) ? 1u : 0u;
  }
  return count;
}

std::vector<ControlPanelListEntry> chosen_entries(const std::vector<ChooserTopic> & topics)
{
  std::vector<ControlPanelListEntry> entries;
  for (const ChooserTopic & topic : topics) {
    if (topic.chosen && entries.size() < kChooserMaxTopics) {
      entries.push_back(topic_entry(topic));
    }
  }
  return entries;
}

std::vector<ControlPanelListEntry> chooser_entries(
  const std::vector<ChooserTopic> & topics, TopicsFilter filter,
  const std::vector<std::string> & group_path, std::string & heading)
{
  heading.clear();
  std::vector<Picked> picked;
  for (const ChooserTopic & topic : topics) {
    if (passes(topic, filter)) {
      picked.push_back(Picked{&topic, topic_segments(topic.name)});
    }
  }

  // The groups of the first level in name order; beyond kChooserMaxGroups the last one holds the
  // rest.
  std::map<std::string, std::size_t> counts;
  for (const Picked & item : picked) {
    ++counts[group_of(item.segments)];
  }
  std::set<std::string> in_other;
  if (counts.size() > kChooserMaxGroups) {
    std::size_t index = 0;
    for (const auto & group : counts) {
      if (++index >= kChooserMaxGroups) {
        in_other.insert(group.first);
      }
    }
  }

  std::vector<ControlPanelListEntry> entries;
  if (group_path.empty()) {
    std::size_t other = 0;
    for (const auto & group : counts) {
      if (in_other.count(group.first) != 0) {
        other += group.second;
      } else {
        entries.push_back(group_entry(group.first, group.second));
      }
    }
    if (other > 0) {
      entries.push_back(group_entry(kChooserOtherKey, other));
    }
    return entries;
  }
  if (group_path.size() > kChooserMaxDepth) {
    return entries;
  }

  // The topics under the open path. Segment k of a topic is a group name when it is not the
  // topic's last one.
  const std::string & first = group_path.front();
  const bool is_other = first == kChooserOtherKey && !in_other.empty();
  const std::size_t depth = group_path.size();
  std::vector<const Picked *> under;
  for (const Picked & item : picked) {
    const std::string group = group_of(item.segments);
    if (is_other ? in_other.count(group) == 0 : group != first) {
      continue;
    }
    bool member = true;
    if (!is_other) {
      for (std::size_t k = 1; k < depth && member; ++k) {
        member = item.segments.size() >= k + 2 && item.segments[k] == group_path[k];
      }
    }
    if (member) {
      under.push_back(&item);
    }
  }
  if (under.empty()) {
    return entries;
  }
  heading = cut_left(path_text(group_path), kChooserHeadingChars) + " (" +
    std::to_string(under.size()) + ")";

  // The next segment of the topics that have one below this level.
  std::map<std::string, std::size_t> next;
  for (const Picked * item : under) {
    if (item->segments.size() >= depth + 2) {
      ++next[item->segments[depth]];
    }
  }
  const bool sub_groups = !is_other && first != kChooserRootKey && depth < kChooserMaxDepth &&
    under.size() > kChooserSubGroupAbove && next.size() >= 2;
  if (sub_groups) {
    for (const auto & group : next) {
      if (entries.size() < kChooserMaxTopics) {
        entries.push_back(group_entry(group.first, group.second));
      }
    }
  }
  for (const Picked * item : under) {
    if (entries.size() >= kChooserMaxTopics) {
      break;
    }
    if (!sub_groups || item->segments.size() < depth + 2) {
      entries.push_back(topic_entry(*item->topic));
    }
  }
  return entries;
}

}  // namespace qar_rviz_streaming
