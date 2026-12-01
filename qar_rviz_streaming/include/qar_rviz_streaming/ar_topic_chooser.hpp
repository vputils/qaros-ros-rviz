// Copyright 2026 QuaternAR
// SPDX-License-Identifier: MIT

#ifndef QAR_RVIZ_STREAMING__AR_TOPIC_CHOOSER_HPP_
#define QAR_RVIZ_STREAMING__AR_TOPIC_CHOOSER_HPP_

/// @file ar_topic_chooser.hpp
/// @brief The topics of the ROS graph as the lists of the Topics tab: groups by namespace, the
/// topics inside a group and the filters. Pure: standard library and the entry type of the
/// control page.
///
/// There is no keyboard in AR, so a topic is reached by its group, by paging and by the filter.
/// The result is the whole list of one level; the state of the control page
/// (ar_control_panel_state.hpp) pages it, five entries a page (@ref kEntriesPerPage), and the view
/// says which level is open.
///
/// ## Groups
///
/// The first level lists one group per first name segment: `/robot1` for `/robot1/odom`, `/` for
/// a topic without a namespace. A graph with more than @ref kChooserMaxGroups groups lists the
/// first 63 and puts the rest into the last one, `other`. A group that holds more than
/// @ref kChooserSubGroupAbove topics and has at least two different next name segments is opened
/// into sub-groups, which stand first and are followed by the topics that sit directly in the
/// group; a sub-group may be opened into sub-groups once more, then the list is flat.
///
/// ## Filters
///
/// `All` lists every topic, `With a view` the topics whose type has a view of its own, `Chosen`
/// the chosen ones. A chosen topic that has left the graph stays on the list and says so in its
/// detail line. @ref chosen_entries is the flat list of the chosen topics in the order they were
/// chosen, which is the order of the tabs.

#include <cstddef>
#include <string>
#include <string_view>
#include <vector>

#include "qar_rviz_streaming/ar_control_panel_state.hpp"
#include "qar_rviz_streaming/ar_control_panel_view.hpp"
#include "qar_rviz_streaming/ar_ros_entity.hpp"
#include "qar_rviz_streaming/ar_tool_writability.hpp"

namespace qar_rviz_streaming
{

constexpr std::size_t kChooserMaxGroups = 64;      ///< groups of the first level
constexpr std::size_t kChooserMaxTopics = 200;     ///< entries of one group
constexpr std::size_t kChooserSubGroupAbove = 20;  ///< a group of more topics opens into sub-groups
constexpr std::size_t kChooserMaxDepth = 3;        ///< the longest path of an open group
constexpr std::size_t kChooserGroupChars = 20;     ///< characters of a group's name on its button
constexpr std::size_t kChooserTopicChars = 30;     ///< characters of a topic's name on its switch
constexpr std::size_t kChooserHeadingChars = 28;   ///< characters of the heading of an open group

/// The key of the last group when the graph has more than @ref kChooserMaxGroups of them.
constexpr const char * kChooserOtherKey = "other";
/// The group of the topics that have one name segment (`/clock`).
constexpr const char * kChooserRootKey = "/";

/// One topic of the census, as the chooser sees it.
struct ChooserTopic
{
  std::string name;       ///< "/robot1/odom"
  std::string type;       ///< "nav_msgs/msg/Odometry"; empty = not known
  std::string view_name;  ///< the view that claims the type ("odometry"); empty = the generic view
  bool chosen = false;    ///< it is in the Topics panel
  bool in_graph = true;   ///< something publishes or subscribes it now
  /// Its type has a writable view: the entry offers the `Writable` switch. Set by
  /// @ref make_chooser_topic from the kind and the type.
  bool can_write = false;
  /// It is in the Topics panel with its writable view (only meant when `chosen`).
  bool writable = false;

  bool has_view() const { return !view_name.empty(); }
};

/// @brief Whether a topic of @p type is offered the `Writable` switch: the rule of the desktop's
/// `AR tools` dialog, whose box `Allow publishing` is enabled only for a type that can be set
/// without a keyboard (@ref write_rule_for: `may_write`). A service and an action have their
/// request or goal form and no such switch. Which types start with the box on is a different
/// rule (`default_on`: Bool, Empty, Twist and TwistStamped).
bool topic_offers_writable_view(RosEntityKind kind, const std::string & type);

/// A topic of the graph or of the chosen set, with the view of its type filled in from the
/// catalog of the semantic templates (semantic_template_for_type). @p writable is the state of a
/// chosen topic's view; @p kind is Topic for a topic of the graph and the kind of a tool otherwise
/// (a service or an action is listed as chosen only and has no `Writable` switch).
ChooserTopic make_chooser_topic(
  const std::string & name, const std::string & type, bool chosen, bool in_graph,
  bool writable = false, RosEntityKind kind = RosEntityKind::Topic);

/// "/robot1/odom" -> {"robot1", "odom"}; empty segments are dropped.
std::vector<std::string> topic_segments(std::string_view name);

/// @p text, or "..." and its last @p max_chars - 3 characters when it is longer (names are
/// ASCII). A limit below 4 returns the text as it is.
std::string cut_left(std::string_view text, std::size_t max_chars);

/// The second line of a topic: `Odometry - odometry view`, `Foo - generic view`, and
/// ` - not in the graph` after either for a topic that has left the graph. A type that is not
/// known gives the view alone. The `Writable` switch of the entry says whether the view is
/// writable, so the line does not.
std::string chooser_topic_detail(const ChooserTopic & topic);

/// @brief The entries of one level of the Topics tab.
///
/// @p group_path is empty for the first level (the groups) and otherwise the open group:
/// `{"/robot1"}`, `{"/robot1", "sensors"}`, ... at most @ref kChooserMaxDepth keys. A group key
/// that does not exist gives an empty list. @p heading is empty for the first level and
/// otherwise `/robot1/sensors (14)`: the path cut at the left to @ref kChooserHeadingChars and the
/// number of topics inside it.
///
/// Group entries have `is_group` set, `key` = the segment (the first level: `/robot1`, `/`,
/// `other`) and `title` = the key cut to @ref kChooserGroupChars characters and the count. Topic
/// entries have `key` = the topic name, `title` = the name cut at the left to
/// @ref kChooserTopicChars, `detail` = @ref chooser_topic_detail, `on` = chosen, `can_write` = the
/// topic offers the `Writable` switch and `writable` = chosen with its writable view. The order is
/// that of the names for groups and that of @p topics for topics.
std::vector<ControlPanelListEntry> chooser_entries(
  const std::vector<ChooserTopic> & topics, TopicsFilter filter,
  const std::vector<std::string> & group_path, std::string & heading);

/// The chosen topics as one flat list of topic entries, in the order of @p topics (the order of
/// the tabs), whether or not they are in the graph.
std::vector<ControlPanelListEntry> chosen_entries(const std::vector<ChooserTopic> & topics);

/// How many topics of @p topics a filter lets through.
std::size_t chooser_count(const std::vector<ChooserTopic> & topics, TopicsFilter filter);

}  // namespace qar_rviz_streaming

#endif  // QAR_RVIZ_STREAMING__AR_TOPIC_CHOOSER_HPP_
