// Copyright 2026 QuaternAR
// SPDX-License-Identifier: MIT

#ifndef QAR_RVIZ_STREAMING__AR_TOPICS_PAGE_HPP_
#define QAR_RVIZ_STREAMING__AR_TOPICS_PAGE_HPP_

/// @file ar_topics_page.hpp
/// @brief The page of the Topics panel: the strip of tabs and the action row of
/// @ref ArTopicsPanelState, the existing page of every chosen topic and the TF tree section, all
/// in one widget tree. Pure: standard library and qar_ui_model.
///
/// ## Composition
///
/// The page is fixed when it is served, and the widgets of a topic page are made by its template.
/// So the page of the panel holds the widget tree of EVERY chosen topic, one container each, and
/// the document says which one is shown (`tabs.active`, the container's show-when-equal). A tab
/// press changes that one value; nothing is navigated, hidden or made again. Adding a topic needs
/// a new page, which the double buffer of @ref ArTopicsBuffer serves.
///
/// Ids and bindings of a topic are prefixed with its content id, `<cid>_<id>` and `<cid>.<path>`,
/// so that two topics never share one. Their data stands in the document of the page under `<cid>`:
/// the document of the topic's own session. The prefix is taken off again from an event by
/// @ref split_content_event, and the topic's own router sees the event as one of its own page.
///
/// ## The widgets
///
/// | Id | What |
/// |---|---|
/// | `qar_topics` | the root |
/// | `tp_strip`, `tp_left`, `tp_tab_<i>`, `tp_right` | the strip: two arrows and three tabs |
/// | `tp_action`, `tp_act_title`, `tp_act_detail`, `tp_popout`, `tp_remove` | the action row |
/// | `tp_empty`, `tp_empty_text`, `tp_empty_detail` | the empty states |
/// | `tp_content` | the scroll host that holds the contents |
/// | `<cid>__page`, `<cid>_<id>` | the container of a topic and its widgets |
/// | `tf__page` and the `tf_*` ids of @ref make_tf_section | the TF tree |
///
/// ## The frames page
///
/// @ref make_topics_frames_page_model makes the page of the Frames policy: the same strip, action
/// row and empty states, then `tp_frames`, the scroll host of the page, which holds twelve frames
/// (`tp_frame_<i>`, bound to `frames.f<i>.*` and shown while `tabs.slot` is `<i>`) and `tp_tf`,
/// the TF section, shown while `tabs.slot` is `tf`. It takes no argument: the page is the same for
/// no tab and for twelve, so adding or removing a topic is a change of the document and never of
/// the page. The host gives each frame the path of its topic's own page (@ref
/// ar_topics::frame_path_of_url of the page address) in `frames.f<i>.src`; the frame's page keeps
/// its own ids, bindings and document, and a control in it reaches its own router. Only the TF
/// section is part of this page's document and is routed here.

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "qar_ui_model/ui_model.hpp"
#include "qar_ui_model/ui_protocol.hpp"
#include "qar_ui_model/ui_value.hpp"

#include "qar_rviz_streaming/ar_topics_panel_state.hpp"

namespace qar_rviz_streaming
{
namespace ar_topics
{

constexpr const char * kPanelId = "qar_topics";   ///< root id == PanelSession::panel_id()
constexpr const char * kPageTitle = "Topics";
constexpr const char * kIdStrip = "tp_strip";
constexpr const char * kIdAction = "tp_action";
constexpr const char * kIdActTitle = "tp_act_title";
constexpr const char * kIdActDetail = "tp_act_detail";
constexpr const char * kIdEmpty = "tp_empty";
constexpr const char * kIdEmptyText = "tp_empty_text";
constexpr const char * kIdEmptyDetail = "tp_empty_detail";
constexpr const char * kIdContent = "tp_content";
constexpr const char * kIdBackBar = "tp_back_bar";
constexpr const char * kIdBackName = "tp_back_name";
/// The frames page: the scroll host of the page, a frame (`tp_frame_<slot>`) and the TF part.
constexpr const char * kIdFrames = "tp_frames";
constexpr const char * kIdFramePrefix = "tp_frame_";
constexpr const char * kIdTfHost = "tp_tf";
/// The container of a topic: `<cid>` + this.
constexpr const char * kPageSuffix = "__page";
/// The path of the name that the back bar of a popped-out topic shows.
constexpr const char * kPathPopOutName = "popout.name";

}  // namespace ar_topics

/// A topic of the page: its content id and its own page model (the model of its router). The
/// model is not kept.
struct TopicsPageContent
{
  std::string content_id;
  const qar_ui_model::UiModel * tool_model = nullptr;
};

/// `<cid>.<path>`, or `<cid>` for the empty path (the whole document of the topic).
std::string prefix_path(const std::string & cid, const std::string & path);

/// A copy of @p widget with the id, the binding, the label, visibility, detail, active, indent and
/// enabled bindings of it and of every child prefixed with @p cid. The empty binding of a
/// whole-document JsonInspector becomes `<cid>`. The columns of a table are paths relative to a
/// row and stay as they are; so do the action ids and the payloads.
qar_ui_model::Widget prefix_widget_tree(
  const qar_ui_model::Widget & widget, const std::string & cid);

/// @brief The page of the panel.
///
/// The root children of every content's model stand in one container each; a model without a
/// root or a null model gives an empty container. The TF tree section stands in the container
/// `tf__page` when @p with_tf. The page validates without a schema. Its initial data holds the
/// chrome document of an empty panel, the initial data of each content under its content id and
/// the initial document of the TF section.
qar_ui_model::UiModel make_topics_page_model(
  const std::vector<TopicsPageContent> & contents, bool with_tf);

/// @brief The page of the Frames policy (see the file comment): the chrome, twelve frames and the
/// TF section. It validates without a schema; its initial data holds the chrome document with the
/// frames switched on (every frame free) and the initial document of the TF section.
qar_ui_model::UiModel make_topics_frames_page_model();

/// "tp_frame_<slot>"
inline std::string frame_widget_id(std::size_t slot)
{
  return std::string(ar_topics::kIdFramePrefix) + std::to_string(slot);
}

/// Where an event of the page goes.
enum class TopicsEventTarget : std::uint8_t
{
  Unknown = 0,
  Chrome,   ///< `tp_*`: @ref route_topics_panel_event
  Tf,       ///< a control of the TF section: route_tf_event
  Content   ///< `c<n>_*`: @ref split_content_event, then the topic's own router
};

/// Which part of the page a control id belongs to.
TopicsEventTarget classify_topics_event(const std::string & control_id);

/// @brief Splits the event of a prefixed widget: `c1_xyz` with the path `c1.msg.x` becomes the
/// content id `c1` and the event `xyz` with the path `msg.x`, exactly the event of the topic's own
/// page. The action and the value are copied.
///
/// @return false for a control id that is not `c<digits>_<rest>`, and for a path that is not the
/// content id or does not start with it and a dot. With @p known only the content ids in it are
/// accepted. @p out is not changed when false is returned.
bool split_content_event(
  const qar_ui_model::ControlBody & in, std::string & cid, qar_ui_model::ControlBody & out);
bool split_content_event(
  const qar_ui_model::ControlBody & in, const std::vector<std::string> & known, std::string & cid,
  qar_ui_model::ControlBody & out);

enum class TopicsCommandKind : std::uint8_t
{
  None = 0,
  SelectTab,  ///< a tab of the strip: @ref TopicsCommand::slot
  Scroll,     ///< an arrow: @ref TopicsCommand::step -1 or +1
  PopOut,
  Remove,     ///< a second press has been made: the page asks for it (confirm)
  Back        ///< `< Back to Topics` of a popped-out topic
};
/// "none", "select_tab", "scroll", "pop_out", "remove", "back"
const char * to_string(TopicsCommandKind kind);

struct TopicsCommand
{
  TopicsCommandKind kind = TopicsCommandKind::None;
  std::size_t slot = 0;  ///< SelectTab: the slot of the strip (0 .. kTabSlots - 1)
  int step = 0;          ///< Scroll: -1 or +1
};

struct TopicsRouting
{
  bool ok = false;
  std::string error;      ///< verbatim into PanelSession::ack(event, false, error)
  TopicsCommand command;  ///< valid when ok
};

/// @brief Checks the widget id and the declared action of an event of the chrome and says what it
/// asks for. Refusals: "control event names no widget", "unknown control '<id>'" and "control
/// '<id>' declares action '<a>' but the event named '<b>'". An event that names no action is read
/// as the declared one.
TopicsRouting route_topics_panel_event(const qar_ui_model::ControlBody & control);

/// @brief The bar of a topic's own page while the topic is popped out: the button
/// `< Back to Topics` and the topic's name, shown while `popout.show` is true.
qar_ui_model::Widget make_popout_back_bar();

/// @brief A copy of a topic's page model with @ref make_popout_back_bar as its first row and the
/// paths `popout.show` (false) and `popout.name` ("") in its initial data. The topic's router keeps
/// the model it was made with: it never sees the bar's button.
qar_ui_model::UiModel with_popout_back_bar(const qar_ui_model::UiModel & model);

}  // namespace qar_rviz_streaming

#endif  // QAR_RVIZ_STREAMING__AR_TOPICS_PAGE_HPP_
