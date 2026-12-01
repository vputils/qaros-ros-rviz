// Copyright 2026 QuaternAR
// SPDX-License-Identifier: MIT

#include "qar_rviz_streaming/ar_topics_page.hpp"

#include <algorithm>
#include <utility>

#include "qar_ui_model/type_description.hpp"

#include "qar_rviz_streaming/ar_control_panel_model.hpp"
#include "qar_rviz_streaming/ar_tf_page.hpp"

namespace qar_rviz_streaming
{
namespace
{

namespace widgets = qar_ui_model::widgets;
using qar_ui_model::ControlBody;
using qar_ui_model::UiModel;
using qar_ui_model::UiValue;
using qar_ui_model::Widget;
using qar_ui_model::WidgetType;

/// A button of the page: one touch target high, with an acknowledgement-free press.
Widget press(const std::string & id, const char * text, const char * action)
{
  return widgets::button(id, text, action).with_compact();
}

Widget make_tab_slot(std::size_t slot)
{
  Widget tab = press(ar_topics::tab_button_id(slot), "Tab", ar_topics::kActionTab);
  // A slot without a topic stays in its place, dimmed and inert, so that the tabs never grow.
  tab.with_label_binding(ar_topics::strip_path(slot, "title"))
  .with_detail_binding(ar_topics::strip_path(slot, "detail"))
  .with_active_binding(ar_topics::strip_path(slot, "active"))
  .with_enabled_binding(ar_topics::strip_path(slot, "show"))
  .with_weight(5);
  return tab;
}

Widget make_strip()
{
  Widget strip = widgets::row(ar_topics::kIdStrip);
  strip.add(press(ar_topics::kIdLeft, "<", ar_topics::kActionScroll)
    .with_label_binding(ar_topics::kPathLeftText)
    .with_enabled_binding(ar_topics::kPathLeftOn).with_weight(2));
  for (std::size_t slot = 0; slot < ar_topics::kTabSlots; ++slot) {
    strip.add(make_tab_slot(slot));
  }
  strip.add(press(ar_topics::kIdRight, ">", ar_topics::kActionScroll)
    .with_label_binding(ar_topics::kPathRightText)
    .with_enabled_binding(ar_topics::kPathRightOn).with_weight(2));
  return strip;
}

Widget make_action_row()
{
  Widget text = widgets::column("tp_act_text");
  text.add(widgets::label(ar_topics::kIdActTitle, "")
    .with_label_binding(ar_topics::kPathActTitle));
  text.add(widgets::label(ar_topics::kIdActDetail, "")
    .with_label_binding(ar_topics::kPathActDetail).with_compact());
  text.with_weight(6);

  // The two buttons are wide enough for their words: a button text never wraps.
  Widget row = widgets::row(ar_topics::kIdAction);
  row.with_visible_binding(ar_topics::kPathActShow);
  row.add(std::move(text));
  row.add(press(ar_topics::kIdPopOut, ar_topics::kTextPopOut, ar_topics::kActionPopOut)
    .with_label_binding(ar_topics::kPathPopOutText)
    .with_enabled_binding(ar_topics::kPathPopOutOn).with_weight(4));
  row.add(press(ar_topics::kIdRemove, "Remove", ar_topics::kActionRemove).with_confirm()
    .with_weight(3));
  return row;
}

Widget make_empty_state()
{
  Widget empty = widgets::column(ar_topics::kIdEmpty);
  empty.with_visible_binding(ar_topics::kPathEmptyShow);
  empty.add(widgets::label(ar_topics::kIdEmptyText, "")
    .with_label_binding(ar_topics::kPathEmptyText));
  empty.add(widgets::label(ar_topics::kIdEmptyDetail, "")
    .with_label_binding(ar_topics::kPathEmptyDetail).with_compact());
  return empty;
}

/// A container that the document shows while the active tab is @p cid.
Widget page_container(const std::string & cid)
{
  Widget page = widgets::column(cid + ar_topics::kPageSuffix);
  page.with_visible_binding(ar_topics::kPathActive).with_visible_equals(UiValue(cid));
  return page;
}

void prefix_binding(std::string & binding, const std::string & cid)
{
  if (!binding.empty()) {
    binding = prefix_path(cid, binding);
  }
}

/// True for `c<digits>` followed by an underscore at @p id's start; @p cid_len gets the length of
/// the content id.
bool content_prefix(const std::string & id, std::size_t & cid_len)
{
  if (id.size() < 4 || id[0] != 'c') {
    return false;
  }
  std::size_t i = 1;
  while (i < id.size() && id[i] >= '0' && id[i] <= '9') {
    ++i;
  }
  if (i == 1 || i > 8 || i >= id.size() - 1 || id[i] != '_') {
    return false;
  }
  cid_len = i;
  return true;
}

std::string printable(const std::string & text)
{
  std::string out;
  for (const char c : text) {
    if (out.size() >= 24) {
      out += "...";
      break;
    }
    out += (c >= 0x20 && c < 0x7f) ? c : '?';
  }
  return out;
}

}  // namespace

std::string prefix_path(const std::string & cid, const std::string & path)
{
  return path.empty() ? cid : cid + "." + path;
}

Widget prefix_widget_tree(const Widget & widget, const std::string & cid)
{
  Widget out = widget;
  out.id = cid + "_" + widget.id;
  if (out.binding.empty() && widget.type == WidgetType::JsonInspector) {
    out.binding = cid;
  } else {
    prefix_binding(out.binding, cid);
  }
  prefix_binding(out.label_binding, cid);
  prefix_binding(out.visible_binding, cid);
  prefix_binding(out.detail_binding, cid);
  prefix_binding(out.active_binding, cid);
  prefix_binding(out.indent_binding, cid);
  prefix_binding(out.enabled_binding, cid);
  for (Widget & child : out.children) {
    child = prefix_widget_tree(child, cid);
  }
  return out;
}

namespace
{

/// The data of the page: the chrome (with the frames when asked) and the TF section.
UiValue page_initial_data(bool frames, bool with_tf)
{
  ArTopicsPanelState chrome;
  chrome.set_frames_enabled(frames);
  chrome.update();
  UiValue data = chrome.full_document();
  if (with_tf) {
    const UiValue tf = make_tf_initial_document();
    qar_ui_model::FieldPath path;
    if (const UiValue * section = qar_ui_model::get_path(tf, path)) {
      for (const qar_ui_model::UiObjectEntry & entry : section->entries()) {
        data.entries().push_back(entry);
      }
    }
  }
  return data;
}

}  // namespace

UiModel make_topics_frames_page_model()
{
  UiModel model;
  model.root = widgets::panel(ar_topics::kPanelId, ar_topics::kPageTitle);
  model.root.add(make_strip());
  model.root.add(make_action_row());
  model.root.add(make_empty_state());

  // The frames fill the rest of the page; the page of a topic pages itself inside its frame.
  Widget frames = widgets::column(ar_topics::kIdFrames).with_scroll_host();
  for (std::size_t slot = 0; slot < ar_topics::kFrameSlots; ++slot) {
    Widget frame = widgets::frame(
      frame_widget_id(slot), "Topic", ar_topics::frame_path(slot, "src"));
    frame.with_ready_binding(ar_topics::frame_path(slot, "ready"))
    .with_loading_binding(ar_topics::frame_path(slot, "loading"))
    .with_visible_binding(ar_topics::kPathSlot)
    .with_visible_equals(UiValue(std::to_string(slot)));
    frames.add(std::move(frame));
  }
  // The TF section is the last child of the same host (a page has one scroll host): it is shown
  // while the active tab is the TF tree and is sized to fit the panel. A host that holds frames
  // raises no paging rail (the runtime checks it): the page of a topic pages itself in its frame.
  Widget tf = widgets::column(ar_topics::kIdTfHost);
  tf.with_visible_binding(ar_topics::kPathSlot)
  .with_visible_equals(UiValue(std::string(ar_topics::kSlotTf)));
  tf.add(make_tf_section());
  frames.add(std::move(tf));
  model.root.add(std::move(frames));

  model.initial_data = page_initial_data(true, true);
  return model;
}

UiModel make_topics_page_model(const std::vector<TopicsPageContent> & contents, bool with_tf)
{
  UiModel model;
  model.root = widgets::panel(ar_topics::kPanelId, ar_topics::kPageTitle);
  model.root.add(make_strip());
  model.root.add(make_action_row());
  model.root.add(make_empty_state());

  Widget host = widgets::column(ar_topics::kIdContent).with_scroll_host();
  for (const TopicsPageContent & content : contents) {
    Widget page = page_container(content.content_id);
    if (content.tool_model != nullptr) {
      for (const Widget & child : content.tool_model->root.children) {
        page.add(prefix_widget_tree(child, content.content_id));
      }
    }
    host.add(std::move(page));
  }
  if (with_tf) {
    Widget page = page_container(ar_topics::kTfContentId);
    page.add(make_tf_section());
    host.add(std::move(page));
  }
  model.root.add(std::move(host));

  ArTopicsPanelState chrome;
  chrome.update();
  UiValue data = chrome.full_document();
  std::string error;
  for (const TopicsPageContent & content : contents) {
    qar_ui_model::FieldPath path;
    if (content.tool_model != nullptr && !content.tool_model->initial_data.is_null() &&
      qar_ui_model::FieldPath::parse(content.content_id, path, error))
    {
      qar_ui_model::set_path(data, path, content.tool_model->initial_data, error);
    }
  }
  if (with_tf) {
    const UiValue tf = make_tf_initial_document();
    qar_ui_model::FieldPath path;
    if (const UiValue * section = qar_ui_model::get_path(tf, path)) {
      for (const qar_ui_model::UiObjectEntry & entry : section->entries()) {
        data.entries().push_back(entry);
      }
    }
  }
  model.initial_data = std::move(data);
  return model;
}

TopicsEventTarget classify_topics_event(const std::string & control_id)
{
  std::size_t cid_len = 0;
  if (control_id.compare(0, 3, "tp_") == 0) {
    return TopicsEventTarget::Chrome;
  }
  if (is_tf_control(control_id)) {
    return TopicsEventTarget::Tf;
  }
  if (content_prefix(control_id, cid_len)) {
    return TopicsEventTarget::Content;
  }
  return TopicsEventTarget::Unknown;
}

bool split_content_event(const ControlBody & in, std::string & cid, ControlBody & out)
{
  std::size_t cid_len = 0;
  if (!content_prefix(in.control, cid_len)) {
    return false;
  }
  const std::string id = in.control.substr(0, cid_len);
  std::string path;
  if (!in.path.empty()) {
    if (in.path == id) {
      path.clear();
    } else if (in.path.size() > id.size() + 1 && in.path.compare(0, id.size() + 1, id + ".") == 0) {
      path = in.path.substr(id.size() + 1);
    } else {
      return false;
    }
  }
  ControlBody split = in;
  split.control = in.control.substr(cid_len + 1);
  split.path = std::move(path);
  cid = id;
  out = std::move(split);
  return true;
}

bool split_content_event(
  const ControlBody & in, const std::vector<std::string> & known, std::string & cid,
  ControlBody & out)
{
  std::string id;
  ControlBody split;
  if (!split_content_event(in, id, split) ||
    std::find(known.begin(), known.end(), id) == known.end())
  {
    return false;
  }
  cid = std::move(id);
  out = std::move(split);
  return true;
}

const char * to_string(TopicsCommandKind kind)
{
  switch (kind) {
    case TopicsCommandKind::SelectTab: return "select_tab";
    case TopicsCommandKind::Scroll: return "scroll";
    case TopicsCommandKind::PopOut: return "pop_out";
    case TopicsCommandKind::Remove: return "remove";
    case TopicsCommandKind::Back: return "back";
    case TopicsCommandKind::None: break;
  }
  return "none";
}

TopicsRouting route_topics_panel_event(const ControlBody & control)
{
  TopicsRouting routing;
  const auto refuse = [&routing](std::string text) {
      routing.ok = false;
      routing.error = std::move(text);
      return routing;
    };
  if (control.control.empty()) {
    return refuse("control event names no widget");
  }
  const std::string & id = control.control;
  TopicsCommand command;
  const char * declared = nullptr;
  std::size_t slot = 0;
  if (ar_control::parse_slot_id(id, ar_topics::kIdTabPrefix, ar_topics::kTabSlots, slot)) {
    command.kind = TopicsCommandKind::SelectTab;
    command.slot = slot;
    declared = ar_topics::kActionTab;
  } else if (id == ar_topics::kIdLeft || id == ar_topics::kIdRight) {
    command.kind = TopicsCommandKind::Scroll;
    command.step = id == ar_topics::kIdLeft ? -1 : 1;
    declared = ar_topics::kActionScroll;
  } else if (id == ar_topics::kIdPopOut) {
    command.kind = TopicsCommandKind::PopOut;
    declared = ar_topics::kActionPopOut;
  } else if (id == ar_topics::kIdRemove) {
    command.kind = TopicsCommandKind::Remove;
    declared = ar_topics::kActionRemove;
  } else if (id == ar_topics::kIdBack) {
    command.kind = TopicsCommandKind::Back;
    declared = ar_topics::kActionBack;
  } else {
    return refuse("unknown control '" + printable(id) + "'");
  }
  if (!control.action.empty() && control.action != declared) {
    return refuse(
      "control '" + id + "' declares action '" + declared + "' but the event named '" +
      printable(control.action) + "'");
  }
  routing.ok = true;
  routing.error.clear();
  routing.command = command;
  return routing;
}

Widget make_popout_back_bar()
{
  Widget bar = widgets::row(ar_topics::kIdBackBar);
  bar.with_visible_binding(ar_topics::kPathPopOutShow);
  bar.add(press(ar_topics::kIdBack, "< Back to Topics", ar_topics::kActionBack).with_weight(3));
  bar.add(widgets::label(ar_topics::kIdBackName, "")
    .with_label_binding(ar_topics::kPathPopOutName).with_compact().with_weight(5));
  return bar;
}

UiModel with_popout_back_bar(const UiModel & model)
{
  UiModel out = model;
  out.root.children.insert(out.root.children.begin(), make_popout_back_bar());
  std::string error;
  qar_ui_model::FieldPath show;
  qar_ui_model::FieldPath name;
  if (out.initial_data.is_null()) {
    out.initial_data = UiValue::object();
  }
  if (qar_ui_model::FieldPath::parse(ar_topics::kPathPopOutShow, show, error)) {
    qar_ui_model::set_path(out.initial_data, show, UiValue(false), error);
  }
  if (qar_ui_model::FieldPath::parse(ar_topics::kPathPopOutName, name, error)) {
    qar_ui_model::set_path(out.initial_data, name, UiValue(""), error);
  }
  return out;
}

}  // namespace qar_rviz_streaming
