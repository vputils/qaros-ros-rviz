// Copyright 2026 QuaternAR
// SPDX-License-Identifier: MIT
//
// The composed page of the Topics panel: the chrome, the pages of the chosen topics with their ids
// and bindings prefixed, the TF section, the router of the chrome and the split of an event of a
// prefixed widget. Pure C++17 and qar_ui_model.

#include "qar_rviz_streaming/ar_topics_page.hpp"

#include <iostream>
#include <set>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "qar_ui_model/html_renderer.hpp"
#include "qar_ui_model/page_metrics.hpp"
#include "qar_ui_model/type_description.hpp"
#include "qar_ui_model/ui_protocol.hpp"

#include "qar_rviz_streaming/ar_semantic_templates.hpp"
#include "qar_rviz_streaming/ar_tf_page.hpp"

namespace
{

using qar_rviz_streaming::ar_topics::kTfContentId;
using qar_rviz_streaming::make_topics_page_model;
using qar_rviz_streaming::prefix_path;
using qar_rviz_streaming::prefix_widget_tree;
using qar_rviz_streaming::split_content_event;
using qar_rviz_streaming::TopicsCommandKind;
using qar_rviz_streaming::TopicsEventTarget;
using qar_rviz_streaming::TopicsPageContent;
using qar_ui_model::ArTheme;
using qar_ui_model::ControlBody;
using qar_ui_model::FieldDescription;
using qar_ui_model::FieldKind;
using qar_ui_model::MessageDescriptionBuilder;
using qar_ui_model::MessageDescriptionPtr;
using qar_ui_model::UiModel;
using qar_ui_model::UiValue;
using qar_ui_model::Widget;
using qar_ui_model::WidgetType;
namespace widgets = qar_ui_model::widgets;

// --- Message descriptions of a few of the types the templates claim --------------------------

MessageDescriptionPtr time_type()
{
  return MessageDescriptionBuilder("builtin_interfaces/msg/Time")
         .field(FieldDescription::primitive("sec", FieldKind::Int32))
         .field(FieldDescription::primitive("nanosec", FieldKind::UInt32))
         .build();
}

MessageDescriptionPtr header_type()
{
  return MessageDescriptionBuilder("std_msgs/msg/Header")
         .field(FieldDescription::nested("stamp", time_type()))
         .field(FieldDescription::primitive("frame_id", FieldKind::String))
         .build();
}

MessageDescriptionPtr vector3_type()
{
  return MessageDescriptionBuilder("geometry_msgs/msg/Vector3")
         .field(FieldDescription::primitive("x", FieldKind::Float64))
         .field(FieldDescription::primitive("y", FieldKind::Float64))
         .field(FieldDescription::primitive("z", FieldKind::Float64))
         .build();
}

MessageDescriptionPtr point_type()
{
  return MessageDescriptionBuilder("geometry_msgs/msg/Point")
         .field(FieldDescription::primitive("x", FieldKind::Float64))
         .field(FieldDescription::primitive("y", FieldKind::Float64))
         .field(FieldDescription::primitive("z", FieldKind::Float64))
         .build();
}

MessageDescriptionPtr quaternion_type()
{
  return MessageDescriptionBuilder("geometry_msgs/msg/Quaternion")
         .field(FieldDescription::primitive("x", FieldKind::Float64))
         .field(FieldDescription::primitive("y", FieldKind::Float64))
         .field(FieldDescription::primitive("z", FieldKind::Float64))
         .field(FieldDescription::primitive("w", FieldKind::Float64))
         .build();
}

MessageDescriptionPtr pose_type()
{
  return MessageDescriptionBuilder("geometry_msgs/msg/Pose")
         .field(FieldDescription::nested("position", point_type()))
         .field(FieldDescription::nested("orientation", quaternion_type()))
         .build();
}

MessageDescriptionPtr twist_type()
{
  return MessageDescriptionBuilder("geometry_msgs/msg/Twist")
         .field(FieldDescription::nested("linear", vector3_type()))
         .field(FieldDescription::nested("angular", vector3_type()))
         .build();
}

MessageDescriptionPtr odometry_type()
{
  MessageDescriptionPtr pose = MessageDescriptionBuilder("geometry_msgs/msg/PoseWithCovariance")
    .field(FieldDescription::nested("pose", pose_type()))
    .field(FieldDescription::primitive("covariance", FieldKind::Float64).fixed_array(36))
    .build();
  MessageDescriptionPtr twist = MessageDescriptionBuilder("geometry_msgs/msg/TwistWithCovariance")
    .field(FieldDescription::nested("twist", twist_type()))
    .field(FieldDescription::primitive("covariance", FieldKind::Float64).fixed_array(36))
    .build();
  return MessageDescriptionBuilder("nav_msgs/msg/Odometry")
         .field(FieldDescription::nested("header", header_type()))
         .field(FieldDescription::primitive("child_frame_id", FieldKind::String))
         .field(FieldDescription::nested("pose", pose))
         .field(FieldDescription::nested("twist", twist))
         .build();
}

MessageDescriptionPtr imu_type()
{
  return MessageDescriptionBuilder("sensor_msgs/msg/Imu")
         .field(FieldDescription::nested("header", header_type()))
         .field(FieldDescription::nested("orientation", quaternion_type()))
         .field(
    FieldDescription::primitive("orientation_covariance", FieldKind::Float64).fixed_array(9))
         .field(FieldDescription::nested("angular_velocity", vector3_type()))
         .field(
    FieldDescription::primitive("angular_velocity_covariance", FieldKind::Float64)
    .fixed_array(9))
         .field(FieldDescription::nested("linear_acceleration", vector3_type()))
         .field(
    FieldDescription::primitive("linear_acceleration_covariance", FieldKind::Float64)
    .fixed_array(9))
         .build();
}

MessageDescriptionPtr diagnostic_array_type()
{
  MessageDescriptionPtr key_value = MessageDescriptionBuilder("diagnostic_msgs/msg/KeyValue")
    .field(FieldDescription::primitive("key", FieldKind::String))
    .field(FieldDescription::primitive("value", FieldKind::String))
    .build();
  MessageDescriptionPtr status = MessageDescriptionBuilder("diagnostic_msgs/msg/DiagnosticStatus")
    .field(FieldDescription::primitive("level", FieldKind::Byte))
    .field(FieldDescription::primitive("name", FieldKind::String))
    .field(FieldDescription::primitive("message", FieldKind::String))
    .field(FieldDescription::primitive("hardware_id", FieldKind::String))
    .field(FieldDescription::nested("values", key_value).unbounded_array())
    .build();
  return MessageDescriptionBuilder("diagnostic_msgs/msg/DiagnosticArray")
         .field(FieldDescription::nested("header", header_type()))
         .field(FieldDescription::nested("status", status).unbounded_array())
         .build();
}

MessageDescriptionPtr string_type()
{
  return MessageDescriptionBuilder("std_msgs/msg/String")
         .field(FieldDescription::primitive("data", FieldKind::String))
         .build();
}

qar_rviz_streaming::PanelGenerationResult generate(
  const std::string & name, const std::string & type, MessageDescriptionPtr description,
  bool writable = false)
{
  qar_rviz_streaming::PanelTemplateRegistry registry;
  qar_rviz_streaming::register_semantic_templates(registry);
  qar_rviz_streaming::PanelGenerationRequest request;
  request.entity = qar_rviz_streaming::RosEntityRef{
    qar_rviz_streaming::RosEntityKind::Topic, name, type};
  request.message = std::move(description);
  request.writable = writable;
  return registry.generate(request);
}

/// The topic models of the page tests: a template per kind of layout.
struct Tools
{
  std::vector<qar_rviz_streaming::PanelGenerationResult> results;
  std::vector<std::string> cids;

  Tools()
  {
    results.push_back(generate("/odom", "nav_msgs/msg/Odometry", odometry_type()));
    results.push_back(generate("/imu", "sensor_msgs/msg/Imu", imu_type()));
    results.push_back(generate("/diag", "diagnostic_msgs/msg/DiagnosticArray",
      diagnostic_array_type()));
    results.push_back(generate("/cmd_vel", "geometry_msgs/msg/Twist", twist_type(), true));
    results.push_back(generate("/chatter", "std_msgs/msg/String", string_type()));
    for (std::size_t i = 0; i < results.size(); ++i) {
      cids.push_back("c" + std::to_string(i + 1));
    }
  }

  std::vector<TopicsPageContent> contents() const
  {
    std::vector<TopicsPageContent> out;
    for (std::size_t i = 0; i < results.size(); ++i) {
      out.push_back(TopicsPageContent{cids[i], &results[i].model});
    }
    return out;
  }
};

bool has_errors(const std::vector<qar_ui_model::UiProblem> & problems)
{
  return !qar_ui_model::is_valid(problems);
}

std::string describe(const std::vector<qar_ui_model::UiProblem> & problems)
{
  std::string text;
  for (const qar_ui_model::UiProblem & problem : problems) {
    text += problem.widget_id + ": " + problem.message + "\n";
  }
  return text;
}

void collect_ids(const Widget & widget, std::vector<std::string> & ids)
{
  ids.push_back(widget.id);
  for (const Widget & child : widget.children) {
    collect_ids(child, ids);
  }
}

/// Every non-empty binding of a widget tree, whatever the kind of binding.
void collect_bindings(const Widget & widget, std::vector<std::string> & bindings)
{
  for (const std::string * binding : {&widget.binding, &widget.label_binding,
      &widget.visible_binding, &widget.detail_binding, &widget.active_binding,
      &widget.indent_binding, &widget.enabled_binding})
  {
    if (!binding->empty()) {
      bindings.push_back(*binding);
    }
  }
  for (const Widget & child : widget.children) {
    collect_bindings(child, bindings);
  }
}

const Widget * find_widget(const Widget & root, const std::string & id)
{
  if (root.id == id) {
    return &root;
  }
  for (const Widget & child : root.children) {
    if (const Widget * found = find_widget(child, id)) {
      return found;
    }
  }
  return nullptr;
}

ControlBody event(
  const std::string & control, const std::string & action = "", const std::string & path = "",
  UiValue value = UiValue())
{
  ControlBody body;
  body.control = control;
  body.action = action;
  body.path = path;
  body.value = std::move(value);
  return body;
}

}  // namespace

TEST(ArTopicsPage, EveryComposedPageValidatesAndRenders)
{
  const Tools tools;
  for (const auto & result : tools.results) {
    ASSERT_TRUE(result.ok) << result.template_name << ": " << result.error;
  }
  const UiModel model = make_topics_page_model(tools.contents(), true);
  const auto problems = qar_ui_model::validate(model);
  EXPECT_FALSE(has_errors(problems)) << describe(problems);

  qar_ui_model::HtmlRenderOptions options;
  options.chrome = qar_ui_model::PageChrome::Overlay;
  std::string html;
  std::vector<qar_ui_model::UiProblem> render_problems;
  ASSERT_TRUE(qar_ui_model::render_html_page(model, options, html, render_problems))
    << describe(render_problems);
  EXPECT_NE(html.find("data-qar-id=\"tp_strip\""), std::string::npos);
  EXPECT_NE(html.find("data-qar-id=\"c1__page\""), std::string::npos);
  EXPECT_NE(html.find("data-qar-id=\"tf__page\""), std::string::npos);
  EXPECT_NE(html.find("data-qar-id=\"c4_"), std::string::npos);
  // The page of a topic is shown only while the active tab is its own.
  EXPECT_EQ(model.root.children.back().id, "tp_content");
  EXPECT_TRUE(model.root.children.back().scroll_host);
  const std::size_t templates = tools.results.size() + 1;
  EXPECT_EQ(model.root.children.back().children.size(), templates);
  std::cout << "ar_topics_page: " << templates << " contents, " << html.size() << " bytes\n";
}

TEST(ArTopicsPage, EveryContainerOfATopicShowsWhileTheActiveTabIsItsContentId)
{
  const Tools tools;
  const UiModel model = make_topics_page_model(tools.contents(), true);
  const Widget & host = model.root.children.back();
  std::vector<std::string> shown_for;
  for (const Widget & page : host.children) {
    EXPECT_EQ(page.visible_binding, "tabs.active");
    ASSERT_TRUE(page.visible_equals.is_string());
    shown_for.push_back(page.visible_equals.as_string());
    EXPECT_EQ(page.id, page.visible_equals.as_string() + "__page");
  }
  EXPECT_EQ(shown_for, (std::vector<std::string>{"c1", "c2", "c3", "c4", "c5", "tf"}));
}

TEST(ArTopicsPage, TwoContentsNeverShareAnIdAndEveryIdIsLegalAndShort)
{
  const Tools tools;
  std::vector<TopicsPageContent> contents = tools.contents();
  // The same model twice under two content ids, as two topics of one type are.
  contents.push_back(TopicsPageContent{"c6", &tools.results[0].model});
  contents.push_back(TopicsPageContent{"c999", &tools.results[0].model});
  const UiModel model = make_topics_page_model(contents, true);
  std::vector<std::string> ids;
  collect_ids(model.root, ids);
  const std::set<std::string> unique(ids.begin(), ids.end());
  EXPECT_EQ(unique.size(), ids.size()) << "an id is used twice";
  for (const std::string & id : ids) {
    EXPECT_TRUE(qar_ui_model::is_valid_widget_id(id)) << id;
    EXPECT_LE(id.size(), 128u) << id;
  }
  EXPECT_FALSE(has_errors(qar_ui_model::validate(model)));
}

TEST(ArTopicsPage, EveryIdOfTheTemplatesFitsWithAFiveByteContentPrefix)
{
  const Tools tools;
  std::size_t longest = 0;
  std::string longest_id;
  for (const auto & result : tools.results) {
    std::vector<std::string> ids;
    collect_ids(result.model.root, ids);
    for (const std::string & id : ids) {
      if (id.size() > longest) {
        longest = id.size();
        longest_id = id;
      }
    }
  }
  std::cout << "ar_topics_page: the longest template id is " << longest << " bytes (" << longest_id
            << ")\n";
  EXPECT_LE(longest + 5, 128u);
}

TEST(ArTopicsPage, PrefixingCoversEveryKindOfBindingAndLeavesTheRestAlone)
{
  Widget w = widgets::value("v", "msg.pose.x", "X");
  w.with_label_binding("msg.name").with_visible_binding("status.show")
  .with_detail_binding("msg.unit").with_active_binding("msg.mark")
  .with_indent_binding("msg.level").with_enabled_binding("draft.on")
  .with_visible_equals(UiValue("ready")).with_action("ros.set").with_payload(UiValue(7));
  Widget column = widgets::column("col");
  column.add(std::move(w));
  Widget table = widgets::table(
    "tbl", "msg.rows", "Rows", {qar_ui_model::TableColumn{"Name", "name", "", std::nullopt}});
  column.add(std::move(table));
  column.add(widgets::label("lab", "text"));

  const Widget out = prefix_widget_tree(column, "c7");
  EXPECT_EQ(out.id, "c7_col");
  const Widget & v = out.children[0];
  EXPECT_EQ(v.id, "c7_v");
  EXPECT_EQ(v.binding, "c7.msg.pose.x");
  EXPECT_EQ(v.label_binding, "c7.msg.name");
  EXPECT_EQ(v.visible_binding, "c7.status.show");
  EXPECT_EQ(v.detail_binding, "c7.msg.unit");
  EXPECT_EQ(v.active_binding, "c7.msg.mark");
  EXPECT_EQ(v.indent_binding, "c7.msg.level");
  EXPECT_EQ(v.enabled_binding, "c7.draft.on");
  EXPECT_EQ(v.visible_equals, UiValue("ready")) << "the compared word is not a path";
  EXPECT_EQ(v.action, "ros.set") << "the action ids are the router's vocabulary";
  EXPECT_EQ(v.payload, UiValue(7));
  const Widget & t = out.children[1];
  EXPECT_EQ(t.binding, "c7.msg.rows");
  ASSERT_EQ(t.columns.size(), 1u);
  EXPECT_EQ(t.columns[0].path, "name") << "a column is relative to its row";
  const Widget & lab = out.children[2];
  EXPECT_EQ(lab.id, "c7_lab");
  EXPECT_TRUE(lab.binding.empty());
  EXPECT_TRUE(lab.label_binding.empty());
}

TEST(ArTopicsPage, TheEmptyBindingOfAWholeDocumentInspectorBecomesTheContentId)
{
  const Widget inspector = widgets::json_inspector("all");
  EXPECT_EQ(prefix_widget_tree(inspector, "c3").binding, "c3");
  const Widget part = widgets::json_inspector("part", "msg.data");
  EXPECT_EQ(prefix_widget_tree(part, "c3").binding, "c3.msg.data");
  EXPECT_EQ(prefix_path("c3", ""), "c3");
  EXPECT_EQ(prefix_path("c3", "msg.x"), "c3.msg.x");
}

TEST(ArTopicsPage, EveryBindingOfAComposedTopicStartsWithItsContentId)
{
  const Tools tools;
  const UiModel model = make_topics_page_model(tools.contents(), false);
  for (std::size_t i = 0; i < tools.cids.size(); ++i) {
    const Widget * page = find_widget(model.root, tools.cids[i] + "__page");
    ASSERT_NE(page, nullptr);
    std::vector<std::string> bindings;
    for (const Widget & child : page->children) {
      collect_bindings(child, bindings);
    }
    EXPECT_FALSE(bindings.empty()) << tools.cids[i];
    for (const std::string & binding : bindings) {
      EXPECT_TRUE(binding == tools.cids[i] || binding.compare(0, tools.cids[i].size() + 1,
        tools.cids[i] + ".") == 0) << binding;
    }
  }
}

TEST(ArTopicsPage, TheDocumentOfATopicStandsUnderItsContentIdInTheInitialData)
{
  const Tools tools;
  const UiModel model = make_topics_page_model(tools.contents(), true);
  ASSERT_TRUE(model.initial_data.is_object());
  qar_ui_model::FieldPath path;
  std::string error;
  ASSERT_TRUE(qar_ui_model::FieldPath::parse("c1.msg.pose", path, error)) << error;
  EXPECT_NE(qar_ui_model::get_path(model.initial_data, path), nullptr);
  ASSERT_TRUE(qar_ui_model::FieldPath::parse("tabs.active", path, error));
  EXPECT_NE(qar_ui_model::get_path(model.initial_data, path), nullptr) << "the chrome document";
  ASSERT_TRUE(qar_ui_model::FieldPath::parse("tf.mode", path, error));
  EXPECT_NE(qar_ui_model::get_path(model.initial_data, path), nullptr) << "the TF document";
  const UiModel without_tf = make_topics_page_model(tools.contents(), false);
  EXPECT_EQ(qar_ui_model::get_path(without_tf.initial_data, path), nullptr);
  EXPECT_EQ(find_widget(without_tf.root, "tf__page"), nullptr);
  EXPECT_NE(find_widget(model.root, "tf_section"), nullptr);
  EXPECT_NE(find_widget(model.root, "tf__page"), nullptr);
}

TEST(ArTopicsPage, AnEmptyPageHasTheChromeAndNothingElse)
{
  const UiModel model = make_topics_page_model({}, false);
  EXPECT_FALSE(has_errors(qar_ui_model::validate(model)));
  EXPECT_EQ(model.root.id, "qar_topics");
  EXPECT_EQ(model.root.type, WidgetType::Panel);
  ASSERT_EQ(model.root.children.size(), 4u);
  EXPECT_EQ(model.root.children[0].id, "tp_strip");
  EXPECT_EQ(model.root.children[1].id, "tp_action");
  EXPECT_EQ(model.root.children[2].id, "tp_empty");
  EXPECT_EQ(model.root.children[3].id, "tp_content");
  EXPECT_TRUE(model.root.children[3].children.empty());

  // A content without a model is an empty container.
  const UiModel gap = make_topics_page_model({TopicsPageContent{"c1", nullptr}}, false);
  EXPECT_FALSE(has_errors(qar_ui_model::validate(gap)));
  ASSERT_EQ(gap.root.children[3].children.size(), 1u);
  EXPECT_TRUE(gap.root.children[3].children[0].children.empty());
}

TEST(ArTopicsPage, TheStripAndTheActionRowBindToTheDocumentOfTheState)
{
  const UiModel model = make_topics_page_model({}, false);
  const Widget * left = find_widget(model.root, "tp_left");
  ASSERT_NE(left, nullptr);
  EXPECT_EQ(left->label_binding, "strip.left_text");
  EXPECT_EQ(left->enabled_binding, "strip.left_on");
  EXPECT_EQ(left->action, "tp.scroll");
  const Widget * tab = find_widget(model.root, "tp_tab_2");
  ASSERT_NE(tab, nullptr);
  EXPECT_EQ(tab->label_binding, "strip.s2.title");
  EXPECT_EQ(tab->detail_binding, "strip.s2.detail");
  EXPECT_EQ(tab->active_binding, "strip.s2.active");
  EXPECT_EQ(tab->action, "tp.tab");
  const Widget * remove = find_widget(model.root, "tp_remove");
  ASSERT_NE(remove, nullptr);
  EXPECT_TRUE(remove->confirm) << "the second press of the existing pages";
  EXPECT_EQ(remove->action, "tp.remove");
  const Widget * pop = find_widget(model.root, "tp_popout");
  ASSERT_NE(pop, nullptr);
  EXPECT_EQ(pop->label_binding, "act.popout_text");
  EXPECT_EQ(pop->enabled_binding, "act.popout_on");
  EXPECT_EQ(find_widget(model.root, "tp_action")->visible_binding, "act.show");
  EXPECT_EQ(find_widget(model.root, "tp_empty")->visible_binding, "empty.show");
}

TEST(ArTopicsPage, TheRouterNamesWhatAnEventOfTheChromeAsksFor)
{
  using qar_rviz_streaming::route_topics_panel_event;
  auto routing = route_topics_panel_event(event("tp_tab_1", "tp.tab"));
  ASSERT_TRUE(routing.ok) << routing.error;
  EXPECT_EQ(routing.command.kind, TopicsCommandKind::SelectTab);
  EXPECT_EQ(routing.command.slot, 1u);
  routing = route_topics_panel_event(event("tp_tab_2"));
  ASSERT_TRUE(routing.ok) << "an event without an action is read as the declared one";
  EXPECT_EQ(routing.command.slot, 2u);
  routing = route_topics_panel_event(event("tp_left", "tp.scroll"));
  ASSERT_TRUE(routing.ok);
  EXPECT_EQ(routing.command.kind, TopicsCommandKind::Scroll);
  EXPECT_EQ(routing.command.step, -1);
  routing = route_topics_panel_event(event("tp_right", "tp.scroll"));
  EXPECT_EQ(routing.command.step, 1);
  EXPECT_EQ(route_topics_panel_event(event("tp_popout", "tp.popout")).command.kind,
    TopicsCommandKind::PopOut);
  EXPECT_EQ(route_topics_panel_event(event("tp_remove", "tp.remove")).command.kind,
    TopicsCommandKind::Remove);
  EXPECT_EQ(route_topics_panel_event(event("tp_back", "tp.back")).command.kind,
    TopicsCommandKind::Back);
}

TEST(ArTopicsPage, TheRouterRefusesWhatTheChromeDoesNotHave)
{
  using qar_rviz_streaming::route_topics_panel_event;
  EXPECT_EQ(route_topics_panel_event(event("")).error, "control event names no widget");
  for (const char * id :
    {"tp_tab_3", "tp_tab_07", "tp_tab_", "tp_tab_x", "tp_up", "c9_x", "tf_up"})
  {
    const auto routing = route_topics_panel_event(event(id));
    EXPECT_FALSE(routing.ok) << id;
    EXPECT_EQ(routing.error, std::string("unknown control '") + id + "'");
  }
  const auto mismatch = route_topics_panel_event(event("tp_popout", "tp.remove"));
  EXPECT_FALSE(mismatch.ok);
  EXPECT_EQ(
    mismatch.error,
    "control 'tp_popout' declares action 'tp.popout' but the event named 'tp.remove'");
  EXPECT_EQ(
    route_topics_panel_event(event(std::string("tp_x") + std::string(40, 'y'))).error.size(), 45u)
    << "the id is cut at 24 characters in the text of the refusal";
}

TEST(ArTopicsPage, AnEventOfAPrefixedWidgetIsSplitIntoTheContentAndTheEventOfItsOwnPage)
{
  std::string cid;
  ControlBody out;
  ASSERT_TRUE(split_content_event(
      event("c12_draft_publish", "ros.publish", "c12.draft", UiValue(true)), cid, out));
  EXPECT_EQ(cid, "c12");
  EXPECT_EQ(out.control, "draft_publish");
  EXPECT_EQ(out.action, "ros.publish");
  EXPECT_EQ(out.path, "draft");
  EXPECT_EQ(out.value, UiValue(true));

  ASSERT_TRUE(split_content_event(event("c1_x", "", "c1.msg.pose.x", UiValue(1.5)), cid, out));
  EXPECT_EQ(out.path, "msg.pose.x");
  ASSERT_TRUE(split_content_event(event("c1_all", "", "c1"), cid, out));
  EXPECT_EQ(out.path, "") << "the whole document of the topic";
  ASSERT_TRUE(split_content_event(event("c1_btn", "ar.open_video"), cid, out));
  EXPECT_EQ(out.path, "");
  EXPECT_EQ(out.action, "ar.open_video");
  ASSERT_TRUE(split_content_event(event("c3_a_b_c"), cid, out));
  EXPECT_EQ(out.control, "a_b_c") << "only the first underscore is the prefix";
}

TEST(ArTopicsPage, AnEventThatIsNoContentEventIsNotSplitAndTheOutputStaysAsItWas)
{
  std::string cid = "keep";
  ControlBody out = event("keep_control");
  for (const char * id : {"tp_tab_1", "tf_up", "c_x", "c1", "c1_", "cx1_y", "c123456789_y", "x"}) {
    EXPECT_FALSE(split_content_event(event(id), cid, out)) << id;
  }
  // A path of another content, or one that only starts with the same characters.
  EXPECT_FALSE(split_content_event(event("c1_x", "", "c2.msg"), cid, out));
  EXPECT_FALSE(split_content_event(event("c1_x", "", "c12.msg"), cid, out));
  EXPECT_FALSE(split_content_event(event("c1_x", "", "c1msg"), cid, out));
  EXPECT_FALSE(split_content_event(event("c1_x", "", "c1."), cid, out));
  EXPECT_EQ(cid, "keep");
  EXPECT_EQ(out.control, "keep_control");
}

TEST(ArTopicsPage, AContentThatIsNotOnThePageIsRefusedWhenTheKnownOnesAreGiven)
{
  const std::vector<std::string> known = {"c1", "c2", "tf"};
  std::string cid;
  ControlBody out;
  EXPECT_TRUE(split_content_event(event("c2_x"), known, cid, out));
  EXPECT_EQ(cid, "c2");
  EXPECT_FALSE(split_content_event(event("c9_x"), known, cid, out));
  EXPECT_FALSE(split_content_event(event("tp_tab_7"), known, cid, out));
  EXPECT_EQ(cid, "c2");
}

TEST(ArTopicsPage, EachControlIdBelongsToOnePartOfThePage)
{
  using qar_rviz_streaming::classify_topics_event;
  EXPECT_EQ(classify_topics_event("tp_tab_0"), TopicsEventTarget::Chrome);
  EXPECT_EQ(classify_topics_event("tp_back"), TopicsEventTarget::Chrome);
  EXPECT_EQ(classify_topics_event("tf_sel_3"), TopicsEventTarget::Tf);
  EXPECT_EQ(classify_topics_event("tf_mode"), TopicsEventTarget::Tf);
  EXPECT_EQ(classify_topics_event("c4_draft_publish"), TopicsEventTarget::Content);
  EXPECT_EQ(classify_topics_event("tf_ro_head"), TopicsEventTarget::Unknown) << "not a control";
  EXPECT_EQ(classify_topics_event("cp_tab_1"), TopicsEventTarget::Unknown);
  EXPECT_EQ(classify_topics_event(""), TopicsEventTarget::Unknown);

  // Every control the chrome and the TF section declare is one of theirs.
  const UiModel model = make_topics_page_model({}, true);
  qar_ui_model::walk_widgets(
    model.root, [](const Widget & w, const Widget *, std::size_t) {
      if (!w.action.empty() && w.id.compare(0, 3, "tp_") == 0) {
        EXPECT_EQ(classify_topics_event(w.id), TopicsEventTarget::Chrome) << w.id;
      }
      if (!w.action.empty() && w.id.compare(0, 3, "tf_") == 0) {
        EXPECT_EQ(classify_topics_event(w.id), TopicsEventTarget::Tf) << w.id;
      }
      return qar_ui_model::WalkControl::Continue;
    });
}

TEST(ArTopicsPage, ThePopOutBarIsTheFirstRowOfThePageOfAPoppedOutTopic)
{
  const Tools tools;
  const UiModel& original = tools.results[0].model;
  const UiModel popped = qar_rviz_streaming::with_popout_back_bar(original);
  ASSERT_EQ(popped.root.children.size(), original.root.children.size() + 1);
  EXPECT_EQ(popped.root.children[0].id, "tp_back_bar");
  EXPECT_EQ(popped.root.children[0].visible_binding, "popout.show");
  const Widget * back = find_widget(popped.root, "tp_back");
  ASSERT_NE(back, nullptr);
  EXPECT_EQ(back->action, "tp.back");
  EXPECT_EQ(back->label, "< Back to Topics");
  EXPECT_NE(find_widget(popped.root, "tp_back_name"), nullptr);
  EXPECT_FALSE(has_errors(qar_ui_model::validate(popped)));
  EXPECT_EQ(popped.root.children[1].id, original.root.children[0].id);
  // The original model, which the router of the topic keeps, never saw the bar.
  EXPECT_EQ(find_widget(original.root, "tp_back"), nullptr);

  qar_ui_model::FieldPath path;
  std::string error;
  ASSERT_TRUE(qar_ui_model::FieldPath::parse("popout.show", path, error));
  const UiValue * shown = qar_ui_model::get_path(popped.initial_data, path);
  ASSERT_NE(shown, nullptr);
  EXPECT_EQ(*shown, UiValue(false));
  ASSERT_TRUE(qar_ui_model::FieldPath::parse("popout.name", path, error));
  EXPECT_NE(qar_ui_model::get_path(popped.initial_data, path), nullptr);
  EXPECT_NE(qar_ui_model::get_path(popped.initial_data, path), nullptr);
  qar_ui_model::FieldPath data;
  ASSERT_TRUE(qar_ui_model::FieldPath::parse("msg", data, error));
  EXPECT_NE(qar_ui_model::get_path(popped.initial_data, data), nullptr) << "the topic's data kept";

  // The bar's own event is a chrome event.
  EXPECT_EQ(qar_rviz_streaming::classify_topics_event("tp_back"), TopicsEventTarget::Chrome);
}

TEST(ArTopicsPage, TwelveOdometryTabsRenderBelowTheBudget)
{
  const auto odometry = generate("/odom", "nav_msgs/msg/Odometry", odometry_type());
  ASSERT_TRUE(odometry.ok) << odometry.error;
  std::vector<TopicsPageContent> contents;
  for (int i = 1; i <= 12; ++i) {
    contents.push_back(TopicsPageContent{"c" + std::to_string(i), &odometry.model});
  }
  const UiModel model = make_topics_page_model(contents, true);
  qar_ui_model::HtmlRenderOptions options;
  options.chrome = qar_ui_model::PageChrome::Overlay;
  std::string html;
  std::vector<qar_ui_model::UiProblem> problems;
  ASSERT_TRUE(qar_ui_model::render_html_page(model, options, html, problems)) << describe(problems);
  std::cout << "ar_topics_page: 12 odometry tabs and the TF tree render to " << html.size()
            << " bytes\n";
  EXPECT_LT(html.size(), 600u * 1024u);
  // One odometry tab alone, for the comparison of the cost of a tab.
  const UiModel one = make_topics_page_model({contents[0]}, false);
  std::string one_html;
  ASSERT_TRUE(qar_ui_model::render_html_page(one, options, one_html, problems));
  std::cout << "ar_topics_page: one odometry tab renders to " << one_html.size() << " bytes\n";
  EXPECT_LT(one_html.size(), html.size());
}

// --- The height of the page ------------------------------------------------------------------

namespace
{

/// A copy of @p w without the children whose visible binding is in @p hidden.
Widget pruned(Widget w, const std::set<std::string> & hidden)
{
  std::vector<Widget> kept;
  for (Widget & child : w.children) {
    if (child.visible_binding.empty() || hidden.count(child.visible_binding) == 0) {
      kept.push_back(pruned(std::move(child), hidden));
    }
  }
  w.children = std::move(kept);
  return w;
}

/// The height of a page of the given children under the Overlay chrome: the padding above and
/// below and the gap of the page between the children.
double stack_height(const std::vector<double> & heights, const ArTheme & theme)
{
  double total = 2.0 * theme.padding_px;
  std::size_t counted = 0;
  for (const double h : heights) {
    if (h > 0.0) {
      total += h;
      ++counted;
    }
  }
  if (counted > 1) {
    total += static_cast<double>(counted - 1) * theme.gap_px;
  }
  return total;
}

double height(const Widget & w)
{
  return qar_ui_model::measure_widget_height(w, ArTheme::dark());
}

}  // namespace

TEST(ArTopicsPageLayout, TheChromeIsAsHighAsTheDesignBudgetAndTheRailPagesTheTfTree)
{
  const Tools tools;
  const UiModel model = make_topics_page_model(tools.contents(), true);
  const ArTheme theme = ArTheme::dark();
  const Widget root = pruned(model.root, {"empty.show"});
  const Widget * strip = find_widget(root, "tp_strip");
  const Widget * action = find_widget(root, "tp_action");
  ASSERT_NE(strip, nullptr);
  ASSERT_NE(action, nullptr);
  const double chrome = stack_height({height(*strip), height(*action)}, theme);
  std::cout << "ar_topics_page layout: strip " << height(*strip) << ", action row "
            << height(*action) << ", chrome with the padding " << chrome << " design px\n";
  EXPECT_LE(chrome, 208.0) << "the design pins the chrome at 208 design px";

  // The content area of a panel is its height less the page: the padding, the strip, the action
  // row and the gaps between them and the content. The square panel is 840 design px high, the
  // tall one 940.
  const double with_content = stack_height({height(*strip), height(*action), 1.0}, theme) - 1.0;
  const double square_area = 840.0 - with_content;
  const double tall_area = 940.0 - with_content;
  std::cout << "ar_topics_page layout: content area " << square_area << " (square panel) and "
            << tall_area << " (tall panel) design px\n";
  EXPECT_GT(tall_area, 700.0);

  // The TF tree in its tallest states, set in the page: the readout is a heading and two labelled
  // rows per transform, so the square and the tall panel page it with the rail, in two steps.
  const Widget * tf_page = find_widget(root, "tf__page");
  ASSERT_NE(tf_page, nullptr);
  const std::set<std::string> one_hidden = {
    "tf.empty_show", "tf.two", "tf.ro.note_show", "tf.ro.l1_show", "tf.ro.parent_msg_show",
    "tf.ro.root_msg_show", "tf.ro.rel_show", "tf.ro.rel_pose_show", "tf.ro.rel_msg_show",
    "tf.ro.dist_show"};
  const std::set<std::string> two_hidden = {
    "tf.empty_show", "tf.one", "tf.ro.note_show", "tf.ro.parent_show", "tf.ro.parent_pose_show",
    "tf.ro.parent_msg_show", "tf.ro.l1_show", "tf.ro.root_show", "tf.ro.root_pose_show",
    "tf.ro.root_msg_show", "tf.ro.rel_msg_show"};
  const double tf_one = height(pruned(*tf_page, one_hidden));
  const double tf_two = height(pruned(*tf_page, two_hidden));
  std::cout << "ar_topics_page layout: the TF tree " << tf_one << " (one frame) and " << tf_two
            << " (two frames) design px; page " << with_content + tf_one << " and "
            << with_content + tf_two << " design px high\n";
  EXPECT_LE(tf_one, 2.0 * tall_area);
  EXPECT_LE(tf_two, 2.0 * tall_area);

  // The page of each topic with every state of it shown at once, the sum of what it can show.
  const Widget & host = *find_widget(root, "tp_content");
  for (const Widget & page : host.children) {
    std::cout << "ar_topics_page layout: " << page.id << " " << height(page)
              << " design px with every state shown\n";
    EXPECT_GT(height(page), 0.0) << page.id;
  }
}

// --- The frames page ---------------------------------------------------------------------------

namespace
{

/// Every non-empty binding of a widget tree, the three of a frame included.
void collect_bindings_of_frames_page(const Widget & widget, std::vector<std::string> & bindings)
{
  for (const std::string * binding : {&widget.binding, &widget.label_binding,
      &widget.visible_binding, &widget.detail_binding, &widget.active_binding,
      &widget.indent_binding, &widget.enabled_binding, &widget.src_binding,
      &widget.ready_binding, &widget.loading_binding})
  {
    if (!binding->empty()) {
      bindings.push_back(*binding);
    }
  }
  for (const Widget & child : widget.children) {
    collect_bindings_of_frames_page(child, bindings);
  }
}

std::string render_frames_page(const UiModel & model)
{
  qar_ui_model::HtmlRenderOptions options;
  options.chrome = qar_ui_model::PageChrome::Overlay;
  std::string html;
  std::vector<qar_ui_model::UiProblem> problems;
  EXPECT_TRUE(qar_ui_model::render_html_page(model, options, html, problems)) << describe(problems);
  return html;
}

}  // namespace

TEST(ArTopicsFramesPage, ItValidatesAndRendersWithTwelveFramesAndTheTfSection)
{
  const UiModel model = qar_rviz_streaming::make_topics_frames_page_model();
  const auto problems = qar_ui_model::validate(model);
  EXPECT_FALSE(has_errors(problems)) << describe(problems);
  const std::string html = render_frames_page(model);
  std::size_t frames = 0;
  for (std::size_t at = html.find("<iframe"); at != std::string::npos;
    at = html.find("<iframe", at + 1))
  {
    ++frames;
  }
  EXPECT_EQ(frames, qar_rviz_streaming::ar_topics::kFrameSlots);
  EXPECT_NE(html.find("frame-src 'self'"), std::string::npos) << "the page allows its own frames";
  EXPECT_NE(html.find("data-qar-id=\"tp_strip\""), std::string::npos);
  EXPECT_NE(html.find("data-qar-id=\"tp_frame_11\""), std::string::npos);
  EXPECT_NE(html.find("data-qar-id=\"tf_section\""), std::string::npos);
  std::cout << "ar_topics_frames_page: " << html.size() << " bytes for any number of topics\n";
  // The composed page of twelve odometry tabs and the TF tree is 216 KB; the frames page is the
  // runtime, the theme, the chrome, twelve empty frames and the TF section.
  EXPECT_LT(html.size(), 150u * 1024u);
}

TEST(ArTopicsFramesPage, TheChromeComesFirstThenTheFramesThenTheTfSection)
{
  const UiModel model = qar_rviz_streaming::make_topics_frames_page_model();
  EXPECT_EQ(model.root.id, "qar_topics");
  EXPECT_EQ(model.root.type, WidgetType::Panel);
  ASSERT_EQ(model.root.children.size(), 4u);
  EXPECT_EQ(model.root.children[0].id, "tp_strip");
  EXPECT_EQ(model.root.children[1].id, "tp_action");
  EXPECT_EQ(model.root.children[2].id, "tp_empty");
  const Widget & frames = model.root.children[3];
  EXPECT_EQ(frames.id, "tp_frames");
  EXPECT_TRUE(frames.scroll_host) << "a frame needs a parent of a definite height";
  const std::size_t slots = qar_rviz_streaming::ar_topics::kFrameSlots;
  ASSERT_EQ(frames.children.size(), slots + 1);
  for (std::size_t slot = 0; slot < slots; ++slot) {
    const Widget & frame = frames.children[slot];
    const std::string n = std::to_string(slot);
    EXPECT_EQ(frame.type, WidgetType::Frame) << slot;
    EXPECT_EQ(frame.id, "tp_frame_" + n);
    EXPECT_EQ(frame.src_binding, "frames.f" + n + ".src");
    EXPECT_EQ(frame.ready_binding, "frames.f" + n + ".ready");
    EXPECT_EQ(frame.loading_binding, "frames.f" + n + ".loading");
    EXPECT_EQ(frame.visible_binding, "tabs.slot");
    EXPECT_EQ(frame.visible_equals, UiValue(n));
  }
  const Widget & tf = frames.children[slots];
  EXPECT_EQ(tf.id, "tp_tf");
  EXPECT_FALSE(tf.scroll_host) << "the page has one scroll host";
  EXPECT_EQ(tf.visible_binding, "tabs.slot");
  EXPECT_EQ(tf.visible_equals, UiValue("tf"));
  EXPECT_NE(find_widget(tf, "tf_section"), nullptr);
  EXPECT_EQ(find_widget(model.root, "tf__page"), nullptr) << "the TF part is no composed page";
}

TEST(ArTopicsFramesPage, TheStripAndTheActionRowAreTheOnesOfTheComposedPage)
{
  const UiModel frames = qar_rviz_streaming::make_topics_frames_page_model();
  const UiModel composed = make_topics_page_model({}, true);
  for (std::size_t i = 0; i < 3; ++i) {
    EXPECT_EQ(
      qar_ui_model::to_value(frames.root.children[i]),
      qar_ui_model::to_value(composed.root.children[i])) << frames.root.children[i].id;
  }
}

TEST(ArTopicsFramesPage, TheModelIsTheSameWhateverTheTopicsAreAndNoToolWidgetIsInIt)
{
  const UiModel first = qar_rviz_streaming::make_topics_frames_page_model();
  // Twelve tabs come and go in a panel's state; the page is made from nothing, so it stays.
  qar_rviz_streaming::ArTopicsPanelState state;
  state.set_frames_enabled(true);
  std::string why;
  for (int i = 1; i <= 12; ++i) {
    qar_rviz_streaming::TopicsTab tab;
    tab.content_id = "c" + std::to_string(i);
    tab.name = "/t/" + tab.content_id;
    ASSERT_TRUE(state.add(tab, why)) << why;
  }
  state.update();
  const std::string with_twelve =
    render_frames_page(qar_rviz_streaming::make_topics_frames_page_model());
  for (int i = 1; i <= 12; ++i) {
    state.remove("c" + std::to_string(i));
  }
  state.update();
  const std::string with_none =
    render_frames_page(qar_rviz_streaming::make_topics_frames_page_model());
  EXPECT_EQ(with_twelve, with_none);
  EXPECT_EQ(with_none, render_frames_page(first));
  EXPECT_EQ(qar_ui_model::to_value(first), qar_ui_model::to_value(
      qar_rviz_streaming::make_topics_frames_page_model()));

  std::vector<std::string> ids;
  collect_ids(first.root, ids);
  for (const std::string & id : ids) {
    EXPECT_NE(id.compare(0, 1, "c") == 0 && id.size() > 2 && id[1] >= '0' && id[1] <= '9', true)
      << "a widget of a topic's page is in the page: " << id;
  }
  const std::set<std::string> distinct(ids.begin(), ids.end());
  EXPECT_EQ(distinct.size(), ids.size()) << "every id of the page is its own";
}

TEST(ArTopicsFramesPage, EveryBindingOfThePageNamesAValueOfItsInitialData)
{
  const UiModel model = qar_rviz_streaming::make_topics_frames_page_model();
  std::vector<std::string> bindings;
  collect_bindings_of_frames_page(model.root, bindings);
  EXPECT_GT(bindings.size(), 100u);
  for (const std::string & binding : bindings) {
    qar_ui_model::FieldPath path;
    std::string error;
    ASSERT_TRUE(qar_ui_model::FieldPath::parse(binding, path, error)) << binding << ": " << error;
    EXPECT_NE(qar_ui_model::get_path(model.initial_data, path), nullptr)
      << "no initial value for " << binding;
  }
  // The frames start free and not ready, and the TF section starts empty.
  qar_ui_model::FieldPath slot;
  std::string error;
  ASSERT_TRUE(qar_ui_model::FieldPath::parse("tabs.slot", slot, error));
  ASSERT_NE(qar_ui_model::get_path(model.initial_data, slot), nullptr);
  EXPECT_EQ(*qar_ui_model::get_path(model.initial_data, slot), UiValue(""));
  qar_ui_model::FieldPath src;
  ASSERT_TRUE(qar_ui_model::FieldPath::parse("frames.f11.src", src, error));
  ASSERT_NE(qar_ui_model::get_path(model.initial_data, src), nullptr);
  EXPECT_EQ(*qar_ui_model::get_path(model.initial_data, src), UiValue(""));
}

TEST(ArTopicsFramesPage, ATfEventStillGoesToTheTfSectionAndAFrameMakesNoEventOfItsOwn)
{
  EXPECT_EQ(qar_rviz_streaming::classify_topics_event("tp_tab_1"), TopicsEventTarget::Chrome);
  EXPECT_EQ(qar_rviz_streaming::classify_topics_event("tf_mode"), TopicsEventTarget::Tf);
  // The id of a frame belongs to the chrome part: the router refuses it as an unknown control.
  EXPECT_EQ(qar_rviz_streaming::classify_topics_event("tp_frame_3"), TopicsEventTarget::Chrome);
  const auto routing = qar_rviz_streaming::route_topics_panel_event(event("tp_frame_3"));
  EXPECT_FALSE(routing.ok);
  EXPECT_EQ(routing.error, "unknown control 'tp_frame_3'");
}
