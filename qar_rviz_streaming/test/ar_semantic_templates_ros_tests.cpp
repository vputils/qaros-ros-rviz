// Copyright 2026 QuaternAR
// SPDX-License-Identifier: MIT
//
// The semantic templates against the REAL IDL.
//
// `ar_semantic_templates_tests.cpp` checks the layouts against hand-written
// descriptions, which proves the rules but not the assumptions: a template that
// probes `pose.pose.position` is only right if `nav_msgs/msg/Odometry` really
// nests a `PoseWithCovariance`. This file closes that gap by asking
// `qar_ros_ui::introspect_message` for the distro's own description — read out
// of the interface package's introspection typesupport, the same way the panel
// does at run time — and generating against that.
//
// A type the distro does not ship (nav2 is not in every install) is SKIPPED,
// not failed: the catalog deliberately claims types this repo cannot see.

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <iostream>
#include <string>
#include <utility>
#include <vector>

#include "qar_ui_model/html_renderer.hpp"

#include "qar_ros_ui/introspection.hpp"

#include "qar_rviz_streaming/ar_semantic_templates.hpp"
#include "qar_rviz_streaming/ar_tool_writability.hpp"

using qar_rviz_streaming::PanelGenerationRequest;
using qar_rviz_streaming::PanelGenerationResult;
using qar_rviz_streaming::PanelTemplateRegistry;
using qar_rviz_streaming::register_semantic_templates;
using qar_rviz_streaming::RosEntityKind;
using qar_rviz_streaming::RosEntityRef;
using qar_rviz_streaming::semantic_template_catalog;
using qar_ui_model::Widget;
using qar_ui_model::WidgetType;

namespace ar_actions = qar_rviz_streaming::ar_actions;
namespace ar_doc = qar_rviz_streaming::ar_doc;

namespace
{

PanelTemplateRegistry semantic_registry()
{
  PanelTemplateRegistry registry;
  register_semantic_templates(registry);
  return registry;
}

/// Fill a request from the distro. False when the type is not installed.
bool introspect(const std::string & type_name, bool writable, PanelGenerationRequest & out)
{
  out = PanelGenerationRequest{};
  out.writable = writable;
  if (type_name.find("/srv/") != std::string::npos) {
    out.entity = RosEntityRef{RosEntityKind::Service, "/probe", type_name};
    return qar_ros_ui::introspect_service(type_name, out.service).ok();
  }
  if (type_name.find("/action/") != std::string::npos) {
    out.entity = RosEntityRef{RosEntityKind::Action, "/probe", type_name};
    return qar_ros_ui::introspect_action(type_name, out.action).ok();
  }
  out.entity = RosEntityRef{RosEntityKind::Topic, "/probe", type_name};
  return qar_ros_ui::introspect_message(type_name, out.message).ok();
}

std::vector<const Widget *> flatten(const Widget & root)
{
  std::vector<const Widget *> out;
  qar_ui_model::walk_widgets(
    root, [&](const Widget & widget, const Widget *, std::size_t) {
      out.push_back(&widget);
      return qar_ui_model::WalkControl::Continue;
    });
  return out;
}

bool binds_anything_under(const Widget & root, const std::string & prefix)
{
  for (const Widget * widget : flatten(root)) {
    if (widget->binding == prefix || widget->binding.rfind(prefix + ".", 0) == 0 ||
      widget->binding.rfind(prefix + "[", 0) == 0)
    {
      return true;
    }
  }
  return false;
}

const Widget * find_bound(const Widget & root, const std::string & binding)
{
  for (const Widget * widget : flatten(root)) {
    if (widget->binding == binding) {
      return widget;
    }
  }
  return nullptr;
}

/// Only the five `ros.*` action ids plus the host-only `ar.open_video`, each
/// applying to this entity kind, and nothing editable outside `draft` /
/// `request` / `goal`.
void expect_contract(const PanelGenerationResult & result, const PanelGenerationRequest & request)
{
  ASSERT_TRUE(result.ok) << result.error;
  for (const Widget * widget : flatten(result.model.root)) {
    if (!widget->action.empty()) {
      const bool known = widget->action == ar_actions::kSetField ||
        widget->action == ar_actions::kPublish || widget->action == ar_actions::kCall ||
        widget->action == ar_actions::kSendGoal || widget->action == ar_actions::kCancelGoal ||
        widget->action == ar_actions::kOpenVideo || widget->action == ar_actions::kJog;
      EXPECT_TRUE(known) << widget->id << " invented '" << widget->action << "'";
      if (widget->action == ar_actions::kJog) {
        // A jog button carries its own direction word and edits nothing.
        EXPECT_EQ(widget->type, WidgetType::Button) << widget->id;
        EXPECT_FALSE(widget->editable) << widget->id;
        EXPECT_TRUE(widget->payload.is_string() &&
          qar_rviz_streaming::is_jog_direction(widget->payload.as_string())) << widget->id;
      }
    }
    if (widget->editable) {
      ASSERT_FALSE(widget->binding.empty()) << widget->id;
      const std::string section = widget->binding.substr(0, widget->binding.find('.'));
      EXPECT_TRUE(
        qar_rviz_streaming::is_writable_document_section(section) ||
        qar_rviz_streaming::is_page_option_binding(widget->binding))
        << widget->id << " edits the read-only section '" << section << "'";
    }
  }
  (void)request;
}

/// Types that are in the distro but have no field a semantic layout can use, so
/// the generic form is the RIGHT answer for them.
bool expected_to_fall_back(const std::string & type_name)
{
  return type_name == "std_srvs/srv/Empty";
}

}  // namespace

TEST(ArSemanticRosTest, EveryClaimedTypeInThisDistroGeneratesAValidPanel)
{
  const PanelTemplateRegistry registry = semantic_registry();
  std::size_t checked = 0;
  std::size_t skipped = 0;
  for (const auto & info : semantic_template_catalog()) {
    for (const std::string & type : info.types) {
      PanelGenerationRequest request;
      if (!introspect(type, false, request)) {
        ++skipped;
        continue;
      }
      ++checked;
      const PanelGenerationResult result = registry.generate(request);
      ASSERT_NO_FATAL_FAILURE(expect_contract(result, request)) << type;
      EXPECT_EQ(result.template_name, info.name) << type << " lost its own template";
      for (const auto & problem : result.problems) {
        EXPECT_NE(problem.severity, qar_ui_model::ProblemSeverity::Error)
          << type << ": " << problem.widget_id << " " << problem.message;
      }
    }
  }
  // If this drops to nothing the distro moved and the whole file is vacuous.
  EXPECT_GE(checked, 30u) << "only " << checked << " claimed types were introspectable";
  std::cout << "[ INFO     ] introspected " << checked << " claimed types, skipped " << skipped
            << " not installed in this distro\n";
}

TEST(ArSemanticRosTest, EveryClaimedTopicTypeAlsoGeneratesAValidCommandForm)
{
  const PanelTemplateRegistry registry = semantic_registry();
  for (const auto & info : semantic_template_catalog()) {
    for (const std::string & type : info.types) {
      if (type.find("/msg/") == std::string::npos) {
        continue;
      }
      PanelGenerationRequest request;
      if (!introspect(type, true, request)) {
        continue;
      }
      const PanelGenerationResult result = registry.generate(request);
      ASSERT_NO_FATAL_FAILURE(expect_contract(result, request)) << type;
    }
  }
}

TEST(ArSemanticRosTest, TheProbesMatchTheRealIdlAndDoNotSilentlyFallBack)
{
  const PanelTemplateRegistry registry = semantic_registry();
  for (const auto & info : semantic_template_catalog()) {
    for (const std::string & type : info.types) {
      if (expected_to_fall_back(type)) {
        continue;
      }
      PanelGenerationRequest request;
      if (!introspect(type, false, request)) {
        continue;
      }
      const PanelGenerationResult result = registry.generate(request);
      ASSERT_TRUE(result.ok) << type << ": " << result.error;
      const qar_ui_model::UiValue * fallback = result.model.metadata.find("fallback");
      const bool fell_back = fallback != nullptr && fallback->as_bool(false);
      EXPECT_FALSE(fell_back)
        << type << " produced the generic form: the template's field names have drifted "
        << "from this distro's IDL";
    }
  }
}

TEST(ArSemanticRosTest, TheRealBatteryStateGetsItsGaugeAndItsDecodedEnums)
{
  PanelGenerationRequest request;
  if (!introspect("sensor_msgs/msg/BatteryState", false, request)) {
    GTEST_SKIP() << "sensor_msgs is not installed";
  }
  const PanelGenerationResult result = semantic_registry().generate(request);
  ASSERT_TRUE(result.ok) << result.error;
  const Widget * gauge = find_bound(result.model.root, "msg.percentage");
  ASSERT_NE(gauge, nullptr) << "sensor_msgs/BatteryState no longer has `percentage`";
  EXPECT_EQ(gauge->type, WidgetType::Gauge);
  const Widget * status = find_bound(result.model.root, "msg.power_supply_status");
  ASSERT_NE(status, nullptr);
  EXPECT_EQ(status->type, WidgetType::StatusLight);
  EXPECT_FALSE(status->rules.empty());
  const Widget * cells = find_bound(result.model.root, "msg.cell_voltage");
  ASSERT_NE(cells, nullptr);
  EXPECT_EQ(cells->type, WidgetType::Table);
}

TEST(ArSemanticRosTest, TheRealOdometryNestsPoseAndTwistWhereTheTemplateLooks)
{
  PanelGenerationRequest request;
  if (!introspect("nav_msgs/msg/Odometry", false, request)) {
    GTEST_SKIP() << "nav_msgs is not installed";
  }
  const PanelGenerationResult result = semantic_registry().generate(request);
  ASSERT_TRUE(result.ok) << result.error;
  EXPECT_NE(find_bound(result.model.root, "msg.pose.pose.position"), nullptr);
  EXPECT_NE(find_bound(result.model.root, "msg.pose.pose.orientation"), nullptr);
  EXPECT_NE(find_bound(result.model.root, "msg.twist.twist.linear"), nullptr);
  EXPECT_NE(find_bound(result.model.root, "msg.twist.twist.angular"), nullptr);
}

TEST(ArSemanticRosTest, TheRealCmdVelFormStagesIntoDraftAndCanStopInOnePress)
{
  PanelGenerationRequest request;
  if (!introspect("geometry_msgs/msg/Twist", true, request)) {
    GTEST_SKIP() << "geometry_msgs is not installed";
  }
  const PanelGenerationResult result = semantic_registry().generate(request);
  ASSERT_TRUE(result.ok) << result.error;
  const Widget * forward = find_bound(result.model.root, "draft.linear.x");
  ASSERT_NE(forward, nullptr);
  EXPECT_EQ(forward->type, WidgetType::Slider);
  EXPECT_EQ(forward->action, ar_actions::kSetField);

  const Widget * stop = result.model.find(
    qar_rviz_streaming::make_panel_id(RosEntityKind::Topic, "/probe") + ".stop");
  ASSERT_NE(stop, nullptr);
  EXPECT_EQ(stop->action, ar_actions::kPublish);
  EXPECT_FALSE(stop->confirm);
  // The preset is a complete, schema-valid Twist, so the router accepts it as
  // the message rather than refusing it field by field.
  const auto * draft = result.document_schema->find_field("draft");
  ASSERT_NE(draft, nullptr);
  ASSERT_TRUE(draft->message);
  const auto problems = qar_ui_model::validate_value(*draft->message, stop->payload);
  EXPECT_TRUE(problems.empty())
    << (problems.empty() ? "" : problems.front().path + ": " + problems.front().message);
}

TEST(ArSemanticRosTest, TheRealTfMessageColumnsResolveInsideTransformStamped)
{
  PanelGenerationRequest request;
  if (!introspect("tf2_msgs/msg/TFMessage", false, request)) {
    GTEST_SKIP() << "tf2_msgs is not installed";
  }
  const PanelGenerationResult result = semantic_registry().generate(request);
  ASSERT_TRUE(result.ok) << result.error;
  const Widget * table = find_bound(result.model.root, "msg.transforms");
  ASSERT_NE(table, nullptr);
  EXPECT_EQ(table->type, WidgetType::Table);
  // A column that did not resolve is dropped at build time, so five surviving
  // columns means all five paths exist in the real TransformStamped.
  EXPECT_EQ(table->columns.size(), 5u);
}

TEST(ArSemanticRosTest, NoRealSensorPanelBindsItsBulkPayload)
{
  const PanelTemplateRegistry registry = semantic_registry();
  const std::vector<std::pair<std::string, std::string>> cases = {
    {"sensor_msgs/msg/Image", "msg.data"},
    {"sensor_msgs/msg/CompressedImage", "msg.data"},
    {"sensor_msgs/msg/PointCloud2", "msg.data"},
    {"sensor_msgs/msg/LaserScan", "msg.ranges"},
    {"nav_msgs/msg/OccupancyGrid", "msg.data"},
    {"sensor_msgs/msg/Imu", "msg.orientation_covariance"},
    {"sensor_msgs/msg/NavSatFix", "msg.position_covariance"},
  };
  for (const auto & test_case : cases) {
    PanelGenerationRequest request;
    if (!introspect(test_case.first, false, request)) {
      continue;
    }
    const PanelGenerationResult result = registry.generate(request);
    ASSERT_TRUE(result.ok) << test_case.first << ": " << result.error;
    EXPECT_FALSE(binds_anything_under(result.model.root, test_case.second))
      << test_case.first << " must never stream " << test_case.second;
  }
}

// NOTE on what is NOT tested here: a live in-process RosImageFrameSource. This
// executable is deliberately Qt-free (rclcpp + qar_ui_model + qar_ros_ui only,
// per its CMakeLists.txt comment), and RosImageFrameSource needs
// qar_qt_streaming (QImage decode, LatestVideoFrame) — pulling that in here
// would mean linking Qt5::Gui, staging its DLLs next to this exe (as
// qar_qt_streaming_tests does) and combining that with this suite's existing
// "prepend the ROS distro's bin to PATH" dance. Its subscription/worker-thread
// path is exercised in its own executable
// (ros_image_frame_source_timing_tests.cpp), the two ingredients
// (video_frame.hpp's decoders, LatestVideoFrame's mailbox) by
// qar_qt_streaming_tests, and choose_image_transport by the stdlib suite
// (image_topic_transport_tests.cpp).
TEST(ArSemanticRosTest, TheRealImageAndCompressedImageTemplatesOfferAnOpenVideoButton)
{
  const PanelTemplateRegistry registry = semantic_registry();
  for (const char * type_name :
    {"sensor_msgs/msg/Image", "sensor_msgs/msg/CompressedImage"})
  {
    PanelGenerationRequest request;
    if (!introspect(type_name, false, request)) {
      continue;  // sensor_msgs not installed; nothing to check against
    }
    const PanelGenerationResult result = registry.generate(request);
    ASSERT_TRUE(result.ok) << type_name << ": " << result.error;
    const Widget * button = nullptr;
    for (const Widget * widget : flatten(result.model.root)) {
      if (widget->action == ar_actions::kOpenVideo) {
        button = widget;
        break;
      }
    }
    ASSERT_NE(button, nullptr) << type_name << ": no 'Open video in AR' button against the "
      "real distro IDL";
    EXPECT_TRUE(button->binding.empty()) << type_name;
  }
}

TEST(ArSemanticRosTest, TheRealTriggerAndSetBoolReadAsOneSwitchAndOneOutcome)
{
  const PanelTemplateRegistry registry = semantic_registry();
  PanelGenerationRequest trigger;
  if (!introspect("std_srvs/srv/Trigger", false, trigger)) {
    GTEST_SKIP() << "std_srvs is not installed";
  }
  const PanelGenerationResult trigger_result = registry.generate(trigger);
  ASSERT_TRUE(trigger_result.ok) << trigger_result.error;
  const Widget * success = find_bound(trigger_result.model.root, "response.success");
  ASSERT_NE(success, nullptr);
  EXPECT_EQ(success->type, WidgetType::StatusLight);

  PanelGenerationRequest set_bool;
  ASSERT_TRUE(introspect("std_srvs/srv/SetBool", false, set_bool));
  const PanelGenerationResult set_bool_result = registry.generate(set_bool);
  ASSERT_TRUE(set_bool_result.ok) << set_bool_result.error;
  const Widget * data = find_bound(set_bool_result.model.root, "request.data");
  ASSERT_NE(data, nullptr);
  EXPECT_EQ(data->type, WidgetType::Toggle);
  EXPECT_TRUE(data->editable);
}

TEST(ArSemanticRosTest, AnUnclaimedRealTypeStillGetsTheGenericForm)
{
  PanelGenerationRequest request;
  if (!introspect("visualization_msgs/msg/Marker", false, request)) {
    GTEST_SKIP() << "visualization_msgs is not installed";
  }
  const PanelGenerationResult result = semantic_registry().generate(request);
  ASSERT_TRUE(result.ok) << result.error;
  EXPECT_EQ(result.template_name, "generic-form");
}

TEST(ArSemanticRosTest, EveryGeneratedPanelActuallyRendersAsAnArPage)
{
  // generate() proves the model validates; this proves the AR renderer accepts
  // it and produces a page. A layout that passes validation but trips a
  // renderer rule would otherwise only show up in a headset.
  const PanelTemplateRegistry registry = semantic_registry();
  for (const auto & info : semantic_template_catalog()) {
    for (const std::string & type : info.types) {
      for (const bool writable : {false, true}) {
        PanelGenerationRequest request;
        if (!introspect(type, writable, request)) {
          continue;
        }
        const PanelGenerationResult result = registry.generate(request);
        ASSERT_TRUE(result.ok) << type << ": " << result.error;
        std::string html;
        std::vector<qar_ui_model::UiProblem> problems;
        ASSERT_TRUE(
          qar_ui_model::render_html_page(result.model, {}, html, problems))
          << type << (writable ? " (writable)" : "")
          << (problems.empty() ? std::string() : ": " + problems.front().message);
        EXPECT_GT(html.size(), 1000u) << type;
        EXPECT_NE(html.find(result.model.root.id), std::string::npos) << type;
      }
    }
  }
}

// --- The keyboard-free rule against the real IDL ----------------------------------------------

namespace
{

const char * writable_key(RosEntityKind kind)
{
  switch (kind) {
    case RosEntityKind::Topic:
      return "draft";
    case RosEntityKind::Service:
      return "request";
    case RosEntityKind::Action:
      return "goal";
  }
  return "draft";
}

bool in_section(const Widget & widget, const std::string & key)
{
  return widget.binding == key || widget.binding.rfind(key + ".", 0) == 0;
}

/// I1 to I5 of the keyboard-free rule on the writable section of one generated page.
void expect_keyboard_free_page(
  const PanelGenerationResult & result, const PanelGenerationRequest & request,
  const std::string & type)
{
  const std::string key = writable_key(request.entity.kind);
  for (const Widget * widget : flatten(result.model.root)) {
    if (!widget->editable || !in_section(*widget, key)) {
      continue;
    }
    // I1: no text field.
    EXPECT_NE(widget->type, WidgetType::TextInput) << type << ": " << widget->id;
    switch (widget->type) {
      case WidgetType::Slider:
      case WidgetType::NumberInput:
      case WidgetType::Vector3:
        {
          // I2: no typed entry, a finite range and a step.
          EXPECT_FALSE(widget->typed_entry) << type << ": " << widget->id;
          ASSERT_TRUE(widget->min && widget->max && widget->step) << type << ": " << widget->id;
          EXPECT_TRUE(std::isfinite(*widget->min) && std::isfinite(*widget->max))
            << type << ": " << widget->id;
          EXPECT_LT(*widget->min, *widget->max) << type << ": " << widget->id;
          EXPECT_GT(*widget->step, 0.0) << type << ": " << widget->id;
          // I3: a slider has at most 4000 steps, a stepper at most 72.
          const double steps = (*widget->max - *widget->min) / *widget->step;
          EXPECT_LE(steps, widget->type == WidgetType::NumberInput ? 72.0 : 4000.0 + 1e-6)
            << type << ": " << widget->id;
          if (widget->type == WidgetType::Vector3) {
            EXPECT_TRUE(widget->slider_components) << type << ": " << widget->id;
          }
          break;
        }
      case WidgetType::Quaternion:
        EXPECT_TRUE(widget->slider_components) << type << ": " << widget->id;
        EXPECT_FALSE(widget->typed_entry) << type << ": " << widget->id;
        break;
      case WidgetType::ListPicker:
        EXPECT_EQ(widget->options_binding, "options.frames") << type << ": " << widget->id;
        break;
      case WidgetType::Toggle:
      case WidgetType::Choice:
      case WidgetType::Button:
        break;
      default:
        ADD_FAILURE() << type << ": " << widget->id << " is an editable "
                      << qar_ui_model::to_string(widget->type) << " in a writable section";
        break;
    }
  }
  const qar_ui_model::MessageDescription * message = request.primary();
  ASSERT_NE(message, nullptr) << type;
  qar_ui_model::walk_fields(
    *message,
    [&](const qar_ui_model::FieldPath & path, const qar_ui_model::FieldDescription & field,
    std::size_t) {
      const std::string binding = key + "." + path.to_string();
      if (field.is_array()) {
        // I5: no editable array.
        for (const Widget * widget : flatten(result.model.root)) {
          const bool under = widget->binding == binding ||
            widget->binding.rfind(binding + "[", 0) == 0 ||
            widget->binding.rfind(binding + ".", 0) == 0;
          EXPECT_FALSE(under && widget->editable) << type << ": " << widget->id;
        }
      } else if (qar_ui_model::is_string(field.kind)) {
        // I4: a string is a list picker or absent from the page.
        for (const Widget * widget : flatten(result.model.root)) {
          if (widget->binding == binding && widget->editable) {
            EXPECT_EQ(widget->type, WidgetType::ListPicker) << type << ": " << widget->id;
          }
        }
      }
      return field.is_array() ? qar_ui_model::WalkControl::SkipChildren
                              : qar_ui_model::WalkControl::Continue;
    });
}

/// The ranges a writable page offers for what moves a robot or places something: no velocity
/// above 5 m/s or 5 rad/s, no position beyond 20 m.
void expect_sane_ranges(
  const PanelGenerationResult & result, const PanelGenerationRequest & request,
  const qar_rviz_streaming::KeyboardFreeTypeRow & row)
{
  using qar_rviz_streaming::KeyboardFreeProfile;
  const std::string key = writable_key(request.entity.kind);
  const bool places = row.profile == KeyboardFreeProfile::Position ||
    row.profile == KeyboardFreeProfile::Pose || row.profile == KeyboardFreeProfile::Pose2D;
  for (const Widget * widget : flatten(result.model.root)) {
    if (!widget->editable || !in_section(*widget, key) || !widget->min || !widget->max ||
      widget->type == WidgetType::Quaternion)
    {
      continue;
    }
    const double limit = std::max(std::fabs(*widget->min), std::fabs(*widget->max));
    const bool velocity = widget->unit == "m/s" || widget->unit == "rad/s" ||
      row.profile == KeyboardFreeProfile::Velocity;
    const bool position = widget->unit == "m" ||
      (places && widget->unit != "rad" && widget->unit != "deg");
    if (velocity) {
      EXPECT_LE(limit, 5.0) << row.type_name << ": " << widget->id << " is a velocity";
    }
    if (position) {
      EXPECT_LE(limit, 20.0) << row.type_name << ": " << widget->id << " is a position";
    }
  }
}

/// What the profile of a row promises: the controls the person finds on the page.
void expect_profile_page(
  const PanelGenerationResult & result, const PanelGenerationRequest & request,
  const qar_rviz_streaming::KeyboardFreeTypeRow & row)
{
  using qar_rviz_streaming::KeyboardFreeProfile;
  const std::string key = writable_key(request.entity.kind);
  const std::string type = row.type_name;
  std::vector<const Widget *> editable;
  std::vector<const Widget *> first_controls;
  for (const Widget * widget : flatten(result.model.root)) {
    if (widget->editable && in_section(*widget, key)) {
      editable.push_back(widget);
    }
    if ((widget->editable && in_section(*widget, key)) ||
      (widget->type == WidgetType::Button && widget->action == ar_actions::kPublish))
    {
      first_controls.push_back(widget);
    }
  }
  const auto count_of = [&](WidgetType wanted) {
      std::size_t count = 0;
      for (const Widget * widget : editable) {
        count += widget->type == wanted ? 1 : 0;
      }
      return count;
    };
  const auto ends_with = [](const std::string & text, const std::string & tail) {
      return text.size() >= tail.size() &&
             text.compare(text.size() - tail.size(), tail.size(), tail) == 0;
    };
  switch (row.profile) {
    case KeyboardFreeProfile::Velocity:
      {
        // STOP is the first control of the page, and the sliders stay within a ground robot's
        // limits.
        ASSERT_FALSE(first_controls.empty()) << type;
        EXPECT_EQ(first_controls.front()->type, WidgetType::Button) << type;
        // The Drive pad of a Twist page has its own STOP in the middle of the pad; the Command
        // section keeps the one above the sliders.
        EXPECT_TRUE(ends_with(first_controls.front()->id, ".stop") ||
          ends_with(first_controls.front()->id, ".jog-stop")) << type << ": "
          << first_controls.front()->id;
        std::size_t stops = 0;
        for (const Widget * widget : first_controls) {
          stops += ends_with(widget->id, ".stop") ? 1u : 0u;
        }
        EXPECT_EQ(stops, 1u) << type << ": the Command section has its own STOP";
        EXPECT_GE(count_of(WidgetType::Slider) + count_of(WidgetType::Vector3), 1u) << type;
        break;
      }
    case KeyboardFreeProfile::Color:
      {
        ASSERT_GE(count_of(WidgetType::Slider), 4u) << type;
        for (const Widget * widget : editable) {
          if (widget->type == WidgetType::Slider) {
            EXPECT_DOUBLE_EQ(*widget->min, 0.0) << type << ": " << widget->id;
            EXPECT_DOUBLE_EQ(*widget->max, 1.0) << type << ": " << widget->id;
          }
        }
        break;
      }
    case KeyboardFreeProfile::JoyFeedback:
      {
        const Widget * kind = find_bound(result.model.root, key + ".type");
        ASSERT_NE(kind, nullptr) << type;
        EXPECT_EQ(kind->type, WidgetType::Choice) << type;
        EXPECT_EQ(kind->choices.size(), 3u) << type;
        const Widget * intensity = find_bound(result.model.root, key + ".intensity");
        ASSERT_NE(intensity, nullptr) << type;
        EXPECT_DOUBLE_EQ(*intensity->min, 0.0) << type;
        EXPECT_DOUBLE_EQ(*intensity->max, 1.0) << type;
        break;
      }
    case KeyboardFreeProfile::Switch:
      EXPECT_GE(count_of(WidgetType::Toggle), 1u) << type;
      break;
    case KeyboardFreeProfile::Number:
      EXPECT_EQ(count_of(WidgetType::Slider), 1u) << type;
      break;
    case KeyboardFreeProfile::Pose2D:
      EXPECT_EQ(count_of(WidgetType::Slider), 3u) << type;
      break;
    case KeyboardFreeProfile::Orientation:
      EXPECT_GE(count_of(WidgetType::Quaternion), 1u) << type;
      break;
    case KeyboardFreeProfile::Button:
      EXPECT_TRUE(editable.empty()) << type << ": a button page has nothing to set";
      break;
    default:
      break;
  }
  // A row that names a choice hint shows it as a choice.
  const std::string hint = row.choices;
  if (!hint.empty()) {
    const std::string field = hint.substr(0, hint.find('='));
    const Widget * choice = find_bound(result.model.root, key + "." + field);
    ASSERT_NE(choice, nullptr) << type;
    EXPECT_EQ(choice->type, WidgetType::Choice) << type;
  }
}

/// The packages of the rows that this distro may not ship.
bool is_optional_package(const std::string & type_name)
{
  for (const char * package : {"nav2_msgs/", "turtlesim/"}) {
    if (type_name.rfind(package, 0) == 0) {
      return true;
    }
  }
  return false;
}

}  // namespace

TEST(ArSemanticRosTest, EveryWritableRowOfTheRuleGeneratesAKeyboardFreePage)
{
  const PanelTemplateRegistry registry = semantic_registry();
  std::size_t rows = 0;
  std::size_t checked = 0;
  std::vector<std::string> skipped;
  for (const auto & row : qar_rviz_streaming::keyboard_free_type_table()) {
    if (!row.may_write) {
      continue;
    }
    ++rows;
    PanelGenerationRequest request;
    if (!introspect(row.type_name, true, request)) {
      skipped.push_back(row.type_name);
      continue;
    }
    // The rule confirms its own row against the real fields: the field check of the real message
    // (with the strings the row hides) passes, for a topic as well as for a service or an action.
    const qar_rviz_streaming::FieldCheck check =
      qar_rviz_streaming::check_keyboard_free_fields(*request.primary(), row.hidden_empty);
    if (row.profile == qar_rviz_streaming::KeyboardFreeProfile::Pose &&
      request.entity.kind == RosEntityKind::Topic && !check.ok)
    {
      // The covariance of a pose estimate is an array: the plugin fills it, so it is the one
      // blocker that a pose row may have.
      EXPECT_NE(check.blocker.find("covariance: a list needs a keyboard"), std::string::npos)
        << row.type_name << ": " << check.blocker;
    } else {
      EXPECT_TRUE(check.ok) << row.type_name << ": " << check.blocker;
    }
    const qar_rviz_streaming::WriteRule rule = qar_rviz_streaming::write_rule_for(
      request.entity.kind, row.type_name, request.primary());
    EXPECT_TRUE(rule.may_write) << row.type_name << ": " << rule.reason;
    EXPECT_EQ(rule.profile, row.profile) << row.type_name;
    const PanelGenerationResult result = registry.generate(request);
    ASSERT_TRUE(result.ok) << row.type_name << ": " << result.error;
    ASSERT_NO_FATAL_FAILURE(expect_keyboard_free_page(result, request, row.type_name));
    ASSERT_NO_FATAL_FAILURE(expect_sane_ranges(result, request, row));
    ASSERT_NO_FATAL_FAILURE(expect_profile_page(result, request, row));
    // A page that has a frame picker has the list in its document, and only then.
    // The one message that a page sends by itself is the zero velocity: its page, and no other
    // writable page, starts with the switch.
    const std::string row_type = row.type_name;
    const bool velocity = request.entity.kind == RosEntityKind::Topic &&
      (row_type == "geometry_msgs/msg/Twist" || row_type == "geometry_msgs/msg/TwistStamped");
    EXPECT_EQ(!result.auto_send_label.empty(), velocity) << row.type_name;
    // The jog pad stands on the same two pages, and the speed table is part of the result.
    EXPECT_EQ(!result.jog.empty(), velocity) << row.type_name;
    bool picker = false;
    for (const Widget * widget : flatten(result.model.root)) {
      picker = picker || widget->type == WidgetType::ListPicker ||
        widget->binding == "options.auto_send";
    }
    ASSERT_TRUE(result.document_schema) << row.type_name;
    EXPECT_EQ(result.document_schema->find_field(ar_doc::kOptions) != nullptr, picker)
      << row.type_name;
    ++checked;
  }
  std::string missing;
  for (const std::string & type : skipped) {
    missing += " " + type;
    EXPECT_TRUE(is_optional_package(type)) << type << " is not installed in this distro";
  }
  std::cout << "[ INFO     ] checked " << checked << " of " << rows
            << " writable types; not installed:" << missing << "\n";
  EXPECT_EQ(checked + skipped.size(), rows);
  // The core packages ship with every install: the check covers every row of them.
  EXPECT_GE(checked, rows - 6u) << "the check shrank: only the optional packages may be missing";
}

TEST(ArSemanticRosTest, TheNeverRowsStayDeniedWhateverTheirRealFieldsAre)
{
  // A never row decides before any description: the table says false, and no field check of the
  // real message changes it. (This proves the table, not the field check.)
  std::size_t rows = 0;
  std::size_t checked = 0;
  std::vector<std::string> skipped;
  for (const auto & row : qar_rviz_streaming::keyboard_free_type_table()) {
    if (row.may_write) {
      continue;
    }
    ++rows;
    PanelGenerationRequest request;
    if (!introspect(row.type_name, false, request)) {
      skipped.push_back(row.type_name);
      continue;
    }
    const qar_rviz_streaming::WriteRule rule = qar_rviz_streaming::write_rule_for(
      request.entity.kind, row.type_name, request.primary());
    EXPECT_FALSE(rule.may_write) << row.type_name;
    EXPECT_FALSE(rule.default_on) << row.type_name;
    EXPECT_FALSE(rule.reason.empty()) << row.type_name;
    ++checked;
  }
  std::cout << "[ INFO     ] checked " << checked << " of " << rows
            << " never-writable types; not installed: " << skipped.size() << "\n";
  EXPECT_EQ(checked + skipped.size(), rows);
  EXPECT_GE(checked, rows - 15u) << "the check shrank";
}

TEST(ArSemanticRosTest, ATopicTypeThatIsNotInTheTableFollowsTheFieldCheckOfItsRealMessage)
{
  // Installed topic types that no row names. Two pass the field check (numbers and a frame),
  // two do not (a fixed array, strings and arrays): the first pair is offered and starts off,
  // the second is refused with the first blocker.
  for (const char * type : {"builtin_interfaces/msg/Time", "std_msgs/msg/Header"}) {
    ASSERT_EQ(qar_rviz_streaming::find_keyboard_free_row(type), nullptr) << type;
    PanelGenerationRequest request;
    ASSERT_TRUE(introspect(type, true, request)) << type;
    const qar_rviz_streaming::WriteRule open =
      qar_rviz_streaming::write_rule_for(RosEntityKind::Topic, type);
    EXPECT_TRUE(open.may_write) << type;
    EXPECT_TRUE(open.needs_description) << type;
    EXPECT_FALSE(open.default_on) << type;
    const qar_rviz_streaming::WriteRule rule =
      qar_rviz_streaming::write_rule_for(RosEntityKind::Topic, type, request.primary());
    EXPECT_TRUE(rule.may_write) << type << ": " << rule.reason;
    EXPECT_FALSE(rule.needs_description) << type;
    EXPECT_FALSE(rule.default_on) << type << ": a custom type starts read-only";
    // Its generated page is keyboard-free as well.
    const PanelGenerationResult result = semantic_registry().generate(request);
    ASSERT_TRUE(result.ok) << type << ": " << result.error;
    ASSERT_NO_FATAL_FAILURE(expect_keyboard_free_page(result, request, type));
  }
  for (const char * type :
    {"unique_identifier_msgs/msg/UUID", "statistics_msgs/msg/MetricsMessage"})
  {
    ASSERT_EQ(qar_rviz_streaming::find_keyboard_free_row(type), nullptr) << type;
    PanelGenerationRequest request;
    ASSERT_TRUE(introspect(type, false, request)) << type;
    const qar_rviz_streaming::WriteRule rule =
      qar_rviz_streaming::write_rule_for(RosEntityKind::Topic, type, request.primary());
    EXPECT_FALSE(rule.may_write) << type;
    EXPECT_FALSE(rule.default_on) << type;
    EXPECT_EQ(rule.reason.rfind("not a keyboard-free command type: ", 0), 0u) << rule.reason;
  }
}
