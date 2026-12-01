// Copyright 2026 QuaternAR
// SPDX-License-Identifier: MIT
//
// Control event -> ROS action. This is the half of the ROS graph -> AR panel
// path that carries authority — a frame from a browser in a headset decides
// whether the robot moves — so every refusal is tested as carefully as every
// success. Pure C++17: no session, no ROS graph, no Qt.

#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <memory>
#include <string>

#include "qar_rviz_streaming/ar_control_router.hpp"
#include "qar_rviz_streaming/ar_panel_generator.hpp"
#include "qar_rviz_streaming/ar_semantic_templates.hpp"

using qar_rviz_streaming::ar_actions::kCall;
using qar_rviz_streaming::ar_actions::kCancelGoal;
using qar_rviz_streaming::ar_actions::kOpenVideo;
using qar_rviz_streaming::ar_actions::kPublish;
using qar_rviz_streaming::ar_actions::kSendGoal;
using qar_rviz_streaming::ar_actions::kSetField;
using qar_rviz_streaming::ArControlRouter;
using qar_rviz_streaming::ControlRouting;
using qar_rviz_streaming::PanelGenerationRequest;
using qar_rviz_streaming::PanelGenerationResult;
using qar_rviz_streaming::PanelTemplateRegistry;
using qar_rviz_streaming::RosActionKind;
using qar_rviz_streaming::RosEntityKind;
using qar_rviz_streaming::RosEntityRef;
using qar_ui_model::ControlBody;
using qar_ui_model::FieldDescription;
using qar_ui_model::FieldKind;
using qar_ui_model::MessageDescriptionBuilder;
using qar_ui_model::MessageDescriptionPtr;
using qar_ui_model::UiValue;

namespace
{

MessageDescriptionPtr
vector3_type()
{
  return MessageDescriptionBuilder("geometry_msgs/msg/Vector3")
         .field(FieldDescription::primitive("x", FieldKind::Float64))
         .field(FieldDescription::primitive("y", FieldKind::Float64))
         .field(FieldDescription::primitive("z", FieldKind::Float64))
         .build();
}

MessageDescriptionPtr
twist_type()
{
  return MessageDescriptionBuilder("geometry_msgs/msg/Twist")
         .field(FieldDescription::nested("linear", vector3_type()))
         .field(FieldDescription::nested("angular", vector3_type()))
         .build();
}

/// A message with an integer, a bounded string and a bool, so range/kind/length
/// mismatches all have somewhere to happen.
MessageDescriptionPtr
image_type()
{
  return MessageDescriptionBuilder("sensor_msgs/msg/Image")
         .field(FieldDescription::primitive("width", FieldKind::UInt32))
         .build();
}

MessageDescriptionPtr
mixed_type()
{
  return MessageDescriptionBuilder("test/msg/Mixed")
         .field(FieldDescription::primitive("count", FieldKind::Int8))
         .field(FieldDescription::primitive("name", FieldKind::String).string_bound(4))
         .field(FieldDescription::primitive("enabled", FieldKind::Bool))
         .build();
}

PanelGenerationResult
generate(RosEntityKind kind, const char * name, const char * type, bool writable,
  MessageDescriptionPtr message = nullptr)
{
  PanelGenerationRequest request;
  request.entity = RosEntityRef{kind, name, type};
  request.writable = writable;
  switch (kind) {
    case RosEntityKind::Topic:
      request.message = message ? message : twist_type();
      break;
    case RosEntityKind::Service:
      request.service.type_name = type;
      request.service.request = message ? message : mixed_type();
      request.service.response = MessageDescriptionBuilder("test/srv/S_Response")
        .field(FieldDescription::primitive("ok", FieldKind::Bool))
        .build();
      break;
    case RosEntityKind::Action:
      request.action.type_name = type;
      request.action.goal = message ? message : mixed_type();
      request.action.result = MessageDescriptionBuilder("test/action/A_Result")
        .field(FieldDescription::primitive("total", FieldKind::Int32))
        .build();
      break;
  }
  return PanelTemplateRegistry().generate(request);
}

/// A router over a freshly generated panel for @p kind.
ArControlRouter
router_for(RosEntityKind kind, const char * name, const char * type, bool writable,
  MessageDescriptionPtr message = nullptr)
{
  PanelGenerationResult result = generate(kind, name, type, writable, std::move(message));
  EXPECT_TRUE(result.ok) << result.error;
  return ArControlRouter(
    RosEntityRef{kind, name, type}, result.model, result.document_schema);
}

/// A router over a generated panel after @p edit changed its model (a widget declared, a range
/// set): the pages of the templates are tested elsewhere, the router only follows the model.
template<typename Edit>
ArControlRouter
router_with(RosEntityKind kind, const char * name, const char * type, bool writable,
  MessageDescriptionPtr message, Edit edit)
{
  PanelGenerationResult result = generate(kind, name, type, writable, std::move(message));
  EXPECT_TRUE(result.ok) << result.error;
  edit(result.model);
  return ArControlRouter(
    RosEntityRef{kind, name, type}, result.model, result.document_schema);
}

UiValue
vector_value(double x, double y, double z)
{
  UiValue vector = UiValue::object();
  vector.set("x", UiValue(x));
  vector.set("y", UiValue(y));
  vector.set("z", UiValue(z));
  return vector;
}

ControlBody
control(const std::string & widget, const std::string & action, const std::string & path,
  UiValue value = {})
{
  ControlBody body;
  body.control = widget;
  body.action = action;
  body.path = path;
  body.value = std::move(value);
  return body;
}

}  // namespace

// --- Staging a field --------------------------------------------------------

TEST(ArControlRouterTest, SetFieldStagesTheValueAndReportsThePath)
{
  ArControlRouter router = router_for(RosEntityKind::Topic, "/cmd_vel",
      "geometry_msgs/msg/Twist", true);

  const ControlRouting routing = router.route(
    control("topic._cmd_vel.draft.linear", kSetField, "draft.linear", vector_value(0.4, 0, 0)));
  ASSERT_TRUE(routing.ok) << routing.error;
  EXPECT_EQ(routing.intent.kind, RosActionKind::SetField);
  EXPECT_EQ(routing.intent.document_path, "draft.linear");

  const UiValue * draft = router.document().find("draft");
  ASSERT_NE(draft, nullptr);
  const UiValue * linear = draft->find("linear");
  ASSERT_NE(linear, nullptr);
  const UiValue * x = linear->find("x");
  ASSERT_NE(x, nullptr);
  EXPECT_DOUBLE_EQ(x->as_double(), 0.4);
}

TEST(ArControlRouterTest, AnEmptyFramePathFallsBackToTheWidgetsBinding)
{
  ArControlRouter router = router_for(RosEntityKind::Service, "/svc", "test/srv/S", true,
      mixed_type());
  const ControlRouting routing =
    router.route(control("service._svc.request.count", kSetField, "", UiValue(7)));
  ASSERT_TRUE(routing.ok) << routing.error;
  EXPECT_EQ(routing.intent.document_path, "request.count");
  // The widget's own binding may be named as well.
  EXPECT_TRUE(
    router.route(control("service._svc.request.count", kSetField, "request.count", UiValue(8)))
    .ok);
}

TEST(ArControlRouterTest, StagedValuesAccumulateIntoTheOutboundMessage)
{
  ArControlRouter router = router_for(RosEntityKind::Topic, "/cmd_vel",
      "geometry_msgs/msg/Twist", true);
  ASSERT_TRUE(
    router.route(control("topic._cmd_vel.draft.linear", kSetField, "draft.linear",
    vector_value(0.4, 0, 0))).ok);
  ASSERT_TRUE(
    router.route(control("topic._cmd_vel.draft.angular", kSetField, "draft.angular",
    vector_value(0, 0, -0.25))).ok);

  const ControlRouting publish =
    router.route(control("topic._cmd_vel.publish", kPublish, ""));
  ASSERT_TRUE(publish.ok) << publish.error;
  EXPECT_EQ(publish.intent.kind, RosActionKind::PublishTopic);
  ASSERT_TRUE(publish.intent.payload.is_object());
  EXPECT_DOUBLE_EQ(publish.intent.payload.find("linear")->find("x")->as_double(), 0.4);
  EXPECT_DOUBLE_EQ(publish.intent.payload.find("angular")->find("z")->as_double(), -0.25);
}

// --- Type mismatches --------------------------------------------------------

TEST(ArControlRouterTest, AStringWhereANumberBelongsIsRefusedAndStagesNothing)
{
  ArControlRouter router = router_for(RosEntityKind::Topic, "/cmd_vel",
      "geometry_msgs/msg/Twist", true);
  const UiValue before = router.document();

  UiValue fast = vector_value(0, 0, 0);
  fast.set("x", UiValue("fast"));
  const ControlRouting routing = router.route(
    control("topic._cmd_vel.draft.linear", kSetField, "draft.linear", fast));
  EXPECT_FALSE(routing.ok);
  EXPECT_NE(routing.error.find("linear.x"), std::string::npos) << routing.error;
  EXPECT_EQ(router.document(), before) << "a refused edit must leave the draft untouched";
}

TEST(ArControlRouterTest, AnOutOfRangeIntegerIsRefused)
{
  ArControlRouter router = router_for(RosEntityKind::Action, "/act", "test/action/A", true,
      mixed_type());
  const ControlRouting routing =
    router.route(control("action._act.goal.count", kSetField, "goal.count", UiValue(999)));
  EXPECT_FALSE(routing.ok);
  EXPECT_NE(routing.error.find("count"), std::string::npos) << routing.error;
}

TEST(ArControlRouterTest, AnOverLongBoundedStringIsRefused)
{
  ArControlRouter router = router_for(RosEntityKind::Action, "/act", "test/action/A", true,
      mixed_type());
  const ControlRouting routing = router.route(
    control("action._act.goal.name", kSetField, "goal.name", UiValue("far too long")));
  EXPECT_FALSE(routing.ok);
  EXPECT_NE(routing.error.find("name"), std::string::npos) << routing.error;
}

TEST(ArControlRouterTest, AWholeMessageValueIsAcceptedWhenItMatchesTheSchema)
{
  ArControlRouter router = router_for(RosEntityKind::Topic, "/cmd_vel",
      "geometry_msgs/msg/Twist", true);
  UiValue vector = UiValue::object();
  vector.set("x", UiValue(0.1));
  vector.set("y", UiValue(0.2));
  vector.set("z", UiValue(0.3));

  const ControlRouting routing = router.route(
    control("topic._cmd_vel.draft.linear", kSetField, "draft.linear", vector));
  ASSERT_TRUE(routing.ok) << routing.error;
  EXPECT_DOUBLE_EQ(
    router.document().find("draft")->find("linear")->find("y")->as_double(), 0.2);
}

TEST(ArControlRouterTest, AnUnknownFieldInsideAMessageValueIsRefused)
{
  ArControlRouter router = router_for(RosEntityKind::Topic, "/cmd_vel",
      "geometry_msgs/msg/Twist", true);
  UiValue vector = UiValue::object();
  vector.set("x", UiValue(1.0));
  vector.set("nope", UiValue(2.0));

  const ControlRouting routing = router.route(
    control("topic._cmd_vel.draft.linear", kSetField, "draft.linear", vector));
  EXPECT_FALSE(routing.ok);
}

// --- Read-only sections -----------------------------------------------------

TEST(ArControlRouterTest, WritingWhatRosSaidIsRefused)
{
  ArControlRouter router = router_for(RosEntityKind::Topic, "/cmd_vel",
      "geometry_msgs/msg/Twist", true);
  const ControlRouting routing = router.route(
    control("topic._cmd_vel.draft.linear", kSetField, "msg.linear.x", UiValue(9.0)));
  EXPECT_FALSE(routing.ok);
  EXPECT_NE(routing.error.find("not editable"), std::string::npos) << routing.error;
}

TEST(ArControlRouterTest, WritingAServiceResponseIsRefused)
{
  ArControlRouter router = router_for(RosEntityKind::Service, "/svc", "test/srv/S", true,
      mixed_type());
  const ControlRouting routing = router.route(
    control("service._svc.request.enabled", kSetField, "response.ok", UiValue(true)));
  EXPECT_FALSE(routing.ok);
  EXPECT_NE(routing.error.find("not editable"), std::string::npos) << routing.error;
}

// --- Malformed and hostile frames -------------------------------------------

TEST(ArControlRouterTest, AnUnknownWidgetIdIsRefused)
{
  ArControlRouter router = router_for(RosEntityKind::Topic, "/cmd_vel",
      "geometry_msgs/msg/Twist", true);
  const ControlRouting routing = router.route(control("no.such.widget", kPublish, ""));
  EXPECT_FALSE(routing.ok);
  EXPECT_NE(routing.error.find("unknown control"), std::string::npos) << routing.error;
}

TEST(ArControlRouterTest, AnEmptyWidgetIdIsRefused)
{
  ArControlRouter router = router_for(RosEntityKind::Topic, "/cmd_vel",
      "geometry_msgs/msg/Twist", true);
  EXPECT_FALSE(router.route(control("", kPublish, "")).ok);
}

TEST(ArControlRouterTest, AnUnknownActionIdIsRefused)
{
  ArControlRouter router = router_for(RosEntityKind::Topic, "/cmd_vel",
      "geometry_msgs/msg/Twist", true);
  // A widget with no declared action of its own, so the frame's id is used.
  const ControlRouting routing =
    router.route(control("topic._cmd_vel.msg.linear", "ros.launch_missiles", ""));
  EXPECT_FALSE(routing.ok);
  EXPECT_NE(routing.error.find("unknown action"), std::string::npos) << routing.error;
}

TEST(ArControlRouterTest, AFrameMayNotRelabelAWidgetsAction)
{
  ArControlRouter router = router_for(RosEntityKind::Topic, "/cmd_vel",
      "geometry_msgs/msg/Twist", true);
  // The staging widget declares ros.set; the frame claims it is a publish.
  const ControlRouting routing =
    router.route(control("topic._cmd_vel.draft.linear", kPublish, "draft.linear.x",
      UiValue(1.0)));
  EXPECT_FALSE(routing.ok);
  EXPECT_NE(routing.error.find("declares action"), std::string::npos) << routing.error;
}

TEST(ArControlRouterTest, AnActionThatDoesNotApplyToTheEntityIsRefused)
{
  ArControlRouter service = router_for(RosEntityKind::Service, "/svc", "test/srv/S", true,
      mixed_type());
  const ControlRouting routing =
    service.route(control("service._svc.request.count", kPublish, ""));
  EXPECT_FALSE(routing.ok);

  ArControlRouter topic = router_for(RosEntityKind::Topic, "/cmd_vel",
      "geometry_msgs/msg/Twist", true);
  EXPECT_FALSE(topic.route(control("topic._cmd_vel.msg.linear", kSendGoal, "")).ok);
  EXPECT_FALSE(topic.route(control("topic._cmd_vel.msg.linear", kCall, "")).ok);
}

TEST(ArControlRouterTest, AControlWithNoActionAtAllIsRefused)
{
  ArControlRouter router = router_for(RosEntityKind::Topic, "/cmd_vel",
      "geometry_msgs/msg/Twist", false);
  const ControlRouting routing = router.route(control("topic._cmd_vel.msg.linear", "", ""));
  EXPECT_FALSE(routing.ok);
  EXPECT_NE(routing.error.find("no action"), std::string::npos) << routing.error;
}

TEST(ArControlRouterTest, ABindingThatDoesNotResolveIsRefused)
{
  ArControlRouter router = router_for(RosEntityKind::Topic, "/cmd_vel",
      "geometry_msgs/msg/Twist", true);
  // A widget bound to a path the schema does not have.
  ArControlRouter bound_nowhere = router_with(
    RosEntityKind::Topic, "/cmd_vel", "geometry_msgs/msg/Twist", true, nullptr,
    [](qar_ui_model::UiModel & model) {
      model.find("topic._cmd_vel.draft.linear")->binding = "draft.nowhere";
    });
  const ControlRouting routing = bound_nowhere.route(
    control("topic._cmd_vel.draft.linear", kSetField, "", UiValue(1.0)));
  EXPECT_FALSE(routing.ok);
  EXPECT_NE(routing.error.find("does not resolve"), std::string::npos) << routing.error;
}

TEST(ArControlRouterTest, AMalformedPathIsRefused)
{
  ArControlRouter router = router_for(RosEntityKind::Topic, "/cmd_vel",
      "geometry_msgs/msg/Twist", true);
  // A frame that names a malformed path is not the widget's binding.
  EXPECT_FALSE(
    router.route(control("topic._cmd_vel.draft.linear", kSetField, "draft..x[",
    vector_value(1, 0, 0))).ok);
  // A widget whose own binding is malformed.
  ArControlRouter malformed = router_with(
    RosEntityKind::Topic, "/cmd_vel", "geometry_msgs/msg/Twist", true, nullptr,
    [](qar_ui_model::UiModel & model) {
      model.find("topic._cmd_vel.draft.linear")->binding = "draft..x[";
    });
  const ControlRouting routing = malformed.route(
    control("topic._cmd_vel.draft.linear", kSetField, "", UiValue(1.0)));
  EXPECT_FALSE(routing.ok);
  EXPECT_NE(routing.error.find("invalid binding"), std::string::npos) << routing.error;
}

// --- Services and actions ---------------------------------------------------

TEST(ArControlRouterTest, CallCarriesTheStagedRequest)
{
  ArControlRouter router = router_for(RosEntityKind::Service, "/svc", "test/srv/S", true,
      mixed_type());
  ASSERT_TRUE(
    router.route(control("service._svc.request.count", kSetField, "request.count",
    UiValue(3))).ok);

  const ControlRouting routing = router.route(control("service._svc.call", kCall, ""));
  ASSERT_TRUE(routing.ok) << routing.error;
  EXPECT_EQ(routing.intent.kind, RosActionKind::CallService);
  EXPECT_EQ(routing.intent.payload.find("count")->as_int(), 3);
}

TEST(ArControlRouterTest, SendGoalCarriesTheStagedGoalAndCancelCarriesNothing)
{
  ArControlRouter router = router_for(RosEntityKind::Action, "/act", "test/action/A", true,
      mixed_type());
  const ControlRouting send = router.route(control("action._act.send", kSendGoal, ""));
  ASSERT_TRUE(send.ok) << send.error;
  EXPECT_EQ(send.intent.kind, RosActionKind::SendGoal);
  EXPECT_TRUE(send.intent.payload.is_object());

  const ControlRouting cancel = router.route(control("action._act.cancel", kCancelGoal, ""));
  ASSERT_TRUE(cancel.ok) << cancel.error;
  EXPECT_EQ(cancel.intent.kind, RosActionKind::CancelGoal);
  EXPECT_TRUE(cancel.intent.payload.is_null());
}

// --- Button payloads --------------------------------------------------------

namespace
{

UiValue
stop_preset()
{
  UiValue stop = UiValue::object();
  UiValue zero = UiValue::object();
  zero.set("x", UiValue(0.0));
  stop.set("linear", zero);
  return stop;
}

/// A cmd_vel router whose publish button carries @p preset.
ArControlRouter
router_with_preset(const UiValue & preset)
{
  return router_with(
    RosEntityKind::Topic, "/cmd_vel", "geometry_msgs/msg/Twist", true, nullptr,
    [&preset](qar_ui_model::UiModel & model) {
      model.find("topic._cmd_vel.publish")->payload = preset;
    });
}

}  // namespace

TEST(ArControlRouterTest, AButtonPayloadOverridesTheStagedMessage)
{
  ArControlRouter router = router_with_preset(stop_preset());
  ASSERT_TRUE(
    router.route(control("topic._cmd_vel.draft.linear", kSetField, "draft.linear",
    vector_value(0.4, 0, 0))).ok);

  // The page sends the preset of the button back, as JSON, so a double may come back an int.
  UiValue echoed = UiValue::object();
  UiValue zero = UiValue::object();
  zero.set("x", UiValue(0));
  echoed.set("linear", zero);
  const ControlRouting routing =
    router.route(control("topic._cmd_vel.publish", kPublish, "", echoed));
  ASSERT_TRUE(routing.ok) << routing.error;
  EXPECT_DOUBLE_EQ(routing.intent.payload.find("linear")->find("x")->as_double(), 0.0);

  // Without a payload in the frame the button still sends its own preset.
  const ControlRouting bare = router.route(control("topic._cmd_vel.publish", kPublish, ""));
  ASSERT_TRUE(bare.ok) << bare.error;
  EXPECT_DOUBLE_EQ(bare.intent.payload.find("linear")->find("x")->as_double(), 0.0);
}

TEST(ArControlRouterTest, AnObjectPayloadOnPublishMustBeTheButtonsPreset)
{
  ArControlRouter router = router_with_preset(stop_preset());
  // Another message than the preset of the button is refused.
  UiValue other = UiValue::object();
  UiValue moving = UiValue::object();
  moving.set("x", UiValue(0.5));
  other.set("linear", moving);
  ControlRouting routing = router.route(control("topic._cmd_vel.publish", kPublish, "", other));
  EXPECT_FALSE(routing.ok);
  EXPECT_NE(routing.error.find("preset"), std::string::npos) << routing.error;

  // A button without a preset sends the staged section only.
  ArControlRouter plain = router_for(RosEntityKind::Topic, "/cmd_vel",
      "geometry_msgs/msg/Twist", true);
  routing = plain.route(control("topic._cmd_vel.publish", kPublish, "", stop_preset()));
  EXPECT_FALSE(routing.ok);
  EXPECT_NE(routing.error.find("no preset"), std::string::npos) << routing.error;
  EXPECT_TRUE(plain.route(control("topic._cmd_vel.publish", kPublish, "")).ok);
}

TEST(ArControlRouterTest, APresetTheSchemaRejectsIsRefused)
{
  UiValue bad = UiValue::object();
  bad.set("linear", UiValue("not a vector"));
  ArControlRouter router = router_with_preset(bad);

  const ControlRouting routing =
    router.route(control("topic._cmd_vel.publish", kPublish, "", bad));
  EXPECT_FALSE(routing.ok);
}

TEST(ArControlRouterTest, OnlyAButtonThatDeclaresTheActionSends)
{
  ArControlRouter router = router_for(RosEntityKind::Topic, "/cmd_vel",
      "geometry_msgs/msg/Twist", true);
  // A read-only widget has no action of its own; the frame cannot make it a publish button.
  const ControlRouting routing =
    router.route(control("topic._cmd_vel.msg.linear", kPublish, ""));
  EXPECT_FALSE(routing.ok);
  EXPECT_NE(routing.error.find("not a button"), std::string::npos) << routing.error;

  ArControlRouter service = router_for(RosEntityKind::Service, "/svc", "test/srv/S", true,
      mixed_type());
  EXPECT_FALSE(service.route(control("service._svc.response.ok", kCall, "")).ok);
  ArControlRouter action = router_for(RosEntityKind::Action, "/act", "test/action/A", true,
      mixed_type());
  EXPECT_FALSE(action.route(control("action._act.result.total", kSendGoal, "")).ok);
}

// --- What a widget may produce ------------------------------------------------------------------

TEST(ArControlRouterTest, ASetFieldFromAWidgetWithoutTheActionIsRefused)
{
  ArControlRouter router = router_for(RosEntityKind::Topic, "/cmd_vel",
      "geometry_msgs/msg/Twist", true);
  const UiValue before = router.document();
  // `msg.linear` shows what ROS said and declares no action: the frame names one.
  ControlRouting routing =
    router.route(control("topic._cmd_vel.msg.linear", kSetField, "draft.linear",
    vector_value(1, 0, 0)));
  EXPECT_FALSE(routing.ok);
  EXPECT_NE(routing.error.find("does not declare"), std::string::npos) << routing.error;
  EXPECT_EQ(router.document(), before);

  // A widget that declares the action but is not editable stages nothing either.
  ArControlRouter locked = router_with(
    RosEntityKind::Topic, "/cmd_vel", "geometry_msgs/msg/Twist", true, nullptr,
    [](qar_ui_model::UiModel & model) {
      model.find("topic._cmd_vel.draft.linear")->editable = false;
    });
  routing = locked.route(
    control("topic._cmd_vel.draft.linear", kSetField, "", vector_value(1, 0, 0)));
  EXPECT_FALSE(routing.ok);
  EXPECT_NE(routing.error.find("not an editable input"), std::string::npos) << routing.error;

  // A button is not an input, whatever the frame says.
  ArControlRouter button = router_for(RosEntityKind::Topic, "/cmd_vel",
      "geometry_msgs/msg/Twist", true);
  EXPECT_FALSE(button.route(control("topic._cmd_vel.publish", kSetField, "draft.linear",
    vector_value(1, 0, 0))).ok);
}

TEST(ArControlRouterTest, APathOtherThanTheBindingIsRefused)
{
  ArControlRouter router = router_for(RosEntityKind::Topic, "/cmd_vel",
      "geometry_msgs/msg/Twist", true);
  const UiValue before = router.document();
  // The linear widget is bound to draft.linear: the angular vector and a single component are
  // other paths.
  for (const char * other : {"draft.angular", "draft.linear.x", "draft"}) {
    const ControlRouting routing =
      router.route(control("topic._cmd_vel.draft.linear", kSetField, other,
      vector_value(0.3, 0, 0)));
    EXPECT_FALSE(routing.ok) << other;
    EXPECT_NE(routing.error.find("not the binding"), std::string::npos) << routing.error;
  }
  EXPECT_EQ(router.document(), before);
  // An empty path or the binding itself is the widget's own.
  EXPECT_TRUE(router.route(control("topic._cmd_vel.draft.linear", kSetField, "",
    vector_value(0.3, 0, 0))).ok);
  EXPECT_TRUE(router.route(control("topic._cmd_vel.draft.linear", kSetField, "draft.linear",
    vector_value(0.4, 0, 0))).ok);
}

TEST(ArControlRouterTest, AValueOutsideTheSliderRangeIsRefusedAndTheDraftStays)
{
  using qar_ui_model::widgets::slider;
  ArControlRouter router = router_with(
    RosEntityKind::Topic, "/cmd_vel", "geometry_msgs/msg/Twist", true, nullptr,
    [](qar_ui_model::UiModel & model) {
      model.root.add(
        slider("forward", "draft.linear.x", "Forward", -0.5, 0.5).with_action(kSetField));
    });
  ASSERT_TRUE(router.route(control("forward", kSetField, "", UiValue(0.25))).ok);
  const UiValue before = router.document();

  for (const double value :
    {0.75, -0.51, 100.0, std::nan(""), std::numeric_limits<double>::infinity()})
  {
    const ControlRouting routing =
      router.route(control("forward", kSetField, "", UiValue(value)));
    EXPECT_FALSE(routing.ok) << value;
    EXPECT_EQ(router.document(), before) << "a refused edit must leave the draft untouched";
  }
  const ControlRouting high = router.route(control("forward", kSetField, "", UiValue(0.75)));
  EXPECT_NE(high.error.find("draft.linear.x: 0.75 is outside -0.5..0.5"), std::string::npos)
    << high.error;
  // The ends of the range are inside, and a number that is not one is refused.
  EXPECT_TRUE(router.route(control("forward", kSetField, "", UiValue(0.5))).ok);
  EXPECT_TRUE(router.route(control("forward", kSetField, "", UiValue(-0.5))).ok);
  EXPECT_FALSE(router.route(control("forward", kSetField, "", UiValue("0.1"))).ok);
}

TEST(ArControlRouterTest, AnIntegerWidgetNeedsAWholeNumberInsideItsRange)
{
  using qar_ui_model::widgets::slider;
  ArControlRouter router = router_with(
    RosEntityKind::Service, "/svc", "test/srv/S", true, mixed_type(),
    [](qar_ui_model::UiModel & model) {
      model.root.add(
        slider("count", "request.count", "Count", -10, 10).with_integer().with_action(kSetField));
    });
  EXPECT_TRUE(router.route(control("count", kSetField, "", UiValue(7))).ok);
  EXPECT_TRUE(router.route(control("count", kSetField, "", UiValue(7.0))).ok);
  ControlRouting routing = router.route(control("count", kSetField, "", UiValue(3.5)));
  EXPECT_FALSE(routing.ok);
  EXPECT_NE(routing.error.find("not a whole number"), std::string::npos) << routing.error;
  EXPECT_FALSE(router.route(control("count", kSetField, "", UiValue(11))).ok);
  EXPECT_EQ(router.document().find("request")->find("count")->as_int(), 7);
}

TEST(ArControlRouterTest, EveryComponentOfAVectorMustBeInsideTheRange)
{
  ArControlRouter router = router_with(
    RosEntityKind::Topic, "/cmd_vel", "geometry_msgs/msg/Twist", true, nullptr,
    [](qar_ui_model::UiModel & model) {
      model.find("topic._cmd_vel.draft.linear")->with_range(-1.0, 1.0);
    });
  EXPECT_TRUE(router.route(control("topic._cmd_vel.draft.linear", kSetField, "",
    vector_value(1, -1, 0.5))).ok);
  const UiValue before = router.document();
  const ControlRouting routing = router.route(control("topic._cmd_vel.draft.linear", kSetField,
    "", vector_value(0, 0, 1.5)));
  EXPECT_FALSE(routing.ok);
  EXPECT_NE(routing.error.find("draft.linear.z: 1.5 is outside -1..1"), std::string::npos)
    << routing.error;
  EXPECT_EQ(router.document(), before);
}

TEST(ArControlRouterTest, AChoiceValueMustBeAnOption)
{
  using qar_ui_model::ChoiceOption;
  using qar_ui_model::widgets::choice;
  ArControlRouter router = router_with(
    RosEntityKind::Service, "/svc", "test/srv/S", true, mixed_type(),
    [](qar_ui_model::UiModel & model) {
      model.root.add(
        choice("mode", "request.count", "Mode",
        {ChoiceOption{"One", UiValue(1)}, ChoiceOption{"Two", UiValue(2)}})
        .with_action(kSetField));
    });
  EXPECT_TRUE(router.route(control("mode", kSetField, "", UiValue(2))).ok);
  EXPECT_TRUE(router.route(control("mode", kSetField, "", UiValue(1.0))).ok);
  const ControlRouting routing = router.route(control("mode", kSetField, "", UiValue(7)));
  EXPECT_FALSE(routing.ok);
  EXPECT_NE(routing.error.find("not one of the choices"), std::string::npos) << routing.error;
  EXPECT_EQ(router.document().find("request")->find("count")->as_int(), 1);
}

TEST(ArControlRouterTest, ACallWhoseChoiceStandsOnNoOptionIsRefusedUntilOneIsPicked)
{
  using qar_ui_model::ChoiceOption;
  using qar_ui_model::widgets::choice;
  ArControlRouter router = router_with(
    RosEntityKind::Service, "/svc", "test/srv/S", true, mixed_type(),
    [](qar_ui_model::UiModel & model) {
      model.root.add(
        choice("mode", "request.count", "Mode",
        {ChoiceOption{"One", UiValue(1)}, ChoiceOption{"Two", UiValue(2)}})
        .with_action(kSetField));
    });
  // The staged count is the default 0, which is not an option: nothing is sent.
  ControlRouting routing = router.route(control("service._svc.call", kCall, ""));
  EXPECT_FALSE(routing.ok);
  EXPECT_NE(routing.error.find("choose Mode first"), std::string::npos) << routing.error;
  EXPECT_EQ(router.document().find("request")->find("count")->as_int(), 0);
  ASSERT_TRUE(router.route(control("mode", kSetField, "", UiValue(2))).ok);
  routing = router.route(control("service._svc.call", kCall, ""));
  ASSERT_TRUE(routing.ok) << routing.error;
  EXPECT_EQ(routing.intent.payload.find("count")->as_int(), 2);
}

TEST(ArControlRouterTest, ASwitchValueMustBeABool)
{
  ArControlRouter router = router_for(RosEntityKind::Service, "/svc", "test/srv/S", true,
      mixed_type());
  EXPECT_TRUE(router.route(control("service._svc.request.enabled", kSetField, "",
    UiValue(true))).ok);
  const ControlRouting routing =
    router.route(control("service._svc.request.enabled", kSetField, "", UiValue(1)));
  EXPECT_FALSE(routing.ok);
}

TEST(ArControlRouterTest, ANonUnitQuaternionIsRefused)
{
  ArControlRouter router = router_with(
    RosEntityKind::Topic, "/orientation", "geometry_msgs/msg/Quaternion", true,
    MessageDescriptionBuilder("geometry_msgs/msg/Quaternion")
    .field(FieldDescription::primitive("x", FieldKind::Float64))
    .field(FieldDescription::primitive("y", FieldKind::Float64))
    .field(FieldDescription::primitive("z", FieldKind::Float64))
    .field(FieldDescription::primitive("w", FieldKind::Float64))
    .build(),
    [](qar_ui_model::UiModel & model) {
      model.root.add(
        qar_ui_model::widgets::quaternion("q", "draft", "Orientation").with_action(kSetField));
    });
  auto quaternion = [](double x, double y, double z, double w) {
      UiValue value = UiValue::object();
      value.set("x", UiValue(x));
      value.set("y", UiValue(y));
      value.set("z", UiValue(z));
      value.set("w", UiValue(w));
      return value;
    };
  EXPECT_TRUE(router.route(control("q", kSetField, "", quaternion(0, 0, 0, 1))).ok);
  EXPECT_TRUE(router.route(control("q", kSetField, "", quaternion(0.5, 0.5, 0.5, 0.5))).ok);
  const UiValue before = router.document();
  ControlRouting routing = router.route(control("q", kSetField, "", quaternion(0, 0, 0, 2)));
  EXPECT_FALSE(routing.ok);
  EXPECT_NE(routing.error.find("not a unit quaternion"), std::string::npos) << routing.error;
  EXPECT_FALSE(router.route(control("q", kSetField, "", quaternion(0, 0, 0, 0))).ok);
  EXPECT_EQ(router.document(), before);
}

TEST(ArControlRouterTest, ATextEditOfAnyPageIsRefused)
{
  // The generator draws no text field of a writable page, so the model is given one by hand.
  const auto add_text = [](const char * id, const char * path) {
      return [id, path](qar_ui_model::UiModel & model) {
               model.root.add(
                 qar_ui_model::widgets::text_input(id, path, "Data")
                 .with_action(kSetField));
      };
    };
  ArControlRouter topic = router_with(
    RosEntityKind::Topic, "/chatter", "test/msg/Text", true,
    MessageDescriptionBuilder("test/msg/Text")
    .field(FieldDescription::primitive("data", FieldKind::String))
    .build(),
    add_text("topic._chatter.draft.data", "draft.data"));
  const ControlRouting routing =
    topic.route(control("topic._chatter.draft.data", kSetField, "", UiValue("hello")));
  EXPECT_FALSE(routing.ok);
  EXPECT_NE(routing.error.find("text cannot be typed"), std::string::npos) << routing.error;

  // A service and an action refuse it as well: the rule offers no type with a text field of its
  // own, so a text edit can only come from a script.
  ArControlRouter service = router_with(
    RosEntityKind::Service, "/svc", "test/srv/S", true, mixed_type(),
    add_text("service._svc.request.name", "request.name"));
  const ControlRouting refused =
    service.route(control("service._svc.request.name", kSetField, "", UiValue("ab")));
  EXPECT_FALSE(refused.ok);
  EXPECT_NE(refused.error.find("text cannot be typed"), std::string::npos) << refused.error;
  ArControlRouter action = router_with(
    RosEntityKind::Action, "/act", "test/action/A", true, mixed_type(),
    add_text("action._act.goal.name", "goal.name"));
  EXPECT_FALSE(action.route(control("action._act.goal.name", kSetField, "", UiValue("ab"))).ok);
  EXPECT_EQ(action.document().find("goal")->find("name")->as_string(), "");
}

TEST(ArControlRouterTest, AVectorValueNeedsEveryComponentAndWholeNumbersForIntegerMembers)
{
  ArControlRouter router = router_with(
    RosEntityKind::Topic, "/cmd_vel", "geometry_msgs/msg/Twist", true, nullptr,
    [](qar_ui_model::UiModel & model) {
      model.find("topic._cmd_vel.draft.linear")->with_range(-1.0, 1.0);
    });
  const UiValue before = router.document();
  UiValue partial = UiValue::object();
  partial.set("x", UiValue(0.5));
  partial.set("y", UiValue(0.5));
  const ControlRouting missing =
    router.route(control("topic._cmd_vel.draft.linear", kSetField, "", partial));
  EXPECT_FALSE(missing.ok);
  EXPECT_NE(missing.error.find("draft.linear.z: the component is missing"), std::string::npos)
    << missing.error;
  EXPECT_EQ(router.document(), before);

  // A vector of integer members takes whole numbers.
  const auto ints = MessageDescriptionBuilder("test/msg/Cell")
    .field(FieldDescription::primitive("x", FieldKind::Int32))
    .field(FieldDescription::primitive("y", FieldKind::Int32))
    .field(FieldDescription::primitive("z", FieldKind::Int32))
    .build();
  const auto holder = MessageDescriptionBuilder("test/msg/Holder")
    .field(FieldDescription::nested("cell", ints))
    .build();
  ArControlRouter grid = router_with(
    RosEntityKind::Topic, "/cell", "test/msg/Holder", true, holder,
    [](qar_ui_model::UiModel & model) {
      model.root.add(
        qar_ui_model::widgets::vector3("cell", "draft.cell", "Cell").with_range(-10.0, 10.0)
        .with_editable(true).with_action(kSetField));
    });
  EXPECT_TRUE(grid.route(control("cell", kSetField, "", vector_value(1, 2, 3))).ok);
  const ControlRouting fraction =
    grid.route(control("cell", kSetField, "", vector_value(1, 2.5, 3)));
  EXPECT_FALSE(fraction.ok);
  EXPECT_NE(fraction.error.find("draft.cell.y: 2.5 is not a whole number"), std::string::npos)
    << fraction.error;
}


// --- Mirroring ROS back into the document -----------------------------------

TEST(ArControlRouterTest, InboundValuesCanBeMirroredIntoTheDocument)
{
  ArControlRouter router = router_for(RosEntityKind::Topic, "/cmd_vel",
      "geometry_msgs/msg/Twist", false);
  UiValue message = UiValue::object();
  UiValue linear = UiValue::object();
  linear.set("x", UiValue(5.0));
  message.set("linear", linear);

  std::string error;
  ASSERT_TRUE(router.set_document_value("msg", message, &error)) << error;
  EXPECT_DOUBLE_EQ(router.document().find("msg")->find("linear")->find("x")->as_double(), 5.0);
}

TEST(ArControlRouterTest, MirroringAMalformedPathFails)
{
  ArControlRouter router = router_for(RosEntityKind::Topic, "/cmd_vel",
      "geometry_msgs/msg/Twist", false);
  std::string error;
  EXPECT_FALSE(router.set_document_value("msg..[", UiValue(1), &error));
  EXPECT_FALSE(error.empty());
}

// --- The outbound key -------------------------------------------------------

TEST(ArControlRouterTest, EachSendingActionNamesItsStagedSection)
{
  EXPECT_STREQ(ArControlRouter::outbound_key(RosActionKind::PublishTopic), "draft");
  EXPECT_STREQ(ArControlRouter::outbound_key(RosActionKind::CallService), "request");
  EXPECT_STREQ(ArControlRouter::outbound_key(RosActionKind::SendGoal), "goal");
  EXPECT_EQ(ArControlRouter::outbound_key(RosActionKind::CancelGoal), nullptr);
  EXPECT_EQ(ArControlRouter::outbound_key(RosActionKind::SetField), nullptr);
  EXPECT_EQ(ArControlRouter::outbound_key(RosActionKind::OpenVideoPanel), nullptr);
}

// --- Host-only: open video panel ---------------------------------------------

TEST(ArControlRouterTest, OpenVideoAppliesToAnImageOrCompressedImageTopic)
{
  for (const char * type : {"sensor_msgs/msg/Image", "sensor_msgs/msg/CompressedImage"}) {
    ArControlRouter router =
      router_for(RosEntityKind::Topic, "/image_raw", type, false, image_type());
    const ControlRouting routing =
      router.route(control("topic._image_raw.msg.width", kOpenVideo, ""));
    ASSERT_TRUE(routing.ok) << type << ": " << routing.error;
    EXPECT_EQ(routing.intent.kind, RosActionKind::OpenVideoPanel);
    EXPECT_EQ(routing.intent.entity.type_name, type);
    EXPECT_TRUE(routing.intent.document_path.empty()) << "nothing is staged";
  }
}

TEST(ArControlRouterTest, OpenVideoRefusesAWrongTypeTopicAndNonTopicEntities)
{
  // Right kind (Topic), wrong type.
  ArControlRouter twist =
    router_for(RosEntityKind::Topic, "/cmd_vel", "geometry_msgs/msg/Twist", false);
  const ControlRouting wrong_type =
    twist.route(control("topic._cmd_vel.msg.linear", kOpenVideo, ""));
  EXPECT_FALSE(wrong_type.ok);

  // Right type name, wrong kind: response/result sections are read-only, so
  // their widgets carry no action of their own and defer to the event's.
  ArControlRouter service = router_for(RosEntityKind::Service, "/probe", "test/srv/S", false);
  EXPECT_FALSE(service.route(control("service._probe.response.ok", kOpenVideo, "")).ok);

  ArControlRouter action = router_for(RosEntityKind::Action, "/probe", "test/action/A", false);
  EXPECT_FALSE(action.route(control("action._probe.result.total", kOpenVideo, "")).ok);
}

// --- The frame list ----------------------------------------------------------

namespace
{

MessageDescriptionPtr
stamped_type()
{
  auto time = MessageDescriptionBuilder("builtin_interfaces/msg/Time")
    .field(FieldDescription::primitive("sec", FieldKind::Int32))
    .field(FieldDescription::primitive("nanosec", FieldKind::UInt32)).build();
  auto header = MessageDescriptionBuilder("std_msgs/msg/Header")
    .field(FieldDescription::nested("stamp", time))
    .field(FieldDescription::primitive("frame_id", FieldKind::String)).build();
  return MessageDescriptionBuilder("test/msg/Stamped")
         .field(FieldDescription::nested("header", header))
         .field(FieldDescription::primitive("level", FieldKind::Int8))
         .build();
}

/// The router of a writable page that has a frame picker, and the id of the picker.
ArControlRouter
frame_router(std::string & picker_id)
{
  PanelGenerationResult result =
    generate(RosEntityKind::Topic, "/stamped", "test/msg/Stamped", true, stamped_type());
  EXPECT_TRUE(result.ok) << result.error;
  qar_ui_model::walk_widgets(
    result.model.root,
    [&picker_id](const qar_ui_model::Widget & widget, const qar_ui_model::Widget *, std::size_t) {
      if (widget.type == qar_ui_model::WidgetType::ListPicker) {
        picker_id = widget.id;
      }
      return qar_ui_model::WalkControl::Continue;
    });
  return ArControlRouter(
    RosEntityRef{RosEntityKind::Topic, "/stamped", "test/msg/Stamped"}, result.model,
    result.document_schema);
}

UiValue
names(std::initializer_list<const char *> list)
{
  UiValue array = UiValue::array();
  for (const char * name : list) {
    array.push_back(UiValue(name));
  }
  return array;
}

}  // namespace

TEST(ArControlRouterTest, AFrameMustBeInTheOfferedList)
{
  std::string picker;
  ArControlRouter router = frame_router(picker);
  ASSERT_FALSE(picker.empty());
  ASSERT_TRUE(router.set_document_value("options.frames", names({"map", "odom"})));

  const ControlRouting listed =
    router.route(control(picker, kSetField, "draft.header.frame_id", UiValue("odom")));
  ASSERT_TRUE(listed.ok) << listed.error;
  EXPECT_EQ(
    router.document().find("draft")->find("header")->find("frame_id")->as_string(), "odom");

  const ControlRouting unlisted =
    router.route(control(picker, kSetField, "draft.header.frame_id", UiValue("elsewhere")));
  EXPECT_FALSE(unlisted.ok);
  EXPECT_NE(unlisted.error.find("not in the offered list"), std::string::npos) << unlisted.error;
  // The refused pick leaves the staged frame as it was.
  EXPECT_EQ(
    router.document().find("draft")->find("header")->find("frame_id")->as_string(), "odom");
}

TEST(ArControlRouterTest, APickThatIsNotTextOrIsEmptyIsRefused)
{
  std::string picker;
  ArControlRouter router = frame_router(picker);
  ASSERT_TRUE(router.set_document_value("options.frames", names({"map"})));
  EXPECT_FALSE(router.route(control(picker, kSetField, "", UiValue(3))).ok);
  EXPECT_FALSE(router.route(control(picker, kSetField, "", UiValue(""))).ok);
  EXPECT_TRUE(router.route(control(picker, kSetField, "", UiValue("map"))).ok);
}

TEST(ArControlRouterTest, TheFrameTheDraftHoldsAlreadyMayBePickedAgain)
{
  std::string picker;
  ArControlRouter router = frame_router(picker);
  ASSERT_TRUE(router.set_document_value("options.frames", names({"map"})));
  // A frame that a restored page or an earlier choice holds, and TF does not list any more.
  ASSERT_TRUE(router.set_document_value("draft.header.frame_id", UiValue("old_frame")));
  EXPECT_TRUE(router.route(control(picker, kSetField, "", UiValue("old_frame"))).ok);
  EXPECT_FALSE(router.route(control(picker, kSetField, "", UiValue("other_frame"))).ok);
}

namespace
{

/// A generic form whose writable page declares the switch of a message it sends by itself.
class AutoSendForm : public qar_rviz_streaming::GenericFormTemplate
{
public:
  int match(const PanelGenerationRequest &) const override { return 50; }
  std::string auto_send_label(const PanelGenerationRequest & request) const override
  {
    return request.writable ? "Stop when this page goes away" : std::string();
  }
};

PanelGenerationResult
generate_with_switch(bool writable)
{
  PanelTemplateRegistry registry;
  registry.add(std::make_shared<AutoSendForm>());
  PanelGenerationRequest request;
  request.entity = RosEntityRef{RosEntityKind::Topic, "/cmd_vel", "geometry_msgs/msg/Twist"};
  request.message = twist_type();
  request.writable = writable;
  return registry.generate(request);
}

}  // namespace

TEST(ArControlRouterTest, TheAutoSendSwitchTakesABoolAndStagesIt)
{
  const PanelGenerationResult result = generate_with_switch(true);
  ASSERT_TRUE(result.ok) << result.error;
  ASSERT_FALSE(result.auto_send_label.empty());
  ArControlRouter router(
    RosEntityRef{RosEntityKind::Topic, "/cmd_vel", "geometry_msgs/msg/Twist"}, result.model,
    result.document_schema);
  const std::string widget = result.model.root.id + ".auto_send";
  ASSERT_NE(result.model.find(widget), nullptr);

  const ControlRouting off = router.route(control(widget, kSetField, "", UiValue(false)));
  ASSERT_TRUE(off.ok) << off.error;
  EXPECT_EQ(off.intent.kind, RosActionKind::SetField);
  EXPECT_EQ(off.intent.document_path, "options.auto_send");
  EXPECT_FALSE(router.document().find("options")->find("auto_send")->as_bool(true));
  const ControlRouting on = router.route(control(widget, kSetField, "", UiValue(true)));
  ASSERT_TRUE(on.ok) << on.error;
  EXPECT_TRUE(router.document().find("options")->find("auto_send")->as_bool(false));
  // The path of the event may name the binding of the widget, as for every other widget.
  EXPECT_TRUE(
    router.route(control(widget, kSetField, "options.auto_send", UiValue(false))).ok);
}

TEST(ArControlRouterTest, TheAutoSendSwitchTakesNothingButABool)
{
  const PanelGenerationResult result = generate_with_switch(true);
  ASSERT_TRUE(result.ok) << result.error;
  ArControlRouter router(
    RosEntityRef{RosEntityKind::Topic, "/cmd_vel", "geometry_msgs/msg/Twist"}, result.model,
    result.document_schema);
  const std::string widget = result.model.root.id + ".auto_send";
  ASSERT_TRUE(router.route(control(widget, kSetField, "", UiValue(true))).ok);
  for (const UiValue & bad :
    {UiValue(1), UiValue(0.0), UiValue("true"), UiValue(), UiValue::array(), UiValue::object()})
  {
    const ControlRouting refused = router.route(control(widget, kSetField, "", bad));
    EXPECT_FALSE(refused.ok);
    EXPECT_NE(refused.error.find("not a switch value"), std::string::npos) << refused.error;
  }
  // A refused value leaves the switch as it was.
  EXPECT_TRUE(router.document().find("options")->find("auto_send")->as_bool(false));
}

TEST(ArControlRouterTest, OtherPartsOfTheOptionsStayOutOfReachOfAPage)
{
  const PanelGenerationResult result = generate_with_switch(true);
  ASSERT_TRUE(result.ok) << result.error;
  ArControlRouter router(
    RosEntityRef{RosEntityKind::Topic, "/cmd_vel", "geometry_msgs/msg/Twist"}, result.model,
    result.document_schema);
  const std::string widget = result.model.root.id + ".auto_send";
  // The switch widget cannot be pointed at another path of the document ...
  EXPECT_FALSE(router.route(control(widget, kSetField, "options.frames", UiValue(true))).ok);
  EXPECT_FALSE(router.route(control(widget, kSetField, "draft.linear.x", UiValue(true))).ok);
  // ... and a page that has no switch cannot make one.
  ArControlRouter plain = router_for(RosEntityKind::Topic, "/cmd_vel", "geometry_msgs/msg/Twist",
      true);
  EXPECT_FALSE(
    plain.route(control(widget, kSetField, "options.auto_send", UiValue(true))).ok);
}

TEST(ArControlRouterTest, AReadOnlyPageHasNoSwitchToSet)
{
  const PanelGenerationResult result = generate_with_switch(false);
  ASSERT_TRUE(result.ok) << result.error;
  EXPECT_TRUE(result.auto_send_label.empty());
  EXPECT_EQ(result.model.find(result.model.root.id + ".auto_send"), nullptr);
  EXPECT_EQ(result.document_schema->find_field("options"), nullptr);
}

TEST(ArControlRouterTest, NoFramesOfferedMeansNoPickIsAccepted)
{
  std::string picker;
  ArControlRouter router = frame_router(picker);
  EXPECT_FALSE(router.route(control(picker, kSetField, "", UiValue("map"))).ok);
}

// --- The jog pad -------------------------------------------------------------

namespace
{

PanelGenerationResult
generate_velocity_page(const char * type, MessageDescriptionPtr message, bool writable)
{
  PanelTemplateRegistry registry;
  qar_rviz_streaming::register_semantic_templates(registry);
  PanelGenerationRequest request;
  request.entity = RosEntityRef{RosEntityKind::Topic, "/cmd_vel", type};
  request.message = std::move(message);
  request.writable = writable;
  return registry.generate(request);
}

ArControlRouter
velocity_router(const PanelGenerationResult & result, const char * type)
{
  EXPECT_TRUE(result.ok) << result.error;
  return ArControlRouter(
    RosEntityRef{RosEntityKind::Topic, "/cmd_vel", type}, result.model, result.document_schema);
}

std::string
jog_widget(const PanelGenerationResult & result, const std::string & name)
{
  return result.model.root.id + ".jog-" + name;
}

}  // namespace

TEST(ArControlRouterTest, AJogButtonSendsItsOwnDirectionWordAndStagesNothing)
{
  const PanelGenerationResult result =
    generate_velocity_page("geometry_msgs/msg/Twist", twist_type(), true);
  ArControlRouter router = velocity_router(result, "geometry_msgs/msg/Twist");
  const UiValue before = router.document();
  const char * names[][2] = {
    {"forward", "forward"}, {"back", "back"}, {"turn-left", "turn_left"},
    {"turn-right", "turn_right"}, {"strafe-left", "strafe_left"},
    {"strafe-right", "strafe_right"}, {"curve-left", "curve_left"},
    {"curve-right", "curve_right"}};
  for (const auto & name : names) {
    const std::string id = jog_widget(result, name[0]);
    ASSERT_NE(result.model.find(id), nullptr) << id;
    // The page sends the payload of the button as the value of the event.
    const ControlRouting routing =
      router.route(control(id, qar_rviz_streaming::ar_actions::kJog, "", UiValue(name[1])));
    ASSERT_TRUE(routing.ok) << name[0] << ": " << routing.error;
    EXPECT_EQ(routing.intent.kind, RosActionKind::JogTopic);
    ASSERT_TRUE(routing.intent.value.is_string());
    EXPECT_EQ(routing.intent.value.as_string(), name[1]);
    EXPECT_TRUE(routing.intent.document_path.empty());
    EXPECT_TRUE(routing.intent.payload.is_null());
    EXPECT_EQ(routing.intent.entity.name, "/cmd_vel");
    // No value of the event is needed: the router takes the direction of the button itself.
    EXPECT_TRUE(router.route(control(id, "", "")).ok) << name[0];
  }
  EXPECT_EQ(router.document(), before) << "a jog stages nothing";
}

TEST(ArControlRouterTest, AJogButtonRefusesAnyOtherDirection)
{
  const PanelGenerationResult result =
    generate_velocity_page("geometry_msgs/msg/Twist", twist_type(), true);
  ArControlRouter router = velocity_router(result, "geometry_msgs/msg/Twist");
  const std::string forward = jog_widget(result, "forward");
  for (const UiValue & other :
    {UiValue("back"), UiValue("turn_left"), UiValue("up"), UiValue(""), UiValue(1),
      UiValue(true), UiValue::object(), UiValue::array()})
  {
    const ControlRouting routing = router.route(control(forward, "", "", other));
    EXPECT_FALSE(routing.ok);
    EXPECT_NE(routing.error.find("own"), std::string::npos) << routing.error;
  }
  // A curve button takes only its own word as well: not the other curve, not a turn or forward.
  const std::string curve_left = jog_widget(result, "curve-left");
  const std::string curve_right = jog_widget(result, "curve-right");
  for (const UiValue & other :
    {UiValue("curve_right"), UiValue("turn_left"), UiValue("forward"), UiValue("curve"),
      UiValue("curve-left")})
  {
    EXPECT_FALSE(router.route(control(curve_left, "", "", other)).ok);
  }
  EXPECT_FALSE(router.route(control(curve_right, "", "", UiValue("curve_left"))).ok);
  EXPECT_FALSE(router.route(control(forward, "", "", UiValue("curve_left"))).ok);
  EXPECT_TRUE(router.route(control(curve_left, "", "", UiValue("curve_left"))).ok);
  EXPECT_TRUE(router.route(control(curve_right, "", "", UiValue("curve_right"))).ok);
}

TEST(ArControlRouterTest, OnlyAButtonWithADirectionOfItsOwnJogs)
{
  const PanelGenerationResult result =
    generate_velocity_page("geometry_msgs/msg/Twist", twist_type(), true);
  const std::string panel = result.model.root.id;

  // A widget that does not declare the action cannot jog, whatever the frame calls it.
  ArControlRouter router = velocity_router(result, "geometry_msgs/msg/Twist");
  for (const std::string & id :
    {panel + ".jog-stop", panel + ".stop", panel + ".jog-speed", panel + ".draft.linear.x",
      panel + ".jog-pad", panel + ".drive"})
  {
    if (result.model.find(id) == nullptr) {
      continue;
    }
    const ControlRouting routing =
      router.route(control(id, qar_rviz_streaming::ar_actions::kJog, "", UiValue("forward")));
    EXPECT_FALSE(routing.ok) << id;
  }
  EXPECT_FALSE(
    router.route(control(panel + ".nothing", qar_rviz_streaming::ar_actions::kJog, "",
    UiValue("forward"))).ok);

  // A jog button whose model carries no direction, or a word that is no direction, is refused.
  for (const UiValue & preset : {UiValue(), UiValue("sideways"), UiValue(3), UiValue::object()}) {
    ArControlRouter changed = router_with(
      RosEntityKind::Topic, "/cmd_vel", "geometry_msgs/msg/Twist", true, twist_type(),
      [&](qar_ui_model::UiModel & model) {
        model.root.add(
          qar_ui_model::widgets::button(
            model.root.id + ".jog-odd", "Odd", qar_rviz_streaming::ar_actions::kJog)
          .with_payload(preset));
      });
    const ControlRouting routing = changed.route(
      control("topic._cmd_vel.jog-odd", qar_rviz_streaming::ar_actions::kJog, "", preset));
    EXPECT_FALSE(routing.ok);
  }
}

TEST(ArControlRouterTest, AJogOnAPageThatCannotSendIsRefused)
{
  // A page of a service (or of a read-only topic) has no pad; a jog button that a script adds to
  // the model of such a page is refused by the entity kind and by the missing draft.
  ArControlRouter service = router_with(
    RosEntityKind::Service, "/svc", "test/srv/S", true, mixed_type(),
    [](qar_ui_model::UiModel & model) {
      model.root.add(
        qar_ui_model::widgets::button(
          model.root.id + ".jog-forward", "Forward", qar_rviz_streaming::ar_actions::kJog)
        .with_payload(UiValue("forward")));
    });
  const ControlRouting on_service = service.route(
    control("service._svc.jog-forward", qar_rviz_streaming::ar_actions::kJog, "",
    UiValue("forward")));
  EXPECT_FALSE(on_service.ok);
  EXPECT_NE(on_service.error.find("does not apply"), std::string::npos) << on_service.error;

  ArControlRouter read_only = router_with(
    RosEntityKind::Topic, "/cmd_vel", "geometry_msgs/msg/Twist", false, twist_type(),
    [](qar_ui_model::UiModel & model) {
      model.root.add(
        qar_ui_model::widgets::button(
          model.root.id + ".jog-forward", "Forward", qar_rviz_streaming::ar_actions::kJog)
        .with_payload(UiValue("forward")));
    });
  const ControlRouting on_read_only = read_only.route(
    control("topic._cmd_vel.jog-forward", qar_rviz_streaming::ar_actions::kJog, "",
    UiValue("forward")));
  EXPECT_FALSE(on_read_only.ok);
  EXPECT_NE(on_read_only.error.find("draft"), std::string::npos) << on_read_only.error;
}

TEST(ArControlRouterTest, TheJogSpeedChipsTakeOnlyTheirOwnWords)
{
  const PanelGenerationResult result =
    generate_velocity_page("geometry_msgs/msg/Twist", twist_type(), true);
  ASSERT_FALSE(result.jog.empty());
  ArControlRouter router = velocity_router(result, "geometry_msgs/msg/Twist");
  const std::string chips = jog_widget(result, "speed");
  ASSERT_NE(result.model.find(chips), nullptr);
  EXPECT_TRUE(qar_rviz_streaming::is_page_option_binding("options.jog_speed"));

  for (const char * word : {"normal", "fast", "slow"}) {
    const ControlRouting routing = router.route(control(chips, kSetField, "", UiValue(word)));
    ASSERT_TRUE(routing.ok) << word << ": " << routing.error;
    EXPECT_EQ(routing.intent.document_path, "options.jog_speed");
    EXPECT_EQ(router.document().find("options")->find("jog_speed")->as_string(), word);
  }
  // Any other word, a number or a typed text leaves the speed as it was.
  for (const UiValue & bad :
    {UiValue("turbo"), UiValue("SLOW"), UiValue(""), UiValue(1), UiValue(true), UiValue::object()})
  {
    const ControlRouting refused = router.route(control(chips, kSetField, "", bad));
    EXPECT_FALSE(refused.ok);
  }
  EXPECT_EQ(router.document().find("options")->find("jog_speed")->as_string(), "slow");
  // The chips cannot be pointed at another path, and the speed word cannot be set by a widget
  // that is not the chips.
  EXPECT_FALSE(router.route(control(chips, kSetField, "draft.linear.x", UiValue("fast"))).ok);
  EXPECT_FALSE(
    router.route(control(result.model.root.id + ".jog-stop", kSetField, "options.jog_speed",
    UiValue("fast"))).ok);
}
