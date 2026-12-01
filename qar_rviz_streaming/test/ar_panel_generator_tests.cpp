// Copyright 2026 QuaternAR
// SPDX-License-Identifier: MIT
//
// The schema -> UiModel seam, which is also where the semantic templates
// register. Pure C++17 + qar_ui_model: no ROS graph, no Qt, no RViz.

#include <gtest/gtest.h>

#include <memory>
#include <string>

#include "qar_rviz_streaming/ar_panel_generator.hpp"

using qar_rviz_streaming::ar_actions::kCall;
using qar_rviz_streaming::ar_actions::kCancelGoal;
using qar_rviz_streaming::ar_actions::kPublish;
using qar_rviz_streaming::ar_actions::kSendGoal;
using qar_rviz_streaming::ar_actions::kSetField;
using qar_rviz_streaming::GenericFormTemplate;
using qar_rviz_streaming::IPanelTemplate;
using qar_rviz_streaming::make_document_schema;
using qar_rviz_streaming::make_panel_id;
using qar_rviz_streaming::PanelGenerationRequest;
using qar_rviz_streaming::PanelGenerationResult;
using qar_rviz_streaming::PanelTemplateRegistry;
using qar_rviz_streaming::RosEntityKind;
using qar_rviz_streaming::RosEntityRef;
using qar_ui_model::FieldDescription;
using qar_ui_model::FieldKind;
using qar_ui_model::MessageDescriptionBuilder;
using qar_ui_model::MessageDescriptionPtr;
using qar_ui_model::UiModel;
using qar_ui_model::Widget;
using qar_ui_model::WidgetType;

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

MessageDescriptionPtr
battery_type()
{
  return MessageDescriptionBuilder("sensor_msgs/msg/BatteryState")
         .field(FieldDescription::primitive("voltage", FieldKind::Float32).with_unit("V"))
         .field(FieldDescription::primitive("present", FieldKind::Bool))
         .field(FieldDescription::primitive("location", FieldKind::String).string_bound(64))
         .field(FieldDescription::primitive("cell_voltage", FieldKind::Float32).unbounded_array())
         .build();
}

PanelGenerationRequest
topic_request(bool writable)
{
  PanelGenerationRequest request;
  request.entity = RosEntityRef{RosEntityKind::Topic, "/turtle1/cmd_vel",
    "geometry_msgs/msg/Twist"};
  request.message = twist_type();
  request.writable = writable;
  return request;
}

PanelGenerationRequest
service_request()
{
  PanelGenerationRequest request;
  request.entity = RosEntityRef{RosEntityKind::Service, "/spawn", "turtlesim/srv/Spawn"};
  request.service.type_name = "turtlesim/srv/Spawn";
  request.service.request = MessageDescriptionBuilder("turtlesim/srv/Spawn_Request")
    .field(FieldDescription::primitive("x", FieldKind::Float32))
    .field(FieldDescription::primitive("name", FieldKind::String))
    .build();
  request.service.response = MessageDescriptionBuilder("turtlesim/srv/Spawn_Response")
    .field(FieldDescription::primitive("name", FieldKind::String))
    .build();
  return request;
}

PanelGenerationRequest
action_request()
{
  PanelGenerationRequest request;
  request.entity = RosEntityRef{RosEntityKind::Action, "/fibonacci",
    "example_interfaces/action/Fibonacci"};
  request.action.type_name = "example_interfaces/action/Fibonacci";
  request.action.goal = MessageDescriptionBuilder("example_interfaces/action/Fibonacci_Goal")
    .field(FieldDescription::primitive("order", FieldKind::Int32))
    .build();
  request.action.feedback =
    MessageDescriptionBuilder("example_interfaces/action/Fibonacci_Feedback")
    .field(FieldDescription::primitive("partial_sequence", FieldKind::Int32).unbounded_array())
    .build();
  request.action.result = MessageDescriptionBuilder("example_interfaces/action/Fibonacci_Result")
    .field(FieldDescription::primitive("sequence", FieldKind::Int32).unbounded_array())
    .build();
  return request;
}

const Widget *
find_by_action(const Widget & root, const std::string & action)
{
  const Widget * hit = nullptr;
  qar_ui_model::walk_widgets(
    root, [&](const Widget & w, const Widget *, std::size_t) {
      if (w.action == action) {
        hit = &w;
        return qar_ui_model::WalkControl::Stop;
      }
      return qar_ui_model::WalkControl::Continue;
    });
  return hit;
}

std::size_t
count_widgets(const Widget & root)
{
  std::size_t count = 0;
  qar_ui_model::walk_widgets(
    root, [&](const Widget &, const Widget *, std::size_t) {
      ++count;
      return qar_ui_model::WalkControl::Continue;
    });
  return count;
}

}  // namespace

// --- Panel ids --------------------------------------------------------------

TEST(ArPanelIdTest, RosNameBecomesAValidWidgetId)
{
  const std::string id = make_panel_id(RosEntityKind::Topic, "/turtle1/cmd_vel");
  EXPECT_EQ(id, "topic._turtle1_cmd_vel");
  EXPECT_TRUE(qar_ui_model::is_valid_widget_id(id));
}

TEST(ArPanelIdTest, KindKeepsSameNamedEntitiesApart)
{
  EXPECT_NE(
    make_panel_id(RosEntityKind::Topic, "/thing"),
    make_panel_id(RosEntityKind::Service, "/thing"));
}

TEST(ArPanelIdTest, HostileCharactersAreReplacedAndTheIdIsBounded)
{
  const std::string id = make_panel_id(RosEntityKind::Topic, "/a b<script>/\"x\"");
  EXPECT_TRUE(qar_ui_model::is_valid_widget_id(id)) << id;
  EXPECT_EQ(id.find('<'), std::string::npos);

  const std::string long_id = make_panel_id(RosEntityKind::Action, std::string(400, 'a'));
  EXPECT_TRUE(qar_ui_model::is_valid_widget_id(long_id));
  EXPECT_LE(long_id.size(), 128u);
}

// --- The document schema ----------------------------------------------------

TEST(ArDocumentSchemaTest, ReadOnlyTopicHasOnlyTheMessageSection)
{
  const auto schema = make_document_schema(topic_request(false));
  ASSERT_TRUE(schema);
  EXPECT_NE(schema->find_field(qar_rviz_streaming::ar_doc::kMessage), nullptr);
  EXPECT_EQ(schema->find_field(qar_rviz_streaming::ar_doc::kDraft), nullptr);
}

TEST(ArDocumentSchemaTest, WritableTopicAddsTheDraftSection)
{
  const auto schema = make_document_schema(topic_request(true));
  ASSERT_TRUE(schema);
  const auto * draft = schema->find_field(qar_rviz_streaming::ar_doc::kDraft);
  ASSERT_NE(draft, nullptr);
  ASSERT_TRUE(draft->message);
  EXPECT_EQ(draft->message->type_name, "geometry_msgs/msg/Twist");
}

TEST(ArDocumentSchemaTest, ActionCarriesGoalFeedbackResultAndAStatusString)
{
  const auto schema = make_document_schema(action_request());
  ASSERT_TRUE(schema);
  EXPECT_NE(schema->find_field(qar_rviz_streaming::ar_doc::kGoal), nullptr);
  EXPECT_NE(schema->find_field(qar_rviz_streaming::ar_doc::kFeedback), nullptr);
  EXPECT_NE(schema->find_field(qar_rviz_streaming::ar_doc::kResult), nullptr);
  const auto * status = schema->find_field(qar_rviz_streaming::ar_doc::kStatus);
  ASSERT_NE(status, nullptr);
  EXPECT_EQ(status->kind, FieldKind::String);
}

TEST(ArDocumentSchemaTest, OnlyTheStagedSectionsAreWritable)
{
  EXPECT_TRUE(qar_rviz_streaming::is_writable_document_section("draft"));
  EXPECT_TRUE(qar_rviz_streaming::is_writable_document_section("request"));
  EXPECT_TRUE(qar_rviz_streaming::is_writable_document_section("goal"));
  EXPECT_FALSE(qar_rviz_streaming::is_writable_document_section("msg"));
  EXPECT_FALSE(qar_rviz_streaming::is_writable_document_section("response"));
  EXPECT_FALSE(qar_rviz_streaming::is_writable_document_section("feedback"));
  EXPECT_FALSE(qar_rviz_streaming::is_writable_document_section("result"));
  EXPECT_FALSE(qar_rviz_streaming::is_writable_document_section("status"));
}

// --- Generation -------------------------------------------------------------

TEST(ArPanelGeneratorTest, ReadOnlyTopicPanelValidatesAgainstItsOwnSchema)
{
  const PanelGenerationResult result = PanelTemplateRegistry().generate(topic_request(false));
  ASSERT_TRUE(result.ok) << result.error;
  EXPECT_EQ(result.template_name, "generic-form");
  EXPECT_EQ(result.model.root.id, "topic._turtle1_cmd_vel");
  EXPECT_EQ(result.model.root.type, WidgetType::Panel);
  EXPECT_EQ(result.model.root.description, "geometry_msgs/msg/Twist");
  // Read-only means no way to command the robot from the headset.
  EXPECT_EQ(find_by_action(result.model.root, kPublish), nullptr);
  EXPECT_EQ(find_by_action(result.model.root, kSetField), nullptr);
}

TEST(ArPanelGeneratorTest, NestedNumericTripletBecomesAVector3)
{
  const PanelGenerationResult result = PanelTemplateRegistry().generate(topic_request(false));
  ASSERT_TRUE(result.ok) << result.error;
  const Widget * linear = result.model.find("topic._turtle1_cmd_vel.msg.linear");
  ASSERT_NE(linear, nullptr);
  EXPECT_EQ(linear->type, WidgetType::Vector3);
  EXPECT_EQ(linear->binding, "msg.linear");
  EXPECT_FALSE(linear->editable);
}

TEST(ArPanelGeneratorTest, WritableTopicGetsEditableDraftWidgetsAndAConfirmingPublish)
{
  const PanelGenerationResult result = PanelTemplateRegistry().generate(topic_request(true));
  ASSERT_TRUE(result.ok) << result.error;

  const Widget * draft = result.model.find("topic._turtle1_cmd_vel.draft.linear");
  ASSERT_NE(draft, nullptr);
  EXPECT_TRUE(draft->editable);
  EXPECT_EQ(draft->action, kSetField);

  const Widget * publish = find_by_action(result.model.root, kPublish);
  ASSERT_NE(publish, nullptr);
  EXPECT_EQ(publish->type, WidgetType::Button);
  EXPECT_TRUE(publish->confirm) << "publishing commands the robot; a ray must not fire it once";

  // The live section stays read-only even when the panel can publish.
  const Widget * live = result.model.find("topic._turtle1_cmd_vel.msg.linear");
  ASSERT_NE(live, nullptr);
  EXPECT_FALSE(live->editable);
}

TEST(ArPanelGeneratorTest, PrimitiveKindsChooseTheMatchingInput)
{
  PanelGenerationRequest request;
  request.entity = RosEntityRef{RosEntityKind::Topic, "/battery",
    "sensor_msgs/msg/BatteryState"};
  request.message = battery_type();
  request.writable = true;

  const PanelGenerationResult result = PanelTemplateRegistry().generate(request);
  ASSERT_TRUE(result.ok) << result.error;

  const Widget * voltage = result.model.find("topic._battery.draft.voltage");
  ASSERT_NE(voltage, nullptr);
  // A number is a slider with - and + buttons and no typed field.
  EXPECT_EQ(voltage->type, WidgetType::Slider);
  EXPECT_FALSE(voltage->typed_entry);
  EXPECT_FALSE(voltage->integer);
  EXPECT_EQ(voltage->unit, "V");

  const Widget * present = result.model.find("topic._battery.draft.present");
  ASSERT_NE(present, nullptr);
  EXPECT_EQ(present->type, WidgetType::Toggle);

  // A string that is not a frame name has no control: it is not on the page.
  EXPECT_EQ(result.model.find("topic._battery.draft.location"), nullptr);

  // An array is shown whole and never edited: which array is a chart and which
  // is a table is the semantic judgement the semantic templates own.
  const Widget * cells = result.model.find("topic._battery.draft.cell_voltage");
  ASSERT_NE(cells, nullptr);
  EXPECT_EQ(cells->type, WidgetType::JsonInspector);
  EXPECT_FALSE(cells->editable);
}

TEST(ArPanelGeneratorTest, ReadOnlySectionUsesValueDisplays)
{
  const PanelGenerationResult result = PanelTemplateRegistry().generate(service_request());
  ASSERT_TRUE(result.ok) << result.error;
  const Widget * response_name = result.model.find("service._spawn.response.name");
  ASSERT_NE(response_name, nullptr);
  EXPECT_EQ(response_name->type, WidgetType::ValueDisplay);
  EXPECT_FALSE(response_name->editable);
}

TEST(ArPanelGeneratorTest, ServicePanelHasARequestFormAndACallButton)
{
  const PanelGenerationResult result = PanelTemplateRegistry().generate(service_request());
  ASSERT_TRUE(result.ok) << result.error;

  const Widget * x = result.model.find("service._spawn.request.x");
  ASSERT_NE(x, nullptr);
  EXPECT_TRUE(x->editable);
  EXPECT_EQ(x->binding, "request.x");

  const Widget * call = find_by_action(result.model.root, kCall);
  ASSERT_NE(call, nullptr);
  EXPECT_EQ(call->type, WidgetType::Button);
  EXPECT_EQ(find_by_action(result.model.root, kPublish), nullptr);
}

TEST(ArPanelGeneratorTest, ActionPanelSendsCancelsAndShowsStatus)
{
  const PanelGenerationResult result = PanelTemplateRegistry().generate(action_request());
  ASSERT_TRUE(result.ok) << result.error;

  const Widget * order = result.model.find("action._fibonacci.goal.order");
  ASSERT_NE(order, nullptr);
  EXPECT_TRUE(order->integer);
  EXPECT_TRUE(order->editable);

  const Widget * send = find_by_action(result.model.root, kSendGoal);
  ASSERT_NE(send, nullptr);
  EXPECT_TRUE(send->confirm);

  const Widget * cancel = find_by_action(result.model.root, kCancelGoal);
  ASSERT_NE(cancel, nullptr);
  EXPECT_FALSE(cancel->confirm) << "cancel is the safe direction; it must fire on one press";

  const Widget * status = result.model.find("action._fibonacci.status");
  ASSERT_NE(status, nullptr);
  EXPECT_EQ(status->binding, "status");
}

TEST(ArPanelGeneratorTest, InitialDataIsTheSchemaDefault)
{
  const PanelGenerationResult result = PanelTemplateRegistry().generate(topic_request(true));
  ASSERT_TRUE(result.ok) << result.error;
  ASSERT_TRUE(result.model.initial_data.is_object());
  const qar_ui_model::UiValue * draft = result.model.initial_data.find("draft");
  ASSERT_NE(draft, nullptr);
  const qar_ui_model::UiValue * linear = draft->find("linear");
  ASSERT_NE(linear, nullptr);
  const qar_ui_model::UiValue * x = linear->find("x");
  ASSERT_NE(x, nullptr);
  EXPECT_TRUE(x->is_number());
}

TEST(ArPanelGeneratorTest, MetadataNamesTheEntityAndTheTemplate)
{
  const PanelGenerationResult result = PanelTemplateRegistry().generate(service_request());
  ASSERT_TRUE(result.ok) << result.error;
  ASSERT_TRUE(result.model.metadata.is_object());
  const auto * kind = result.model.metadata.find("entity_kind");
  ASSERT_NE(kind, nullptr);
  EXPECT_EQ(kind->as_string(), "service");
  const auto * tmpl = result.model.metadata.find("template");
  ASSERT_NE(tmpl, nullptr);
  EXPECT_EQ(tmpl->as_string(), "generic-form");
}

TEST(ArPanelGeneratorTest, AFatMessageIsCappedAndStillReachableAsRawJson)
{
  MessageDescriptionBuilder builder("test/msg/Fat");
  for (int i = 0; i < 40; ++i) {
    builder.field(
      FieldDescription::primitive("f" + std::to_string(i), FieldKind::Float64));
  }
  PanelGenerationRequest request;
  request.entity = RosEntityRef{RosEntityKind::Topic, "/fat", "test/msg/Fat"};
  request.message = builder.build();
  request.max_fields = 5;

  const PanelGenerationResult result = PanelTemplateRegistry().generate(request);
  ASSERT_TRUE(result.ok) << result.error;
  EXPECT_LT(count_widgets(result.model.root), 12u);
  const Widget * raw = result.model.find("topic._fat.msg.raw");
  ASSERT_NE(raw, nullptr) << "nothing may be silently dropped";
  EXPECT_EQ(raw->type, WidgetType::JsonInspector);
  EXPECT_EQ(raw->binding, "msg");
}

TEST(ArPanelGeneratorTest, DeepNestingFallsBackToAnInspectorRatherThanRecursingForever)
{
  MessageDescriptionPtr leaf = MessageDescriptionBuilder("test/msg/Leaf")
    .field(FieldDescription::primitive("value", FieldKind::Int32))
    .build();
  MessageDescriptionPtr level = leaf;
  for (int i = 0; i < 6; ++i) {
    level = MessageDescriptionBuilder("test/msg/Level" + std::to_string(i))
      .field(FieldDescription::nested("inner", level))
      .build();
  }
  PanelGenerationRequest request;
  request.entity = RosEntityRef{RosEntityKind::Topic, "/deep", "test/msg/Level5"};
  request.message = level;
  request.max_depth = 2;

  const PanelGenerationResult result = PanelTemplateRegistry().generate(request);
  ASSERT_TRUE(result.ok) << result.error;
  const Widget * inner = result.model.find("topic._deep.msg.inner.inner");
  ASSERT_NE(inner, nullptr);
  EXPECT_EQ(inner->type, WidgetType::JsonInspector);
}

// --- Refusals ---------------------------------------------------------------

TEST(ArPanelGeneratorTest, MissingDescriptionIsRefusedWithAReason)
{
  PanelGenerationRequest request;
  request.entity = RosEntityRef{RosEntityKind::Topic, "/nope", "pkg/msg/Nope"};
  const PanelGenerationResult result = PanelTemplateRegistry().generate(request);
  EXPECT_FALSE(result.ok);
  EXPECT_NE(result.error.find("/nope"), std::string::npos);
}

TEST(ArPanelGeneratorTest, UnnamedEntityIsRefused)
{
  PanelGenerationRequest request;
  request.message = twist_type();
  const PanelGenerationResult result = PanelTemplateRegistry().generate(request);
  EXPECT_FALSE(result.ok);
  EXPECT_FALSE(result.error.empty());
}

TEST(ArPanelGeneratorTest, AnEmptyMessageProducesNoPanel)
{
  PanelGenerationRequest request;
  request.entity = RosEntityRef{RosEntityKind::Topic, "/empty", "std_msgs/msg/Empty"};
  request.message = MessageDescriptionBuilder("std_msgs/msg/Empty").build();
  const PanelGenerationResult result = PanelTemplateRegistry().generate(request);
  EXPECT_FALSE(result.ok);
}

// std_msgs/msg/Empty as the ROS 2 introspection reports it: the one placeholder member that
// rosidl adds to a message without fields. The generic form never shows that member: the page
// is the Publish button and a line that says the message itself is the event.
TEST(ArPanelGeneratorTest, AnEmptyTopicPageIsAPublishButtonAndALabel)
{
  PanelGenerationRequest request;
  request.entity = RosEntityRef{RosEntityKind::Topic, "/trigger_empty", "std_msgs/msg/Empty"};
  request.message = MessageDescriptionBuilder("std_msgs/msg/Empty")
    .field(FieldDescription::primitive("structure_needs_at_least_one_member", FieldKind::UInt8))
    .build();
  request.writable = true;
  const PanelGenerationResult result = PanelTemplateRegistry().generate(request);
  ASSERT_TRUE(result.ok) << result.error;

  const Widget * publish = find_by_action(result.model.root, kPublish);
  ASSERT_NE(publish, nullptr);
  EXPECT_EQ(publish->type, WidgetType::Button);
  EXPECT_TRUE(publish->confirm);
  EXPECT_EQ(find_by_action(result.model.root, kSetField), nullptr);
  EXPECT_EQ(result.model.find("topic._trigger_empty.draft.structure_needs_at_least_one_member"),
    nullptr);
  const Widget * note = result.model.find("topic._trigger_empty.draft.none");
  ASSERT_NE(note, nullptr);
  EXPECT_EQ(note->type, WidgetType::Label);
  EXPECT_EQ(note->label, "No fields: the message itself is the event.");
  // The live side says the same instead of being "nothing to show".
  EXPECT_NE(result.model.find("topic._trigger_empty.msg.none"), nullptr);
}

// --- The semantic-template seam ---------------------------------------------

namespace
{

/// Exactly what a semantic template looks like: it claims a type and lays it
/// out its own way, reusing the action ids and the document sections.
class TwistJoystickTemplate : public IPanelTemplate
{
public:
  std::string name() const override { return "twist-joystick"; }

  int match(const PanelGenerationRequest & request) const override
  {
    return request.entity.type_name == "geometry_msgs/msg/Twist" ? 100 : 0;
  }

  bool build(
    const PanelGenerationRequest & request,
    const qar_ui_model::MessageDescription &,
    UiModel & out_model,
    std::string &) const override
  {
    const std::string id = make_panel_id(request.entity.kind, request.entity.name);
    out_model = UiModel{};
    out_model.root = qar_ui_model::widgets::panel(id, request.entity.name);
    out_model.root.add(qar_ui_model::widgets::vector3(id + ".v", "msg.linear", "Velocity"));
    return true;
  }
};

}  // namespace

TEST(ArPanelTemplateRegistryTest, ASpecificTemplateOutscoresTheGenericFallback)
{
  PanelTemplateRegistry registry;
  registry.add(std::make_shared<TwistJoystickTemplate>());

  const PanelGenerationResult twist = registry.generate(topic_request(false));
  ASSERT_TRUE(twist.ok) << twist.error;
  EXPECT_EQ(twist.template_name, "twist-joystick");

  // Anything it does not claim still gets the generic form.
  const PanelGenerationResult service = registry.generate(service_request());
  ASSERT_TRUE(service.ok) << service.error;
  EXPECT_EQ(service.template_name, "generic-form");
}

TEST(ArPanelTemplateRegistryTest, TheFallbackIsAlwaysAvailable)
{
  const PanelTemplateRegistry registry;
  const auto names = registry.template_names();
  ASSERT_EQ(names.size(), 1u);
  EXPECT_EQ(names.front(), "generic-form");
  EXPECT_NE(registry.select(topic_request(false)), nullptr);
}

TEST(ArPanelTemplateRegistryTest, ATemplateThatProducesAnInvalidModelIsCaughtHere)
{
  class BrokenTemplate : public IPanelTemplate
  {
public:
    std::string name() const override { return "broken"; }
    int match(const PanelGenerationRequest &) const override { return 50; }
    bool build(
      const PanelGenerationRequest &, const qar_ui_model::MessageDescription &,
      UiModel & out_model, std::string &) const override
    {
      out_model = UiModel{};
      out_model.root = qar_ui_model::widgets::panel("broken", "Broken");
      // Binds a field the document schema does not have.
      out_model.root.add(qar_ui_model::widgets::value("broken.x", "msg.nope", "Nope"));
      return true;
    }
  };

  PanelTemplateRegistry registry;
  registry.add(std::make_shared<BrokenTemplate>());
  const PanelGenerationResult result = registry.generate(topic_request(false));
  EXPECT_FALSE(result.ok);
  EXPECT_NE(result.error.find("broken.x"), std::string::npos) << result.error;
}

// --- Keyboard-free generic form ----------------------------------------------

namespace
{

MessageDescriptionPtr stamped_command_type()
{
  MessageDescriptionPtr time = MessageDescriptionBuilder("builtin_interfaces/msg/Time")
    .field(FieldDescription::primitive("sec", FieldKind::Int32))
    .field(FieldDescription::primitive("nanosec", FieldKind::UInt32))
    .build();
  MessageDescriptionPtr header = MessageDescriptionBuilder("std_msgs/msg/Header")
    .field(FieldDescription::nested("stamp", time))
    .field(FieldDescription::primitive("frame_id", FieldKind::String))
    .build();
  return MessageDescriptionBuilder("my_pkg/msg/Command")
         .field(FieldDescription::nested("header", header))
         .field(FieldDescription::primitive("child_frame_id", FieldKind::String))
         .field(FieldDescription::primitive("label", FieldKind::String))
         .field(FieldDescription::primitive("level", FieldKind::UInt8))
         .field(FieldDescription::primitive("gain", FieldKind::Float32))
         .field(FieldDescription::primitive("on", FieldKind::Bool))
         .field(FieldDescription::nested("offset", vector3_type()))
         .build();
}

PanelGenerationRequest command_request(bool writable)
{
  PanelGenerationRequest request;
  request.entity = RosEntityRef{RosEntityKind::Topic, "/command", "my_pkg/msg/Command"};
  request.message = stamped_command_type();
  request.writable = writable;
  return request;
}

}  // namespace

TEST(ArPanelGeneratorKeyboardFreeTest, TheGenericFormHasNoTextOrTypedNumberInAWritableSection)
{
  const PanelGenerationResult result = PanelTemplateRegistry().generate(command_request(true));
  ASSERT_TRUE(result.ok) << result.error;
  qar_ui_model::walk_widgets(
    result.model.root, [](const Widget & widget, const Widget *, std::size_t) {
      EXPECT_NE(widget.type, WidgetType::TextInput) << widget.id;
      EXPECT_NE(widget.type, WidgetType::NumberInput) << widget.id;
      return qar_ui_model::WalkControl::Continue;
    });

  const Widget * level = result.model.find("topic._command.draft.level");
  ASSERT_NE(level, nullptr);
  EXPECT_EQ(level->type, WidgetType::Slider);
  EXPECT_TRUE(level->integer);
  EXPECT_DOUBLE_EQ(*level->min, 0.0);
  EXPECT_DOUBLE_EQ(*level->max, 255.0);
  const Widget * gain = result.model.find("topic._command.draft.gain");
  ASSERT_NE(gain, nullptr);
  EXPECT_DOUBLE_EQ(*gain->step, 0.1);
  EXPECT_EQ(result.model.find("topic._command.draft.on")->type, WidgetType::Toggle);
  // A string that is not a frame has no control and is not on the page.
  EXPECT_EQ(result.model.find("topic._command.draft.label"), nullptr);

  const Widget * offset = result.model.find("topic._command.draft.offset");
  ASSERT_NE(offset, nullptr);
  EXPECT_EQ(offset->type, WidgetType::Vector3);
  EXPECT_TRUE(offset->slider_components);
  EXPECT_FALSE(offset->typed_entry);
}

TEST(ArPanelGeneratorKeyboardFreeTest, AFrameIdBecomesAListPickerAndTheStampIsNotShown)
{
  const PanelGenerationResult result = PanelTemplateRegistry().generate(command_request(true));
  ASSERT_TRUE(result.ok) << result.error;
  const Widget * frame = result.model.find("topic._command.draft.header.frame_id");
  ASSERT_NE(frame, nullptr);
  EXPECT_EQ(frame->type, WidgetType::ListPicker);
  EXPECT_EQ(frame->binding, "draft.header.frame_id");
  EXPECT_EQ(frame->options_binding, "options.frames");
  EXPECT_EQ(frame->action, kSetField);
  const Widget * child = result.model.find("topic._command.draft.child_frame_id");
  ASSERT_NE(child, nullptr);
  EXPECT_EQ(child->type, WidgetType::ListPicker);
  EXPECT_EQ(result.model.find("topic._command.draft.header.stamp.sec"), nullptr);
  // What arrived keeps its stamp and its frame as values.
  EXPECT_NE(result.model.find("topic._command.msg.header.stamp.sec"), nullptr);
  EXPECT_EQ(
    result.model.find("topic._command.msg.header.frame_id")->type, WidgetType::ValueDisplay);
}

TEST(ArPanelGeneratorKeyboardFreeTest, TheOptionsSectionIsAddedForAFrameFieldAndIsNotWritable)
{
  const PanelGenerationRequest writable = command_request(true);
  const qar_ui_model::MessageDescriptionPtr schema = make_document_schema(writable);
  const FieldDescription * options = schema->find_field(qar_rviz_streaming::ar_doc::kOptions);
  ASSERT_NE(options, nullptr);
  ASSERT_TRUE(options->message);
  const FieldDescription * frames = options->message->find_field("frames");
  ASSERT_NE(frames, nullptr);
  EXPECT_TRUE(frames->is_array());
  EXPECT_EQ(frames->kind, FieldKind::String);
  EXPECT_FALSE(qar_rviz_streaming::is_writable_document_section(
      qar_rviz_streaming::ar_doc::kOptions));

  // A read-only page and a message without a frame have no such section.
  EXPECT_EQ(make_document_schema(command_request(false))->find_field("options"), nullptr);
  PanelGenerationRequest twist;
  twist.entity = RosEntityRef{RosEntityKind::Topic, "/cmd_vel", "geometry_msgs/msg/Twist"};
  twist.message = twist_type();
  twist.writable = true;
  EXPECT_EQ(make_document_schema(twist)->find_field("options"), nullptr);
}

TEST(ArPanelGeneratorKeyboardFreeTest, ThePlaceholderMemberIsNeverShown)
{
  MessageDescriptionPtr empty = MessageDescriptionBuilder("std_srvs/srv/Empty_Request")
    .field(FieldDescription::primitive("structure_needs_at_least_one_member", FieldKind::UInt8))
    .build();
  EXPECT_TRUE(qar_rviz_streaming::is_placeholder_message(*empty));
  EXPECT_FALSE(qar_rviz_streaming::is_placeholder_message(*twist_type()));

  PanelGenerationRequest request;
  request.entity = RosEntityRef{RosEntityKind::Service, "/clear", "std_srvs/srv/Empty"};
  request.service.type_name = "std_srvs/srv/Empty";
  request.service.request = empty;
  request.service.response = empty;
  const PanelGenerationResult result = PanelTemplateRegistry().generate(request);
  ASSERT_TRUE(result.ok) << result.error;
  qar_ui_model::walk_widgets(
    result.model.root, [](const Widget & widget, const Widget *, std::size_t) {
      EXPECT_EQ(widget.binding.find("structure_needs_at_least_one_member"), std::string::npos)
        << widget.id;
      return qar_ui_model::WalkControl::Continue;
    });
  EXPECT_NE(find_by_action(result.model.root, kCall), nullptr);
}

TEST(ArPanelGeneratorKeyboardFreeTest, TheNumberSpecFollowsTheKindAndAnOwnRange)
{
  using qar_rviz_streaming::keyboard_free_number_spec;
  EXPECT_DOUBLE_EQ(keyboard_free_number_spec(FieldKind::Int8).min, -128.0);
  EXPECT_DOUBLE_EQ(keyboard_free_number_spec(FieldKind::Int8).max, 127.0);
  EXPECT_DOUBLE_EQ(keyboard_free_number_spec(FieldKind::Byte).max, 255.0);
  EXPECT_DOUBLE_EQ(keyboard_free_number_spec(FieldKind::Int16).min, -1000.0);
  EXPECT_DOUBLE_EQ(keyboard_free_number_spec(FieldKind::UInt32).min, 0.0);
  EXPECT_TRUE(keyboard_free_number_spec(FieldKind::Int64).integer);
  const auto floating = keyboard_free_number_spec(FieldKind::Float64);
  EXPECT_FALSE(floating.integer);
  EXPECT_DOUBLE_EQ(floating.min, -100.0);
  EXPECT_DOUBLE_EQ(floating.step, 0.1);
  EXPECT_EQ(floating.precision, 2);

  // The field's own documented range wins; a small range gets a finer step, a huge one a
  // coarser step so that a slider has at most 4000 stops.
  const auto small = keyboard_free_number_spec(
    FieldDescription::primitive("ratio", FieldKind::Float64).with_range(0.0, 1.0));
  EXPECT_DOUBLE_EQ(small.max, 1.0);
  EXPECT_DOUBLE_EQ(small.step, 0.01);
  const auto wide = keyboard_free_number_spec(
    FieldDescription::primitive("count", FieldKind::UInt32).with_range(0.0, 100000.0));
  EXPECT_LE((wide.max - wide.min) / wide.step, qar_rviz_streaming::kMaxSliderSteps);
  const auto stepped = keyboard_free_number_spec(
    FieldDescription::primitive("x", FieldKind::Float64).with_range(-2.5, 2.5).with_step(0.5));
  EXPECT_DOUBLE_EQ(stepped.step, 0.5);

  EXPECT_TRUE(qar_rviz_streaming::is_frame_field_name("frame_id"));
  EXPECT_TRUE(qar_rviz_streaming::is_frame_field_name("child_frame_id"));
  EXPECT_TRUE(qar_rviz_streaming::is_frame_field_name("body_frame_id"));
  EXPECT_FALSE(qar_rviz_streaming::is_frame_field_name("xframe_id"));
  EXPECT_FALSE(qar_rviz_streaming::is_frame_field_name("frame"));
}

namespace
{

PanelGenerationRequest
row_request(
  RosEntityKind kind, const char * name, const char * type, MessageDescriptionPtr description,
  bool writable = true)
{
  PanelGenerationRequest request;
  request.entity = RosEntityRef{kind, name, type};
  request.writable = writable;
  switch (kind) {
    case RosEntityKind::Topic:
      request.message = description;
      break;
    case RosEntityKind::Service:
      request.service.type_name = type;
      request.service.request = description;
      request.service.response = MessageDescriptionBuilder("test/srv/S_Response")
        .field(FieldDescription::primitive("success", FieldKind::Bool))
        .build();
      break;
    case RosEntityKind::Action:
      request.action.type_name = type;
      request.action.goal = description;
      break;
  }
  return request;
}

}  // namespace

TEST(ArPanelGeneratorHintsTest, TheJoyFeedbackPageHasChipsAnIdAndAnIntensityFromZeroToOne)
{
  const auto joy = MessageDescriptionBuilder("sensor_msgs/msg/JoyFeedback")
    .field(FieldDescription::primitive("type", FieldKind::UInt8))
    .field(FieldDescription::primitive("id", FieldKind::UInt8))
    .field(FieldDescription::primitive("intensity", FieldKind::Float32))
    .build();
  const PanelGenerationResult result = PanelTemplateRegistry().generate(
    row_request(RosEntityKind::Topic, "/joy/set_feedback", "sensor_msgs/msg/JoyFeedback", joy));
  ASSERT_TRUE(result.ok) << result.error;

  const Widget * type = result.model.find("topic._joy_set_feedback.draft.type");
  ASSERT_NE(type, nullptr);
  EXPECT_EQ(type->type, WidgetType::Choice);
  ASSERT_EQ(type->choices.size(), 3u);
  EXPECT_EQ(type->choices[0].label, "LED");
  EXPECT_EQ(type->choices[0].value, qar_ui_model::UiValue(0));
  EXPECT_EQ(type->choices[1].label, "Rumble");
  EXPECT_EQ(type->choices[2].label, "Buzzer");
  EXPECT_EQ(type->choices[2].value, qar_ui_model::UiValue(2));
  EXPECT_TRUE(type->editable);
  EXPECT_EQ(type->action, kSetField);

  const Widget * id = result.model.find("topic._joy_set_feedback.draft.id");
  ASSERT_NE(id, nullptr);
  EXPECT_EQ(id->type, WidgetType::Slider);
  EXPECT_TRUE(id->integer);
  EXPECT_DOUBLE_EQ(*id->min, 0.0);
  EXPECT_DOUBLE_EQ(*id->max, 15.0);
  EXPECT_DOUBLE_EQ(*id->step, 1.0);

  const Widget * intensity = result.model.find("topic._joy_set_feedback.draft.intensity");
  ASSERT_NE(intensity, nullptr);
  EXPECT_EQ(intensity->type, WidgetType::Slider);
  EXPECT_FALSE(intensity->integer);
  EXPECT_DOUBLE_EQ(*intensity->min, 0.0);
  EXPECT_DOUBLE_EQ(*intensity->max, 1.0);
  EXPECT_DOUBLE_EQ(*intensity->step, 0.05);
  EXPECT_GE(intensity->precision.value_or(0), 2);

  // The latest message above it stays a read-only readout.
  EXPECT_EQ(result.model.find("topic._joy_set_feedback.msg.type")->type, WidgetType::ValueDisplay);
}

TEST(ArPanelGeneratorHintsTest, TheChangeStateTransitionIsADropDownOfTheFiveTransitions)
{
  const auto transition = MessageDescriptionBuilder("lifecycle_msgs/msg/Transition")
    .field(FieldDescription::primitive("id", FieldKind::UInt8))
    .field(FieldDescription::primitive("label", FieldKind::String))
    .build();
  const auto request = MessageDescriptionBuilder("lifecycle_msgs/srv/ChangeState_Request")
    .field(FieldDescription::nested("transition", transition))
    .build();
  const PanelGenerationResult result = PanelTemplateRegistry().generate(
    row_request(
      RosEntityKind::Service, "/node/change_state", "lifecycle_msgs/srv/ChangeState", request));
  ASSERT_TRUE(result.ok) << result.error;
  const Widget * id = result.model.find("service._node_change_state.request.transition.id");
  ASSERT_NE(id, nullptr);
  EXPECT_EQ(id->type, WidgetType::Choice);
  ASSERT_EQ(id->choices.size(), 5u);
  EXPECT_EQ(id->choices[0].label, "Configure");
  EXPECT_EQ(id->choices[0].value, qar_ui_model::UiValue(1));
  EXPECT_EQ(id->choices[1].label, "Clean up");
  EXPECT_EQ(id->choices[4].label, "Shut down");
  EXPECT_EQ(id->choices[4].value, qar_ui_model::UiValue(5));
  // The label has no control: the id selects the transition.
  EXPECT_EQ(result.model.find("service._node_change_state.request.transition.label"), nullptr);
  // A type that no row names has no hint: the same field is a plain slider.
  const PanelGenerationResult other = PanelTemplateRegistry().generate(
    row_request(RosEntityKind::Service, "/node/other", "my_robot/srv/Other", request));
  ASSERT_TRUE(other.ok) << other.error;
  EXPECT_EQ(
    other.model.find("service._node_other.request.transition.id")->type, WidgetType::Slider);
}

TEST(ArPanelGeneratorHintsTest, AGenericVectorIsAPositionAndATwistKeepsTheLimitsOfAGroundRobot)
{
  const PanelGenerationResult twist = PanelTemplateRegistry().generate(topic_request(true));
  ASSERT_TRUE(twist.ok) << twist.error;
  const Widget * linear = twist.model.find("topic._turtle1_cmd_vel.draft.linear");
  const Widget * angular = twist.model.find("topic._turtle1_cmd_vel.draft.angular");
  ASSERT_NE(linear, nullptr);
  ASSERT_NE(angular, nullptr);
  EXPECT_DOUBLE_EQ(*linear->max, 0.5);
  EXPECT_DOUBLE_EQ(*linear->min, -0.5);
  EXPECT_DOUBLE_EQ(*angular->max, 1.0);

  const auto holder = MessageDescriptionBuilder("my_robot/msg/Offset")
    .field(FieldDescription::nested("offset", vector3_type()))
    .build();
  const PanelGenerationResult offset = PanelTemplateRegistry().generate(
    row_request(RosEntityKind::Topic, "/offset", "my_robot/msg/Offset", holder));
  ASSERT_TRUE(offset.ok) << offset.error;
  const Widget * vector = offset.model.find("topic._offset.draft.offset");
  ASSERT_NE(vector, nullptr);
  EXPECT_DOUBLE_EQ(*vector->min, -20.0);
  EXPECT_DOUBLE_EQ(*vector->max, 20.0);
  EXPECT_DOUBLE_EQ(*vector->step, 0.05);
}
