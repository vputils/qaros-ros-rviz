// Copyright 2026 QuaternAR
// SPDX-License-Identifier: MIT
//
// The widget model is a fat struct kept honest by validate(): every rule a
// generated UI can break is pinned here, with and without a schema, plus the
// JSON shape the page runtime reads.

#include <gtest/gtest.h>

#include <cmath>
#include <string>
#include <utility>
#include <vector>

#include "qar_ui_model/json.hpp"
#include "qar_ui_model/type_description.hpp"
#include "qar_ui_model/ui_model.hpp"

using namespace qar_ui_model;  // NOLINT(build/namespaces): test readability

namespace
{

MessageDescriptionPtr
twist_type()
{
  auto vector3 = MessageDescriptionBuilder("geometry_msgs/msg/Vector3")
    .field(FieldDescription::primitive("x", FieldKind::Float64))
    .field(FieldDescription::primitive("y", FieldKind::Float64))
    .field(FieldDescription::primitive("z", FieldKind::Float64))
    .build();
  return MessageDescriptionBuilder("geometry_msgs/msg/Twist")
         .field(FieldDescription::nested("linear", vector3))
         .field(FieldDescription::nested("angular", vector3))
         .build();
}

// A composite root: what a panel aggregating several topics binds against.
MessageDescriptionPtr
robot_root()
{
  auto quaternion = MessageDescriptionBuilder("geometry_msgs/msg/Quaternion")
    .field(FieldDescription::primitive("x", FieldKind::Float64))
    .field(FieldDescription::primitive("y", FieldKind::Float64))
    .field(FieldDescription::primitive("z", FieldKind::Float64))
    .field(FieldDescription::primitive("w", FieldKind::Float64))
    .build();
  auto battery = MessageDescriptionBuilder("sensor_msgs/msg/BatteryState")
    .field(FieldDescription::primitive("percentage", FieldKind::Float32))
    .field(FieldDescription::primitive("present", FieldKind::Bool))
    .field(FieldDescription::primitive("location", FieldKind::String))
    .field(FieldDescription::primitive("power_supply_status", FieldKind::UInt8))
    .field(FieldDescription::primitive("cell_voltage", FieldKind::Float32).unbounded_array())
    .build();
  auto status = MessageDescriptionBuilder("diagnostic_msgs/msg/DiagnosticStatus")
    .field(FieldDescription::primitive("level", FieldKind::Byte))
    .field(FieldDescription::primitive("name", FieldKind::String))
    .field(FieldDescription::primitive("message", FieldKind::String))
    .build();
  return MessageDescriptionBuilder("qar/panel/RobotRoot")
         .field(FieldDescription::nested("cmd_vel", twist_type()))
         .field(FieldDescription::nested("battery", battery))
         .field(FieldDescription::nested("orientation", quaternion))
         .field(FieldDescription::nested("diagnostics", status).unbounded_array())
         .field(FieldDescription::primitive("image_url", FieldKind::String))
         .build();
}

UiModel
robot_model()
{
  UiModel model;
  model.root = widgets::panel("robot", "Robot").with_description("/robot namespace")
    .add(widgets::section("drive", "Drive")
      .add(widgets::row("drive_row")
        .add(widgets::slider("speed", "cmd_vel.linear.x", "Speed", -1.0, 1.0)
          .with_step(0.1).with_unit("m/s").with_action("publish:/cmd_vel"))
        .add(widgets::number("turn", "cmd_vel.angular.z", "Turn").with_range(-2.0, 2.0)
          .with_step(0.1).with_action("publish:/cmd_vel")))
      .add(widgets::vector3("lin", "cmd_vel.linear", "Linear").with_editable(false))
      .add(widgets::button("stop", "STOP", "call:/emergency_stop").with_confirm()))
    .add(widgets::section("power", "Power")
      .add(widgets::gauge("soc", "battery.percentage", "Charge", 0.0, 1.0)
        .with_rule(StatusRule{UiValue(), std::nullopt, 0.2, StatusLevel::Error, "Low"})
        .with_rule(StatusRule{UiValue(), 0.2, std::nullopt, StatusLevel::Ok, ""}))
      .add(widgets::toggle("present", "battery.present", "Present").with_editable(false))
      .add(widgets::choice("psu", "battery.power_supply_status", "Supply",
        {{"Unknown", 0}, {"Charging", 1}, {"Discharging", 2}}))
      .add(widgets::text_input("loc", "battery.location", "Location").with_action("set"))
      .add(widgets::time_series("cells", "battery.cell_voltage[0]", "Cell 0"))
      .add(widgets::status_light("diag", "diagnostics[0].level", "Diagnostics")
        .with_rule(StatusRule{UiValue(0), std::nullopt, std::nullopt, StatusLevel::Ok, "OK"})
        .with_rule(StatusRule{UiValue(2), std::nullopt, std::nullopt, StatusLevel::Error, "ERROR"})))
    .add(widgets::section("pose", "Pose")
      .add(widgets::quaternion("q", "orientation", "Orientation"))
      .add(widgets::table("diags", "diagnostics", "All diagnostics",
        {{"Level", "level", "", 0}, {"Name", "name", "", std::nullopt}}))
      .add(widgets::image("cam", "image_url", "Camera"))
      .add(widgets::value("named", "diagnostics[1].message", "Second message"))
      .add(widgets::label("note", "Values update live"))
      .add(widgets::json_inspector("raw")));
  model.metadata = UiValue::object().set("generator", "test");
  return model;
}

std::vector<std::string>
messages(const std::vector<UiProblem> & problems, ProblemSeverity severity)
{
  std::vector<std::string> out;
  for (const UiProblem & p : problems) {
    if (p.severity == severity) {
      out.push_back(p.widget_id + ": " + p.message);
    }
  }
  return out;
}

bool
has_error(const std::vector<UiProblem> & problems, const std::string & id, const std::string & fragment)
{
  for (const UiProblem & p : problems) {
    if (p.severity == ProblemSeverity::Error && p.widget_id == id &&
      p.message.find(fragment) != std::string::npos)
    {
      return true;
    }
  }
  return false;
}

bool
has_warning(const std::vector<UiProblem> & problems, const std::string & id, const std::string & fragment)
{
  for (const UiProblem & p : problems) {
    if (p.severity == ProblemSeverity::Warning && p.widget_id == id &&
      p.message.find(fragment) != std::string::npos)
    {
      return true;
    }
  }
  return false;
}

}  // namespace

TEST(WidgetType, NamesRoundTrip)
{
  const WidgetType all[] = {
    WidgetType::Panel, WidgetType::Section, WidgetType::Row, WidgetType::Column, WidgetType::Label,
    WidgetType::ValueDisplay, WidgetType::NumberInput, WidgetType::TextInput, WidgetType::Toggle,
    WidgetType::Slider, WidgetType::Choice, WidgetType::Button, WidgetType::Vector3,
    WidgetType::Quaternion, WidgetType::Table, WidgetType::Gauge, WidgetType::StatusLight,
    WidgetType::TimeSeries, WidgetType::Image, WidgetType::JsonInspector, WidgetType::Animation};
  for (WidgetType type : all) {
    WidgetType back = WidgetType::Label;
    ASSERT_TRUE(widget_type_from_string(to_string(type), back)) << to_string(type);
    EXPECT_EQ(back, type);
  }
  WidgetType none = WidgetType::Label;
  EXPECT_FALSE(widget_type_from_string("dropdown", none));
  EXPECT_STREQ(to_string(WidgetType::StatusLight), "status");
  EXPECT_STREQ(to_string(WidgetType::TimeSeries), "chart");
  EXPECT_STREQ(to_string(WidgetType::JsonInspector), "json");
}

TEST(WidgetType, Predicates)
{
  EXPECT_TRUE(is_container(WidgetType::Panel));
  EXPECT_TRUE(is_container(WidgetType::Row));
  EXPECT_FALSE(is_container(WidgetType::Table));
  EXPECT_TRUE(is_input(WidgetType::Slider));
  EXPECT_TRUE(is_input(WidgetType::Quaternion));
  EXPECT_FALSE(is_input(WidgetType::Button));
  EXPECT_FALSE(is_input(WidgetType::Gauge));
  EXPECT_TRUE(is_bindable(WidgetType::Button));
  EXPECT_TRUE(is_bindable(WidgetType::JsonInspector));
  EXPECT_FALSE(is_bindable(WidgetType::Label));
  EXPECT_FALSE(is_bindable(WidgetType::Section));
  EXPECT_FALSE(is_bindable(WidgetType::Animation));
  EXPECT_FALSE(is_container(WidgetType::Animation));
  EXPECT_FALSE(is_input(WidgetType::Animation));
}

TEST(Widget, FactoriesSetEditableForInputsOnly)
{
  EXPECT_TRUE(widgets::number("n", "a").editable);
  EXPECT_TRUE(widgets::toggle("t", "a").editable);
  EXPECT_TRUE(widgets::vector3("v", "a").editable);
  EXPECT_FALSE(widgets::value("d", "a").editable);
  EXPECT_FALSE(widgets::button("b", "Go", "act").editable);
  EXPECT_FALSE(widgets::gauge("g", "a", "G", 0, 1).editable);
  EXPECT_EQ(widgets::slider("s", "a", "S", 0, 10).min, 0.0);
  EXPECT_EQ(widgets::slider("s", "a", "S", 0, 10).max, 10.0);
  EXPECT_EQ(widgets::button("b", "Go", "act").action, "act");
  EXPECT_EQ(widgets::choice("c", "a", "C", {{"x", 1}}).choices.size(), 1u);
  EXPECT_EQ(widgets::table("t", "a", "T", {{"H", "p", "", std::nullopt}}).columns.size(), 1u);
}

TEST(Widget, DisplayLabelFallbacks)
{
  EXPECT_EQ(widgets::value("id", "pose.linear_velocity").display_label(), "Linear velocity");
  EXPECT_EQ(widgets::value("id", "ranges[2]").display_label(), "Ranges");
  EXPECT_EQ(widgets::value("some_id", "").display_label(), "some_id");
  EXPECT_EQ(widgets::value("id", "x", "Given").display_label(), "Given");
}

TEST(WidgetIds, Rules)
{
  EXPECT_TRUE(is_valid_widget_id("a"));
  EXPECT_TRUE(is_valid_widget_id("_x.y-z9"));
  EXPECT_FALSE(is_valid_widget_id(""));
  EXPECT_FALSE(is_valid_widget_id("9a"));
  EXPECT_FALSE(is_valid_widget_id("a b"));
  EXPECT_FALSE(is_valid_widget_id("a\"b"));
  EXPECT_FALSE(is_valid_widget_id("a<b"));
  EXPECT_FALSE(is_valid_widget_id("a/b"));
  EXPECT_FALSE(is_valid_widget_id(std::string(129, 'a')));
  EXPECT_TRUE(is_valid_widget_id(std::string(128, 'a')));
}

TEST(UiModel, FindAndWalk)
{
  UiModel model = robot_model();
  ASSERT_NE(model.find("speed"), nullptr);
  EXPECT_EQ(model.find("speed")->type, WidgetType::Slider);
  EXPECT_EQ(model.find("nope"), nullptr);
  model.find("speed")->label = "Velocity";
  EXPECT_EQ(static_cast<const UiModel &>(model).find("speed")->label, "Velocity");

  std::vector<std::string> order;
  std::size_t max_depth = 0;
  walk_widgets(model.root, [&](const Widget & w, const Widget * parent, std::size_t depth) {
    order.push_back(w.id);
    max_depth = depth > max_depth ? depth : max_depth;
    if (w.id == "robot") {
      EXPECT_EQ(parent, nullptr);
    } else {
      EXPECT_NE(parent, nullptr);
    }
    return WalkControl::Continue;
  });
  ASSERT_GE(order.size(), 5u);
  EXPECT_EQ(order[0], "robot");
  EXPECT_EQ(order[1], "drive");
  EXPECT_EQ(order[2], "drive_row");
  EXPECT_EQ(order[3], "speed");
  EXPECT_EQ(max_depth, 3u);

  std::vector<std::string> skipped;
  walk_widgets(model.root, [&](const Widget & w, const Widget *, std::size_t) {
    skipped.push_back(w.id);
    return w.id == "drive" ? WalkControl::SkipChildren : WalkControl::Continue;
  });
  EXPECT_EQ(skipped[1], "drive");
  EXPECT_EQ(skipped[2], "power");
}

TEST(Validate, TheReferenceModelIsValidWithAndWithoutSchema)
{
  const UiModel model = robot_model();
  const std::vector<UiProblem> without = validate(model);
  EXPECT_TRUE(is_valid(without)) << messages(without, ProblemSeverity::Error).size();
  const MessageDescriptionPtr schema = robot_root();
  const std::vector<UiProblem> with = validate(model, schema.get());
  for (const std::string & m : messages(with, ProblemSeverity::Error)) {
    ADD_FAILURE() << m;
  }
  EXPECT_TRUE(is_valid(with));
  // The toggle is read-only, so no "editable without action" warning for it; the
  // number input has an action. Only the editable quaternion lacks an action.
  EXPECT_TRUE(has_warning(with, "q", "no action"));
  EXPECT_FALSE(has_warning(with, "present", "no action"));
}

TEST(Validate, DuplicateAndInvalidIds)
{
  UiModel model;
  model.root = widgets::panel("p", "P")
    .add(widgets::value("dup", "a"))
    .add(widgets::value("dup", "b"))
    .add(widgets::value("bad id", "c"))
    .add(widgets::value("", "d"));
  const std::vector<UiProblem> problems = validate(model);
  EXPECT_FALSE(is_valid(problems));
  EXPECT_TRUE(has_error(problems, "dup", "duplicate widget id"));
  EXPECT_TRUE(has_error(problems, "bad id", "invalid widget id"));
  EXPECT_TRUE(has_error(problems, "", "invalid widget id"));
}

TEST(Validate, StructuralRules)
{
  UiModel model;
  model.root = widgets::section("s", "not a panel")
    .add(widgets::panel("inner", "nested panel"))
    .add(widgets::value("leaf", "a").add(widgets::label("child", "x")))
    .add(widgets::row("bound_row").with_binding("a"))
    .add(widgets::value("edit", "a").with_editable(true))
    .add(widgets::label("empty", ""))
    .add(widgets::value("range", "a").with_range(2.0, 1.0).with_step(0.0).with_precision(20))
    .add(widgets::value("confirm", "a").with_confirm());
  model.metadata = UiValue(5);
  model.initial_data = UiValue::array();
  const std::vector<UiProblem> problems = validate(model);
  EXPECT_TRUE(has_error(problems, "s", "root widget must be a panel"));
  EXPECT_TRUE(has_error(problems, "inner", "only be the root"));
  EXPECT_TRUE(has_error(problems, "leaf", "cannot have children"));
  EXPECT_TRUE(has_error(problems, "bound_row", "cannot have a binding"));
  EXPECT_TRUE(has_error(problems, "edit", "cannot be editable"));
  EXPECT_TRUE(has_warning(problems, "empty", "no text"));
  EXPECT_TRUE(has_error(problems, "range", "min is greater than max"));
  EXPECT_TRUE(has_error(problems, "range", "step must be positive"));
  EXPECT_TRUE(has_error(problems, "range", "precision"));
  EXPECT_TRUE(has_warning(problems, "confirm", "only honoured by buttons"));
  EXPECT_TRUE(has_error(problems, "", "metadata must be an object"));
  EXPECT_TRUE(has_error(problems, "", "initial_data must be an object"));
}

TEST(Validate, BindingRules)
{
  UiModel model;
  model.root = widgets::panel("p", "P")
    .add(widgets::value("nobind", ""))
    .add(widgets::value("badbind", "a..b"))
    .add(widgets::button("nobind_button", "Go", "act"))
    .add(widgets::json_inspector("root_json"))
    .add(widgets::toggle("ok", "flag"));
  const std::vector<UiProblem> problems = validate(model);
  EXPECT_TRUE(has_error(problems, "nobind", "requires a binding"));
  EXPECT_TRUE(has_error(problems, "badbind", "invalid binding"));
  EXPECT_FALSE(has_error(problems, "nobind_button", "binding"));
  EXPECT_FALSE(has_error(problems, "root_json", "binding"));
  EXPECT_TRUE(has_warning(problems, "ok", "no action"));
}

TEST(Validate, TypeSpecificRules)
{
  UiModel model;
  Widget slider = widgets::number("slider", "a");
  slider.type = WidgetType::Slider;  // a slider with no range
  Widget gauge = widgets::value("gauge", "a");
  gauge.type = WidgetType::Gauge;
  Widget v3 = widgets::vector3("v3", "a");
  v3.components = {"x", "y"};
  Widget v3bad = widgets::vector3("v3bad", "a");
  v3bad.components = {"x", "y.z", "w"};
  Widget chart = widgets::time_series("chart", "a");
  chart.window_seconds = 0.0;
  chart.max_points = 1;
  model.root = widgets::panel("p", "P")
    .add(widgets::button("nobutton", "Go", ""))
    .add(slider)
    .add(gauge)
    .add(widgets::choice("nochoice", "a", "C", {}))
    .add(widgets::choice("dupchoice", "a", "C", {{"A", 1}, {"", 1}, {"C", UiValue::array()}}))
    .add(widgets::table("nocols", "a", "T", {}))
    .add(widgets::table("badcol", "a", "T", {{"H", "x..y", "", 99}}))
    .add(v3)
    .add(v3bad)
    .add(chart)
    .add(widgets::status_light("rules", "a")
      .with_rule(StatusRule{UiValue(), std::nullopt, std::nullopt, StatusLevel::Ok, ""})
      .with_rule(StatusRule{UiValue(), 5.0, 1.0, StatusLevel::Ok, ""}));
  const std::vector<UiProblem> problems = validate(model);
  EXPECT_TRUE(has_error(problems, "nobutton", "requires an action"));
  EXPECT_TRUE(has_error(problems, "slider", "requires min and max"));
  EXPECT_TRUE(has_error(problems, "gauge", "requires min and max"));
  EXPECT_TRUE(has_error(problems, "nochoice", "at least one option"));
  EXPECT_TRUE(has_warning(problems, "dupchoice", "has no label"));
  EXPECT_TRUE(has_error(problems, "dupchoice", "same value"));
  EXPECT_TRUE(has_error(problems, "dupchoice", "must be a scalar"));
  EXPECT_TRUE(has_error(problems, "nocols", "at least one column"));
  EXPECT_TRUE(has_error(problems, "badcol", "column 0"));
  EXPECT_TRUE(has_error(problems, "badcol", "precision"));
  EXPECT_TRUE(has_error(problems, "v3", "exactly three"));
  EXPECT_TRUE(has_error(problems, "v3bad", "not a field name"));
  EXPECT_TRUE(has_error(problems, "chart", "window_seconds"));
  EXPECT_TRUE(has_error(problems, "chart", "max_points"));
  EXPECT_TRUE(has_warning(problems, "rules", "matches everything"));
  EXPECT_TRUE(has_error(problems, "rules", "rule 1"));
}

TEST(Validate, SchemaAwareBindingChecks)
{
  const MessageDescriptionPtr schema = robot_root();
  UiModel model;
  Widget int_on_float = widgets::number("intfloat", "cmd_vel.linear.x").with_integer().with_range(-1e12, 1e12);
  model.root = widgets::panel("p", "P")
    .add(widgets::value("missing", "battery.voltage"))
    .add(widgets::toggle("toggle_num", "battery.percentage"))
    .add(widgets::slider("slider_str", "battery.location", "S", 0, 1))
    .add(widgets::text_input("text_num", "battery.percentage"))
    .add(widgets::image("img_num", "battery.percentage"))
    .add(widgets::value("value_msg", "cmd_vel"))
    .add(widgets::value("value_arr", "battery.cell_voltage"))
    .add(widgets::vector3("v3_scalar", "battery.percentage"))
    .add(widgets::vector3("v3_partial", "battery"))
    .add(widgets::quaternion("q_v3", "cmd_vel.linear"))
    .add(widgets::table("table_scalar", "battery.percentage", "T", {{"H", "", "", std::nullopt}}))
    .add(widgets::table("table_badcol", "diagnostics", "T", {{"H", "nope", "", std::nullopt}, {"H2", "", "", std::nullopt}}))
    .add(widgets::table("table_scalar_rows", "battery.cell_voltage", "T", {{"H", "x", "", std::nullopt}}))
    .add(widgets::table("table_ok", "battery.cell_voltage", "T", {{"V", "", "V", 2}}))
    .add(widgets::gauge("gauge_str", "battery.location", "G", 0, 1))
    .add(widgets::status_light("status_msg", "cmd_vel"))
    .add(widgets::number("num_ok", "battery.power_supply_status").with_range(-5, 300))
    .add(int_on_float);
  const std::vector<UiProblem> problems = validate(model, schema.get());
  EXPECT_TRUE(has_error(problems, "missing", "does not resolve"));
  EXPECT_TRUE(has_error(problems, "toggle_num", "must bind a bool"));
  EXPECT_TRUE(has_error(problems, "slider_str", "must bind a number"));
  EXPECT_TRUE(has_error(problems, "text_num", "must bind a string"));
  EXPECT_TRUE(has_error(problems, "img_num", "string URL"));
  EXPECT_TRUE(has_error(problems, "value_msg", "must bind a scalar"));
  EXPECT_TRUE(has_error(problems, "value_arr", "must bind a scalar"));
  EXPECT_TRUE(has_error(problems, "v3_scalar", "must bind a message"));
  EXPECT_TRUE(has_error(problems, "v3_partial", "numeric field 'x'"));
  EXPECT_TRUE(has_error(problems, "q_v3", "numeric field 'w'"));
  EXPECT_TRUE(has_error(problems, "table_scalar", "must bind an array"));
  EXPECT_TRUE(has_error(problems, "table_badcol", "column 0"));
  EXPECT_TRUE(has_error(problems, "table_badcol", "column 1"));
  EXPECT_TRUE(has_error(problems, "table_scalar_rows", "use an empty path"));
  EXPECT_FALSE(has_error(problems, "table_ok", ""));
  EXPECT_TRUE(has_error(problems, "gauge_str", "must bind a number"));
  EXPECT_TRUE(has_error(problems, "status_msg", "must bind a scalar"));
  EXPECT_TRUE(has_warning(problems, "num_ok", "exceeds what uint8"));
  EXPECT_TRUE(has_warning(problems, "intfloat", "integer semantics"));
}

TEST(Serialization, WidgetRoundTripsThroughValueAndJson)
{
  const UiModel model = robot_model();
  const UiValue value = to_value(model);
  EXPECT_EQ(value.find("version")->as_int(), UiModel::kModelVersion);
  EXPECT_EQ(value.find("root")->find("type")->as_string(), "panel");
  EXPECT_EQ(value.find("metadata")->find("generator")->as_string(), "test");
  EXPECT_EQ(value.find("data"), nullptr);  // initial_data is Null: omitted

  const std::string text = json_write(value);
  UiValue parsed;
  JsonParseError error;
  ASSERT_TRUE(json_parse(text, parsed, error)) << error.to_string();
  UiModel back;
  std::string from_error;
  ASSERT_TRUE(from_value(parsed, back, from_error)) << from_error;
  EXPECT_EQ(to_value(back), value);
  EXPECT_EQ(json_write(to_value(back)), text);

  const Widget * stop = back.find("stop");
  ASSERT_NE(stop, nullptr);
  EXPECT_TRUE(stop->confirm);
  EXPECT_EQ(stop->action, "call:/emergency_stop");
  const Widget * soc = back.find("soc");
  ASSERT_NE(soc, nullptr);
  ASSERT_EQ(soc->rules.size(), 2u);
  EXPECT_EQ(soc->rules[0].level, StatusLevel::Error);
  EXPECT_EQ(*soc->rules[0].max, 0.2);
  EXPECT_FALSE(soc->rules[0].min);
  const Widget * psu = back.find("psu");
  ASSERT_NE(psu, nullptr);
  ASSERT_EQ(psu->choices.size(), 3u);
  EXPECT_EQ(psu->choices[2].value.as_int(), 2);
  const Widget * diags = back.find("diags");
  ASSERT_NE(diags, nullptr);
  ASSERT_EQ(diags->columns.size(), 2u);
  EXPECT_EQ(*diags->columns[0].precision, 0);
  EXPECT_FALSE(diags->columns[1].precision);
  EXPECT_TRUE(is_valid(validate(back)));
}

TEST(Serialization, OnlyNonDefaultMembersAreWritten)
{
  const UiValue v = to_value(widgets::value("v", "a"));
  EXPECT_EQ(json_write(v), "{\"id\":\"v\",\"type\":\"value\",\"bind\":\"a\"}");
  const UiValue s = to_value(widgets::slider("s", "a", "S", 0.0, 1.0).with_step(0.25));
  EXPECT_EQ(json_write(s),
    "{\"id\":\"s\",\"type\":\"slider\",\"label\":\"S\",\"bind\":\"a\",\"min\":0.0,\"max\":1.0,"
    "\"step\":0.25,\"editable\":true}");
  Widget chart = widgets::time_series("c", "a");
  chart.window_seconds = 60.0;
  chart.max_points = 100;
  chart.quaternion_display = QuaternionDisplay::Euler;
  const UiValue c = to_value(chart);
  EXPECT_EQ(c.find("window_seconds")->as_double(), 60.0);
  EXPECT_EQ(c.find("max_points")->as_int(), 100);
  EXPECT_EQ(c.find("quaternion_display")->as_string(), "euler");
  EXPECT_EQ(c.find("children"), nullptr);
}

TEST(Serialization, FromValueRejectsMalformedInput)
{
  UiModel model;
  Widget widget;
  std::string error;
  UiValue parsed;
  JsonParseError json_error;

  EXPECT_FALSE(from_value(UiValue(5), model, error));
  EXPECT_FALSE(from_value(UiValue::object(), model, error));  // no version
  EXPECT_NE(error.find("version"), std::string::npos);
  EXPECT_FALSE(from_value(UiValue::object().set("version", 99).set("root", UiValue::object()), model, error));
  EXPECT_NE(error.find("unsupported model version"), std::string::npos);
  EXPECT_FALSE(from_value(UiValue::object().set("version", 1), model, error));
  EXPECT_NE(error.find("root"), std::string::npos);

  ASSERT_TRUE(json_parse("{\"type\":\"panel\"}", parsed, json_error));
  EXPECT_FALSE(from_value(parsed, widget, error));
  EXPECT_NE(error.find("id"), std::string::npos);
  ASSERT_TRUE(json_parse("{\"id\":\"x\",\"type\":\"dropdown\"}", parsed, json_error));
  EXPECT_FALSE(from_value(parsed, widget, error));
  EXPECT_NE(error.find("type"), std::string::npos);
  ASSERT_TRUE(json_parse("{\"id\":\"x\",\"type\":\"value\",\"min\":\"low\"}", parsed, json_error));
  EXPECT_FALSE(from_value(parsed, widget, error));
  ASSERT_TRUE(json_parse("{\"id\":\"x\",\"type\":\"value\",\"choices\":5}", parsed, json_error));
  EXPECT_FALSE(from_value(parsed, widget, error));
  ASSERT_TRUE(json_parse("{\"id\":\"x\",\"type\":\"status\",\"rules\":[{\"level\":\"purple\"}]}", parsed, json_error));
  EXPECT_FALSE(from_value(parsed, widget, error));
  EXPECT_NE(error.find("purple"), std::string::npos);
  ASSERT_TRUE(json_parse("{\"id\":\"x\",\"type\":\"row\",\"children\":[{\"id\":\"y\"}]}", parsed, json_error));
  EXPECT_FALSE(from_value(parsed, widget, error));
  ASSERT_TRUE(json_parse("{\"id\":\"x\",\"type\":\"quaternion\",\"quaternion_display\":\"polar\"}", parsed, json_error));
  EXPECT_FALSE(from_value(parsed, widget, error));
}

TEST(Serialization, FromValueRestoresDefaultsForAbsentKeys)
{
  UiValue parsed;
  JsonParseError json_error;
  ASSERT_TRUE(json_parse("{\"id\":\"c\",\"type\":\"chart\",\"bind\":\"a\"}", parsed, json_error));
  Widget widget;
  std::string error;
  ASSERT_TRUE(from_value(parsed, widget, error)) << error;
  EXPECT_EQ(widget.window_seconds, 30.0);
  EXPECT_EQ(widget.max_points, 600u);
  EXPECT_FALSE(widget.editable);
  EXPECT_FALSE(widget.min);
  EXPECT_TRUE(widget.payload.is_null());
  EXPECT_EQ(widget.quaternion_display, QuaternionDisplay::Both);
}

// ---- the optional primitives of the AR control pages ----------------------------------------

namespace
{

AnimationShape
shape(AnimationShapeKind kind, std::vector<double> coords, AnimationInk ink = AnimationInk::Ink)
{
  AnimationShape out;
  out.kind = kind;
  out.ink = ink;
  out.coords = std::move(coords);
  return out;
}

AnimationFrame
frame(std::vector<AnimationShape> shapes, std::string caption)
{
  AnimationFrame out;
  out.shapes = std::move(shapes);
  out.caption = std::move(caption);
  return out;
}

Widget
two_frame_animation()
{
  AnimationShape label = shape(AnimationShapeKind::Text, {20.0, 30.0}, AnimationInk::Muted);
  label.text = "published";
  AnimationShape dot = shape(AnimationShapeKind::Circle, {200.0, 112.0, 10.0}, AnimationInk::A);
  dot.filled = true;
  return widgets::animation("anim", {
    frame({shape(AnimationShapeKind::Line, {10.0, 200.0, 390.0, 200.0}), dot}, "Aim at the floor"),
    frame({shape(AnimationShapeKind::Polyline, {20.0, 20.0, 60.0, 60.0, 100.0, 20.0}),
        shape(AnimationShapeKind::Rect, {150.0, 100.0, 40.0, 20.0}, AnimationInk::B), label},
      "Press")});
}

std::vector<UiProblem>
problems_in_panel(Widget widget)
{
  UiModel model;
  model.root = widgets::panel("p", "P").add(std::move(widget));
  return validate(model);
}

}  // namespace

TEST(Primitives, EveryNewKeyRoundTripsThroughJson)
{
  Widget button = widgets::button("b", "Open", "act")
    .with_visible_binding("view.tab").with_visible_equals(UiValue("tools"))
    .with_detail_binding("d.text").with_active_binding("d.mark")
    .with_indent_binding("d.level").with_enabled_binding("d.on").with_compact().with_weight(3);
  Widget row = widgets::row("r").with_cols(2).add(button);
  Widget host = widgets::column("h").with_scroll_host();
  UiModel model;
  model.root = widgets::panel("p", "P").add(row).add(host).add(two_frame_animation());
  const UiValue value = to_value(model);
  const UiValue * b = value.find("root")->find("children")->at(0)->find("children")->at(0);
  ASSERT_NE(b, nullptr);
  EXPECT_EQ(b->find("showEq")->as_string(), "tools");
  EXPECT_EQ(b->find("detailBind")->as_string(), "d.text");
  EXPECT_EQ(b->find("activeBind")->as_string(), "d.mark");
  EXPECT_EQ(b->find("indentBind")->as_string(), "d.level");
  EXPECT_EQ(b->find("enabledBind")->as_string(), "d.on");
  EXPECT_EQ(b->find("weight")->as_int(), 3);
  EXPECT_EQ(value.find("root")->find("children")->at(0)->find("cols")->as_int(), 2);
  EXPECT_TRUE(value.find("root")->find("children")->at(1)->find("scrollHost")->as_bool());

  UiValue parsed;
  JsonParseError error;
  ASSERT_TRUE(json_parse(json_write(value), parsed, error)) << error.to_string();
  UiModel back;
  std::string from_error;
  ASSERT_TRUE(from_value(parsed, back, from_error)) << from_error;
  EXPECT_EQ(to_value(back), value);
  EXPECT_EQ(back.find("b")->visible_equals, UiValue("tools"));
  EXPECT_EQ(back.find("r")->cols, 2);
  EXPECT_TRUE(back.find("h")->scroll_host);
  EXPECT_TRUE(is_valid(validate(back)));

  // A widget without any of them writes none of the keys.
  const std::string plain = json_write(to_value(widgets::button("b", "Go", "act")));
  for (const char * key : {"showEq", "detailBind", "activeBind", "indentBind", "enabledBind",
      "cols", "weight", "scrollHost", "frames"})
  {
    EXPECT_EQ(plain.find(key), std::string::npos) << key;
  }
}

TEST(Primitives, ShowEqNeedsAVisibilityBindingAndAScalar)
{
  EXPECT_TRUE(is_valid(problems_in_panel(
      widgets::column("c").with_visible_binding("view.tab").with_visible_equals(
        UiValue("tools")))));
  EXPECT_TRUE(is_valid(problems_in_panel(
      widgets::column("c").with_visible_binding("view.n").with_visible_equals(UiValue(2)))));
  EXPECT_TRUE(is_valid(problems_in_panel(
      widgets::column("c").with_visible_binding("view.f").with_visible_equals(UiValue(false)))));
  EXPECT_TRUE(has_error(
      problems_in_panel(widgets::column("c").with_visible_equals(UiValue("tools"))),
      "c", "showEq needs a visibility binding"));
  EXPECT_TRUE(has_error(
      problems_in_panel(widgets::column("c").with_visible_binding("a").with_visible_equals(
        UiValue::object())),
      "c", "showEq must be a scalar"));
}

TEST(Primitives, TheOptionalBindingsAreChecked)
{
  const std::vector<UiProblem> bad = problems_in_panel(
    widgets::button("b", "B", "act").with_detail_binding("a..b").with_active_binding("a b")
    .with_indent_binding("1x").with_enabled_binding("."));
  EXPECT_TRUE(has_error(bad, "b", "invalid detail binding"));
  EXPECT_TRUE(has_error(bad, "b", "invalid active binding"));
  EXPECT_TRUE(has_error(bad, "b", "invalid indent binding"));
  EXPECT_TRUE(has_error(bad, "b", "invalid enabled binding"));

  // A binding on a widget that ignores it is a warning, never an error.
  const std::vector<UiProblem> ignored = problems_in_panel(
    widgets::gauge("g", "x", "G", 0, 1).with_detail_binding("d").with_active_binding("a")
    .with_indent_binding("i").with_enabled_binding("e"));
  EXPECT_TRUE(is_valid(ignored));
  EXPECT_TRUE(has_warning(ignored, "g", "detail binding is only honoured"));
  EXPECT_TRUE(has_warning(ignored, "g", "active binding is only honoured"));
  EXPECT_TRUE(has_warning(ignored, "g", "indent binding is only honoured"));
  EXPECT_TRUE(has_warning(ignored, "g", "enabled binding is only honoured"));

  // compact now also belongs to buttons, choices and status lights; a number still warns.
  EXPECT_FALSE(has_warning(problems_in_panel(widgets::button("b", "B", "a").with_compact()),
      "b", "compact"));
  EXPECT_FALSE(has_warning(problems_in_panel(
      widgets::choice("c", "x", "C", {{"A", "a"}}).with_compact()), "c", "compact"));
  EXPECT_FALSE(has_warning(problems_in_panel(widgets::status_light("s", "x").with_compact()),
      "s", "compact"));
  EXPECT_TRUE(has_warning(problems_in_panel(widgets::number("n", "x").with_compact()),
      "n", "compact"));
}

TEST(Primitives, ColumnsAndWeightsBelongToRows)
{
  EXPECT_TRUE(is_valid(problems_in_panel(widgets::row("r").with_cols(2))));
  EXPECT_TRUE(is_valid(problems_in_panel(widgets::row("r").with_cols(3))));
  EXPECT_TRUE(has_error(problems_in_panel(widgets::row("r").with_cols(4)), "r", "cols is 2 or 3"));
  EXPECT_TRUE(has_error(problems_in_panel(widgets::row("r").with_cols(1)), "r", "cols is 2 or 3"));
  EXPECT_TRUE(
    has_error(problems_in_panel(widgets::column("c").with_cols(2)), "c", "cols is 2 or 3"));

  EXPECT_TRUE(is_valid(problems_in_panel(
      widgets::row("r").add(widgets::button("b", "B", "a").with_weight(8)))));
  EXPECT_TRUE(has_error(problems_in_panel(
      widgets::row("r").add(widgets::button("b", "B", "a").with_weight(9))), "b", "weight"));
  EXPECT_TRUE(has_warning(problems_in_panel(widgets::button("b", "B", "a").with_weight(2)),
      "b", "children of a row"));
}

TEST(Primitives, AtMostOneScrollHostAndOnlyOnAColumnOrSection)
{
  EXPECT_TRUE(is_valid(problems_in_panel(widgets::column("c").with_scroll_host())));
  EXPECT_TRUE(is_valid(problems_in_panel(widgets::section("s", "S").with_scroll_host())));
  UiModel two;
  two.root = widgets::panel("p", "P").add(widgets::column("a").with_scroll_host())
    .add(widgets::column("b").with_scroll_host());
  EXPECT_TRUE(has_error(validate(two), "b", "at most one scroll host"));
  EXPECT_TRUE(has_error(problems_in_panel(widgets::row("r").with_scroll_host()), "r",
      "scroll host is a column or a section"));
}

TEST(Animation, AValidAnimationNeedsNoBindingAndRoundTrips)
{
  const Widget animation = two_frame_animation();
  EXPECT_TRUE(problems_in_panel(animation).empty());
  const UiValue value = to_value(animation);
  EXPECT_EQ(value.find("frames")->size(), 2u);
  EXPECT_EQ(value.find("frameMs")->as_int(), 250);
  EXPECT_EQ(value.find("holdMs")->as_int(), 500);
  EXPECT_EQ(value.find("bind"), nullptr);

  Widget back;
  std::string error;
  ASSERT_TRUE(from_value(value, back, error)) << error;
  EXPECT_EQ(to_value(back), value);
  ASSERT_EQ(back.frames.size(), 2u);
  EXPECT_EQ(back.frames[1].caption, "Press");
  ASSERT_EQ(back.frames[1].shapes.size(), 3u);
  EXPECT_EQ(back.frames[1].shapes[2].text, "published");
  EXPECT_EQ(back.frames[0].shapes[1].ink, AnimationInk::A);
  EXPECT_TRUE(back.frames[0].shapes[1].filled);
  EXPECT_EQ(back.frames[1].shapes[0].coords.size(), 6u);
}

TEST(Animation, TheRulesOfFramesAndShapes)
{
  Widget empty = widgets::animation("e", {});
  EXPECT_TRUE(has_error(problems_in_panel(empty), "e", "1 to 16 frames"));

  std::vector<AnimationFrame> many(17, frame({}, "x"));
  EXPECT_TRUE(has_error(problems_in_panel(widgets::animation("m", many)), "m", "1 to 16 frames"));
  EXPECT_TRUE(is_valid(problems_in_panel(widgets::animation(
        "m", std::vector<AnimationFrame>(16, frame({}, "x"))))));

  std::vector<AnimationShape> crowd(17, shape(AnimationShapeKind::Circle, {10.0, 10.0, 5.0}));
  EXPECT_TRUE(has_error(problems_in_panel(widgets::animation("c", {frame(crowd, "x")})),
      "c", "more than 16 shapes"));

  const auto one = [](AnimationShape s, std::string caption = "ok") {
      return problems_in_panel(
        widgets::animation("a", {frame({std::move(s)}, std::move(caption))}));
    };
  EXPECT_TRUE(
    has_error(one(shape(AnimationShapeKind::Line, {1.0, 2.0, 3.0})), "a", "line needs 4"));
  EXPECT_TRUE(has_error(one(shape(AnimationShapeKind::Circle, {1.0, 2.0})), "a", "circle needs 3"));
  EXPECT_TRUE(has_error(one(shape(AnimationShapeKind::Circle, {1.0, 2.0, 0.0})), "a", "radius"));
  EXPECT_TRUE(
    has_error(one(shape(AnimationShapeKind::Rect, {1.0, 2.0, 0.0, 5.0})), "a", "rectangle"));
  EXPECT_TRUE(
    has_error(one(shape(AnimationShapeKind::Polyline, {1.0, 2.0})), "a", "2 to 16 points"));
  EXPECT_TRUE(has_error(one(shape(AnimationShapeKind::Polyline, {1.0, 2.0, 3.0, 4.0, 5.0})), "a",
      "2 to 16 points"));
  EXPECT_TRUE(has_error(one(shape(AnimationShapeKind::Line, {1.0, 2.0, 401.0, 4.0})), "a",
      "outside the view box"));
  EXPECT_TRUE(has_error(one(shape(AnimationShapeKind::Line, {1.0, 2.0, 3.0, 225.0})), "a",
      "outside the view box"));
  EXPECT_TRUE(has_error(one(shape(AnimationShapeKind::Line, {1.0, 2.0, 3.0, std::nan("")})), "a",
      "not finite"));
  EXPECT_TRUE(is_valid(one(shape(AnimationShapeKind::Circle, {390.0, 210.0, 50.0}))));

  AnimationShape text = shape(AnimationShapeKind::Text, {10.0, 10.0});
  EXPECT_TRUE(has_error(one(text), "a", "a text is 1 to 24"));
  text.text = std::string(25, 'x');
  EXPECT_TRUE(has_error(one(text), "a", "a text is 1 to 24"));
  text.text = "caf\xc3\xa9";
  EXPECT_TRUE(has_error(one(text), "a", "a text is 1 to 24"));
  text.text = "ok";
  EXPECT_TRUE(is_valid(one(text)));
  AnimationShape stray = shape(AnimationShapeKind::Line, {1.0, 2.0, 3.0, 4.0});
  stray.text = "no";
  EXPECT_TRUE(has_error(one(stray), "a", "only a text shape has a text"));

  EXPECT_TRUE(has_error(one(shape(AnimationShapeKind::Line, {1.0, 2.0, 3.0, 4.0}),
        std::string(81, 'c')), "a", "caption"));
  EXPECT_TRUE(has_error(one(shape(AnimationShapeKind::Line, {1.0, 2.0, 3.0, 4.0}), "na\xc3\xafve"),
      "a", "caption"));

  Widget timing = two_frame_animation();
  timing.frame_ms = 10;
  timing.hold_last_ms = -1;
  const std::vector<UiProblem> bad_timing = problems_in_panel(timing);
  EXPECT_TRUE(has_error(bad_timing, "anim", "frameMs"));
  EXPECT_TRUE(has_error(bad_timing, "anim", "holdMs"));

  Widget stray_frames = widgets::value("v", "a");
  stray_frames.frames.push_back(frame({}, "x"));
  EXPECT_TRUE(has_error(problems_in_panel(stray_frames), "v", "only an animation has frames"));
  EXPECT_TRUE(has_error(problems_in_panel(two_frame_animation().add(widgets::label("l", "x"))),
      "anim", "cannot have children"));
}

TEST(Animation, FromValueRejectsMalformedFrames)
{
  UiValue parsed;
  JsonParseError json_error;
  Widget widget;
  std::string error;
  ASSERT_TRUE(json_parse("{\"id\":\"a\",\"type\":\"animation\",\"frames\":5}", parsed, json_error));
  EXPECT_FALSE(from_value(parsed, widget, error));
  ASSERT_TRUE(json_parse("{\"id\":\"a\",\"type\":\"animation\",\"frames\":[{\"c\":\"x\","
      "\"s\":[{\"k\":\"blob\",\"v\":[]}]}]}", parsed, json_error));
  EXPECT_FALSE(from_value(parsed, widget, error));
  ASSERT_TRUE(json_parse("{\"id\":\"a\",\"type\":\"animation\",\"frames\":[{\"c\":\"x\","
      "\"s\":[{\"k\":\"line\",\"i\":\"pink\",\"v\":[1,2,3,4]}]}]}", parsed, json_error));
  EXPECT_FALSE(from_value(parsed, widget, error));
  EXPECT_NE(error.find("pink"), std::string::npos);
  ASSERT_TRUE(json_parse("{\"id\":\"a\",\"type\":\"animation\",\"frames\":[{\"c\":\"x\","
      "\"s\":[{\"k\":\"line\",\"v\":[1,\"2\",3,4]}]}]}", parsed, json_error));
  EXPECT_FALSE(from_value(parsed, widget, error));
  ASSERT_TRUE(json_parse("{\"id\":\"a\",\"type\":\"animation\",\"frames\":[{\"c\":\"x\","
      "\"s\":[{\"k\":\"line\",\"v\":[1,2,3,4]}]}],\"frameMs\":100,\"holdMs\":0}", parsed,
      json_error));
  ASSERT_TRUE(from_value(parsed, widget, error)) << error;
  EXPECT_EQ(widget.frame_ms, 100);
  EXPECT_EQ(widget.hold_last_ms, 0);
  EXPECT_EQ(widget.frames[0].shapes[0].ink, AnimationInk::Ink);
}

TEST(Primitives, AColumnCanReserveTouchTargetRowsAndALabelShowsItsBoundText)
{
  EXPECT_TRUE(is_valid(problems_in_panel(widgets::column("c").with_min_rows(1))));
  EXPECT_TRUE(is_valid(problems_in_panel(widgets::column("c").with_min_rows(6))));
  EXPECT_TRUE(has_error(problems_in_panel(widgets::column("c").with_min_rows(7)), "c", "minRows"));
  EXPECT_TRUE(has_error(problems_in_panel(widgets::column("c").with_min_rows(-1)), "c", "minRows"));
  EXPECT_TRUE(has_error(problems_in_panel(widgets::row("r").with_min_rows(1)), "r", "minRows"));
  const UiValue value = to_value(widgets::column("c").with_min_rows(2));
  EXPECT_EQ(value.find("minRows")->as_int(), 2);
  Widget back;
  std::string error;
  ASSERT_TRUE(from_value(value, back, error)) << error;
  EXPECT_EQ(back.min_rows, 2);
  EXPECT_EQ(to_value(widgets::column("c")).find("minRows"), nullptr);

  // A label whose text comes from the document needs no static text and draws no warning.
  const Widget bound = widgets::label("l", "").with_label_binding("l.text").with_compact();
  EXPECT_TRUE(problems_in_panel(bound).empty());
  EXPECT_TRUE(has_warning(problems_in_panel(widgets::label("l", "")), "l", "no text"));
  EXPECT_TRUE(
    has_warning(problems_in_panel(widgets::number("n", "x").with_compact()), "n", "compact"))
    << "a number still has no compact form";
}

TEST(WeightedRows, WeightsAreWholeSharesFromZeroToEight)
{
  EXPECT_TRUE(is_valid(problems_in_panel(
      widgets::row("r").add(widgets::label("a", "A").with_weight(1)))));
  EXPECT_TRUE(has_error(problems_in_panel(
      widgets::row("r").add(widgets::label("a", "A").with_weight(-1))), "a", "weight must be"));
  const UiValue value = to_value(widgets::label("a", "A").with_weight(5));
  EXPECT_EQ(value.find("weight")->as_int(), 5);
  Widget back;
  std::string error;
  ASSERT_TRUE(from_value(value, back, error)) << error;
  EXPECT_EQ(back.weight, 5);
}

// ---- the frame widget and the notice tone ------------------------------------------------------

TEST(Frame, NameAndPredicates)
{
  EXPECT_STREQ(to_string(WidgetType::Frame), "frame");
  WidgetType back = WidgetType::Label;
  ASSERT_TRUE(widget_type_from_string("frame", back));
  EXPECT_EQ(back, WidgetType::Frame);
  EXPECT_FALSE(is_bindable(WidgetType::Frame));
  EXPECT_FALSE(is_container(WidgetType::Frame));
  EXPECT_FALSE(is_input(WidgetType::Frame));
  EXPECT_FALSE(widgets::frame("f", "F", "a.src").editable);
}

TEST(Frame, RoundTripsThroughTheModelValue)
{
  Widget frame = widgets::frame("tp_frame_3", "Topic 3", "frames.f3.src")
    .with_ready_binding("frames.f3.ready").with_loading_binding("frames.f3.loading")
    .with_visible_binding("tabs.slot").with_visible_equals(UiValue("3"));
  const UiValue value = to_value(frame);
  ASSERT_NE(value.find("srcBind"), nullptr);
  EXPECT_EQ(value.find("srcBind")->as_string(), "frames.f3.src");
  EXPECT_EQ(value.find("readyBind")->as_string(), "frames.f3.ready");
  EXPECT_EQ(value.find("loadingBind")->as_string(), "frames.f3.loading");
  EXPECT_EQ(value.find("type")->as_string(), "frame");
  Widget back;
  std::string error;
  ASSERT_TRUE(from_value(value, back, error)) << error;
  EXPECT_EQ(back.type, WidgetType::Frame);
  EXPECT_EQ(back.src_binding, "frames.f3.src");
  EXPECT_EQ(back.ready_binding, "frames.f3.ready");
  EXPECT_EQ(back.loading_binding, "frames.f3.loading");
  EXPECT_EQ(back.label, "Topic 3");
  EXPECT_EQ(to_value(back), value);

  // A widget without the fields writes none of them.
  const UiValue plain = to_value(widgets::label("l", "x"));
  for (const char * key : {"srcBind", "readyBind", "loadingBind", "tone"}) {
    EXPECT_EQ(plain.find(key), nullptr) << key;
  }

  UiValue broken = value;
  broken.set("srcBind", 5);
  EXPECT_FALSE(from_value(broken, back, error));
  EXPECT_NE(error.find("srcBind"), std::string::npos);
}

TEST(Frame, ValidationNamesWhatIsWrong)
{
  const auto problems_of = [](const Widget & widget) {
      UiModel model;
      model.root = widgets::panel("p", "P").add(widget);
      return validate(model);
    };
  const auto has = [](const std::vector<UiProblem> & problems, const std::string & fragment) {
      for (const UiProblem & p : problems) {
        if (p.severity == ProblemSeverity::Error && p.message.find(fragment) != std::string::npos) {
          return true;
        }
      }
      return false;
    };
  EXPECT_TRUE(is_valid(problems_of(widgets::frame("f", "F", "frames.f0.src"))));
  EXPECT_TRUE(problems_of(
      widgets::frame("f", "F", "frames.f0.src").with_ready_binding("frames.f0.ready")
      .with_loading_binding("frames.f0.loading")).empty());

  EXPECT_TRUE(has(problems_of(widgets::frame("f", "F", "")), "srcBind"));
  EXPECT_TRUE(has(problems_of(widgets::frame("f", "F", "a..b")), "source binding"));
  EXPECT_TRUE(has(problems_of(widgets::frame("f", "F", "a.src").with_ready_binding("a..b")),
      "ready binding"));
  EXPECT_TRUE(has(problems_of(widgets::frame("f", "F", "a.src").with_loading_binding("a..b")),
      "loading binding"));
  // Only a frame has them, and a frame holds no children.
  EXPECT_TRUE(has(problems_of(widgets::value("v", "a").with_src_binding("a.src")),
      "only a frame"));
  EXPECT_TRUE(has(problems_of(widgets::button("b", "B", "act").with_ready_binding("a.ready")),
      "only a frame"));
  Widget with_child = widgets::frame("f", "F", "a.src");
  with_child.children.push_back(widgets::label("l", "x"));
  EXPECT_TRUE(has(problems_of(with_child), "cannot have children"));
}

TEST(Tone, OnlyWarnAndOnlyOnARowAColumnOrASection)
{
  const auto errors_of = [](const Widget & widget) {
      UiModel model;
      model.root = widgets::panel("p", "P").add(widget);
      std::size_t errors = 0;
      for (const UiProblem & p : validate(model)) {
        errors += p.severity == ProblemSeverity::Error ? 1u : 0u;
      }
      return errors;
    };
  EXPECT_EQ(errors_of(widgets::column("c").with_tone("warn")), 0u);
  EXPECT_EQ(errors_of(widgets::row("r").with_tone("warn")), 0u);
  EXPECT_EQ(errors_of(widgets::section("s", "S").with_tone("warn")), 0u);
  EXPECT_EQ(errors_of(widgets::column("c").with_tone("loud")), 1u);
  EXPECT_EQ(errors_of(widgets::label("l", "x").with_tone("warn")), 1u);
  EXPECT_EQ(errors_of(widgets::button("b", "B", "a").with_tone("warn")), 1u);

  Widget tone = widgets::column("c").with_tone("warn");
  Widget back;
  std::string error;
  ASSERT_TRUE(from_value(to_value(tone), back, error)) << error;
  EXPECT_EQ(back.tone, "warn");
  EXPECT_EQ(to_value(tone).find("tone")->as_string(), "warn");
}

// --- Controls that need no keyboard ------------------------------------------

namespace
{

std::vector<UiProblem>
problems_of_widget(Widget widget, const MessageDescription * schema = nullptr)
{
  UiModel model;
  model.root = widgets::panel("p", "P").add(std::move(widget));
  return validate(model, schema);
}

MessageDescriptionPtr
picker_root()
{
  auto options = MessageDescriptionBuilder("opts")
    .field(FieldDescription::primitive("frames", FieldKind::String).unbounded_array())
    .field(FieldDescription::primitive("numbers", FieldKind::Int32).unbounded_array())
    .build();
  return MessageDescriptionBuilder("root")
         .field(FieldDescription::primitive("frame", FieldKind::String))
         .field(FieldDescription::primitive("level", FieldKind::Int32))
         .field(FieldDescription::nested("options", options))
         .build();
}

}  // namespace

TEST(KeyboardFreeModel, AListPickerIsAnEditableInputWithItsOwnWireName)
{
  const Widget picker = widgets::list_picker("pick", "frame", "Frame", "options.frames");
  EXPECT_EQ(picker.type, WidgetType::ListPicker);
  EXPECT_TRUE(picker.editable);
  EXPECT_TRUE(is_input(WidgetType::ListPicker));
  EXPECT_TRUE(is_bindable(WidgetType::ListPicker));
  EXPECT_STREQ(to_string(WidgetType::ListPicker), "listpicker");
  WidgetType parsed = WidgetType::Label;
  EXPECT_TRUE(widget_type_from_string("listpicker", parsed));
  EXPECT_EQ(parsed, WidgetType::ListPicker);
  // The new type is appended: no earlier value moves.
  EXPECT_EQ(static_cast<int>(WidgetType::Frame) + 1, static_cast<int>(WidgetType::ListPicker));
}

TEST(KeyboardFreeModel, AListPickerNeedsAStringBindingAndAnOptionsBinding)
{
  const MessageDescriptionPtr schema = picker_root();
  EXPECT_TRUE(is_valid(problems_of_widget(
      widgets::list_picker("pick", "frame", "Frame", "options.frames"), schema.get())));

  EXPECT_TRUE(has_error(
      problems_of_widget(widgets::list_picker("pick", "frame", "Frame", "")),
      "pick", "options binding"));
  EXPECT_TRUE(has_error(
      problems_of_widget(widgets::list_picker("pick", "frame", "Frame", "a..b")),
      "pick", "options binding"));
  // The binding is a string, the options an array of strings.
  EXPECT_TRUE(has_error(
      problems_of_widget(widgets::list_picker("pick", "level", "Level", "options.frames"),
      schema.get()), "pick", "must bind a string"));
  EXPECT_TRUE(has_error(
      problems_of_widget(widgets::list_picker("pick", "frame", "Frame", "options.numbers"),
      schema.get()), "pick", "array of strings"));
  EXPECT_TRUE(has_error(
      problems_of_widget(widgets::list_picker("pick", "frame", "Frame", "options.missing"),
      schema.get()), "pick", "does not resolve"));
  // Only a picker has them.
  EXPECT_TRUE(has_error(
      problems_of_widget(widgets::value("v", "frame").with_options_binding("options.frames")),
      "v", "only a listpicker"));
  EXPECT_TRUE(has_error(
      problems_of_widget(widgets::value("v", "frame").with_empty_text("none")),
      "v", "only a listpicker"));
}

TEST(KeyboardFreeModel, SliderComponentsBelongToAVectorWithARangeAndAStep)
{
  EXPECT_TRUE(is_valid(problems_of_widget(
      widgets::vector3("v", "pos").with_range(-20, 20).with_step(0.05).with_slider_components())));
  EXPECT_TRUE(has_error(
      problems_of_widget(widgets::vector3("v", "pos").with_slider_components()),
      "v", "needs min < max"));
  EXPECT_TRUE(has_error(
      problems_of_widget(widgets::vector3("v", "pos").with_range(1, 1).with_step(1)
      .with_slider_components()), "v", "needs min < max"));
  EXPECT_TRUE(has_error(
      problems_of_widget(widgets::vector3("v", "pos").with_range(0, 1).with_slider_components()),
      "v", "needs min < max"));
  EXPECT_TRUE(has_error(
      problems_of_widget(widgets::slider("s", "x", "X", 0, 1).with_slider_components()),
      "s", "sliderComponents belongs"));
  // A quaternion needs no range of its own: the angles are fixed.
  EXPECT_TRUE(is_valid(problems_of_widget(
      widgets::quaternion("q", "rot").with_slider_components().with_step(5))));
}

TEST(KeyboardFreeModel, TypedEntryIsOnByDefaultAndWrittenOnlyWhenOff)
{
  const Widget plain = widgets::number("n", "x", "X");
  EXPECT_TRUE(plain.typed_entry);
  EXPECT_EQ(to_value(plain).find("typedEntry"), nullptr);
  EXPECT_EQ(to_value(plain).find("sliderComponents"), nullptr);
  EXPECT_EQ(to_value(plain).find("optionsBind"), nullptr);

  Widget no_field = widgets::number("n", "x", "X").with_typed_entry(false);
  const UiValue * written = to_value(no_field).find("typedEntry");
  ASSERT_NE(written, nullptr);
  EXPECT_FALSE(written->as_bool(true));
  // A typed-entry flag on a widget that has no such field is only a warning.
  EXPECT_TRUE(is_valid(problems_of_widget(
      widgets::value("v", "x").with_typed_entry(false))));
  EXPECT_TRUE(has_warning(
      problems_of_widget(widgets::value("v", "x").with_typed_entry(false)), "v", "typedEntry"));
  EXPECT_FALSE(has_warning(
      problems_of_widget(widgets::slider("s", "x", "X", 0, 1).with_typed_entry(false)),
      "s", "typedEntry"));
}

TEST(KeyboardFreeModel, TheNewFieldsSurviveTheJsonShape)
{
  UiModel model;
  model.root = widgets::panel("p", "P")
    .add(widgets::list_picker("pick", "frame", "Frame", "options.frames")
      .with_empty_text("No frames yet").with_unlisted_text("(not in TF)")
      .with_action("ros.set"))
    .add(widgets::vector3("v", "pos").with_range(-20, 20).with_step(0.05)
      .with_slider_components().with_typed_entry(false).with_action("ros.set"))
    .add(widgets::number("n", "x", "X").with_typed_entry(false));
  UiModel round;
  std::string error;
  ASSERT_TRUE(from_value(to_value(model), round, error)) << error;
  const Widget * pick = round.find("pick");
  ASSERT_NE(pick, nullptr);
  EXPECT_EQ(pick->type, WidgetType::ListPicker);
  EXPECT_EQ(pick->options_binding, "options.frames");
  EXPECT_EQ(pick->empty_text, "No frames yet");
  EXPECT_EQ(pick->unlisted_text, "(not in TF)");
  const Widget * vector = round.find("v");
  ASSERT_NE(vector, nullptr);
  EXPECT_TRUE(vector->slider_components);
  EXPECT_FALSE(vector->typed_entry);
  EXPECT_FALSE(round.find("n")->typed_entry);

  // A document written before the fields existed reads as it always did.
  UiValue old_widget = UiValue::object();
  old_widget.set("id", "n2");
  old_widget.set("type", "number");
  Widget parsed;
  ASSERT_TRUE(from_value(old_widget, parsed, error)) << error;
  EXPECT_TRUE(parsed.typed_entry);
  EXPECT_FALSE(parsed.slider_components);
  EXPECT_TRUE(parsed.options_binding.empty());
}

// --- Button icons, folding containers and the pad tone -----------------------

namespace
{

std::size_t
errors_of_widget(const Widget & widget)
{
  UiModel model;
  model.root = widgets::panel("p", "P").add(widget);
  std::size_t errors = 0;
  for (const UiProblem & p : validate(model)) {
    errors += p.severity == ProblemSeverity::Error ? 1u : 0u;
  }
  return errors;
}

}  // namespace

TEST(Tone, PadIsAToneOfAContainerToo)
{
  EXPECT_EQ(errors_of_widget(widgets::column("c").with_tone("pad")), 0u);
  EXPECT_EQ(errors_of_widget(widgets::row("r").with_tone("pad")), 0u);
  EXPECT_EQ(errors_of_widget(widgets::column("c").with_tone("big")), 1u);
  EXPECT_EQ(errors_of_widget(widgets::button("b", "B", "a").with_tone("pad")), 1u);
}

TEST(Icon, OnlyAButtonWearsOneOfTheEightGlyphs)
{
  for (const char * name :
    {"up", "down", "left", "right", "turn-left", "turn-right", "curve-left", "curve-right"})
  {
    EXPECT_EQ(errors_of_widget(widgets::button("b", "B", "a").with_icon(name)), 0u) << name;
  }
  EXPECT_EQ(errors_of_widget(widgets::button("b", "B", "a").with_icon("star")), 1u);
  EXPECT_EQ(errors_of_widget(widgets::button("b", "B", "a").with_icon("UP")), 1u);
  EXPECT_EQ(errors_of_widget(widgets::button("b", "B", "a").with_icon("curve")), 1u);
  EXPECT_EQ(errors_of_widget(widgets::label("l", "x").with_icon("curve-left")), 1u);
  EXPECT_EQ(errors_of_widget(widgets::label("l", "x").with_icon("up")), 1u);
  EXPECT_EQ(errors_of_widget(widgets::column("c").with_icon("up")), 1u);
  EXPECT_EQ(errors_of_widget(widgets::button("b", "B", "a")), 0u) << "no icon is the default";

  const Widget button = widgets::button("b", "B", "a").with_icon("turn-left");
  Widget back;
  std::string error;
  ASSERT_TRUE(from_value(to_value(button), back, error)) << error;
  EXPECT_EQ(back.icon, "turn-left");
  Widget curved;
  ASSERT_TRUE(from_value(
    to_value(widgets::button("b", "B", "a").with_icon("curve-right")), curved, error)) << error;
  EXPECT_EQ(curved.icon, "curve-right");
  EXPECT_EQ(to_value(button).find("icon")->as_string(), "turn-left");
  EXPECT_EQ(to_value(widgets::button("b", "B", "a")).find("icon"), nullptr);
}

TEST(Collapse, OpenOrClosedOnAColumnOrASectionOnly)
{
  EXPECT_EQ(errors_of_widget(widgets::column("c").with_collapse("open")), 0u);
  EXPECT_EQ(errors_of_widget(widgets::column("c").with_collapse("closed")), 0u);
  EXPECT_EQ(errors_of_widget(widgets::section("s", "S").with_collapse("closed")), 0u);
  EXPECT_EQ(errors_of_widget(widgets::column("c").with_collapse("shut")), 1u);
  EXPECT_EQ(errors_of_widget(widgets::column("c").with_collapse("Open")), 1u);
  EXPECT_EQ(errors_of_widget(widgets::row("r").with_collapse("open")), 1u);
  EXPECT_EQ(errors_of_widget(widgets::label("l", "x").with_collapse("open")), 1u);
  EXPECT_EQ(errors_of_widget(widgets::time_series("t", "a", "A").with_collapse("open")), 1u);
  EXPECT_EQ(errors_of_widget(widgets::column("c").with_scroll_host().with_collapse("open")), 1u)
    << "the box that pages itself cannot fold";
  EXPECT_EQ(errors_of_widget(widgets::column("c")), 0u) << "no header is the default";
}

TEST(Collapse, SurvivesTheJsonShapeAndIsWrittenOnlyWhenSet)
{
  const Widget column = widgets::column("c").with_label("Strafe speed").with_collapse("closed");
  Widget back;
  std::string error;
  ASSERT_TRUE(from_value(to_value(column), back, error)) << error;
  EXPECT_EQ(back.collapse, "closed");
  EXPECT_EQ(back.label, "Strafe speed");
  EXPECT_EQ(to_value(column).find("collapse")->as_string(), "closed");
  EXPECT_EQ(to_value(widgets::column("c")).find("collapse"), nullptr);

  // A document written before the field existed reads as a plain container.
  UiValue old_widget = UiValue::object();
  old_widget.set("id", "c2");
  old_widget.set("type", "column");
  Widget parsed;
  ASSERT_TRUE(from_value(old_widget, parsed, error)) << error;
  EXPECT_TRUE(parsed.collapse.empty());
  EXPECT_TRUE(parsed.icon.empty());

  UiValue bad = to_value(column);
  bad.set("collapse", 3);
  EXPECT_FALSE(from_value(bad, parsed, error));
}
