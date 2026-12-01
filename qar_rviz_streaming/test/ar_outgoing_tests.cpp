// Copyright 2026 QuaternAR
// SPDX-License-Identifier: MIT
//
// What the plugin fills in a message that an AR page sends, and the frame list of a picker.
// Standard library and qar_ui_model only.

#include "qar_rviz_streaming/ar_outgoing.hpp"

#include <string>
#include <utility>
#include <vector>

#include <gtest/gtest.h>

namespace
{

using qar_rviz_streaming::default_draft_frame;
using qar_rviz_streaming::is_zero_command;
using qar_rviz_streaming::jog_command;
using qar_rviz_streaming::JogSpeeds;
using qar_rviz_streaming::offered_frames;
using qar_rviz_streaming::OutgoingFacts;
using qar_rviz_streaming::prepare_outgoing;
using qar_rviz_streaming::TfTransformRecord;
using qar_rviz_streaming::TfTreeModel;
using qar_rviz_streaming::velocity_summary;
using qar_ui_model::FieldDescription;
using qar_ui_model::FieldKind;
using qar_ui_model::MessageDescriptionBuilder;
using qar_ui_model::MessageDescriptionPtr;
using qar_ui_model::UiValue;

MessageDescriptionPtr vec3(const char * name)
{
  return MessageDescriptionBuilder(name)
         .field(FieldDescription::primitive("x", FieldKind::Float64))
         .field(FieldDescription::primitive("y", FieldKind::Float64))
         .field(FieldDescription::primitive("z", FieldKind::Float64))
         .build();
}

MessageDescriptionPtr quaternion()
{
  return MessageDescriptionBuilder("geometry_msgs/msg/Quaternion")
         .field(FieldDescription::primitive("x", FieldKind::Float64))
         .field(FieldDescription::primitive("y", FieldKind::Float64))
         .field(FieldDescription::primitive("z", FieldKind::Float64))
         .field(FieldDescription::primitive("w", FieldKind::Float64))
         .build();
}

MessageDescriptionPtr header()
{
  auto time = MessageDescriptionBuilder("builtin_interfaces/msg/Time")
    .field(FieldDescription::primitive("sec", FieldKind::Int32))
    .field(FieldDescription::primitive("nanosec", FieldKind::UInt32)).build();
  return MessageDescriptionBuilder("std_msgs/msg/Header")
         .field(FieldDescription::nested("stamp", time))
         .field(FieldDescription::primitive("frame_id", FieldKind::String)).build();
}

MessageDescriptionPtr pose()
{
  return MessageDescriptionBuilder("geometry_msgs/msg/Pose")
         .field(FieldDescription::nested("position", vec3("geometry_msgs/msg/Point")))
         .field(FieldDescription::nested("orientation", quaternion())).build();
}

MessageDescriptionPtr pose_with_covariance()
{
  return MessageDescriptionBuilder("geometry_msgs/msg/PoseWithCovariance")
         .field(FieldDescription::nested("pose", pose()))
         .field(FieldDescription::primitive("covariance", FieldKind::Float64).fixed_array(36))
         .build();
}

MessageDescriptionPtr stamped(const char * name, const char * member, MessageDescriptionPtr inner)
{
  return MessageDescriptionBuilder(name)
         .field(FieldDescription::nested("header", header()))
         .field(FieldDescription::nested(member, std::move(inner))).build();
}

OutgoingFacts facts()
{
  OutgoingFacts out;
  out.stamp_sec = 1700000000;
  out.stamp_nanosec = 123456789;
  out.default_frame = "base_link";
  return out;
}

double number_at(const UiValue & value, const char * a, const char * b = nullptr,
  const char * c = nullptr)
{
  const UiValue * at = value.find(a);
  if (at != nullptr && b != nullptr) {
    at = at->find(b);
  }
  if (at != nullptr && c != nullptr) {
    at = at->find(c);
  }
  return at != nullptr ? at->as_double() : -999.0;
}

TEST(ArOutgoing, TheStampOfTheTopLevelHeaderIsNowAndAnEmptyFrameTakesTheDefault)
{
  const auto message = stamped("geometry_msgs/msg/PoseStamped", "pose", pose());
  UiValue payload = qar_ui_model::make_default_value(*message);
  const auto changes = prepare_outgoing(payload, *message, facts());
  EXPECT_EQ(payload.find("header")->find("stamp")->find("sec")->as_int(), 1700000000);
  EXPECT_EQ(payload.find("header")->find("stamp")->find("nanosec")->as_int(), 123456789);
  EXPECT_EQ(payload.find("header")->find("frame_id")->as_string(), "base_link");
  ASSERT_FALSE(changes.empty());
  EXPECT_EQ(changes.front(), "header: stamp, frame 'base_link'");
}

TEST(ArOutgoing, AChosenFrameStays)
{
  const auto message = stamped("geometry_msgs/msg/PoseStamped", "pose", pose());
  UiValue payload = qar_ui_model::make_default_value(*message);
  payload.find("header")->set("frame_id", UiValue("odom"));
  const auto changes = prepare_outgoing(payload, *message, facts());
  EXPECT_EQ(payload.find("header")->find("frame_id")->as_string(), "odom");
  EXPECT_EQ(payload.find("header")->find("stamp")->find("sec")->as_int(), 1700000000);
  ASSERT_FALSE(changes.empty());
  EXPECT_EQ(changes.front(), "header: stamp");
}

TEST(ArOutgoing, TheStampOfANestedHeaderIsSetToo)
{
  // The goal of NavigateToPose carries its header inside `pose`.
  const auto goal = MessageDescriptionBuilder("nav2_msgs/action/NavigateToPose_Goal")
    .field(FieldDescription::nested("pose",
      stamped("geometry_msgs/msg/PoseStamped", "pose", pose()))).build();
  UiValue payload = qar_ui_model::make_default_value(*goal);
  const auto changes = prepare_outgoing(payload, *goal, facts());
  const UiValue * nested = payload.find("pose")->find("header");
  ASSERT_NE(nested, nullptr);
  EXPECT_EQ(nested->find("stamp")->find("sec")->as_int(), 1700000000);
  EXPECT_EQ(nested->find("frame_id")->as_string(), "base_link");
  ASSERT_FALSE(changes.empty());
  EXPECT_EQ(changes.front(), "pose.header: stamp, frame 'base_link'");
}

TEST(ArOutgoing, AMessageWithoutAHeaderIsLeftAlone)
{
  const auto message = vec3("geometry_msgs/msg/Vector3");
  UiValue payload = qar_ui_model::make_default_value(*message);
  payload.set("x", UiValue(0.5));
  const UiValue before = payload;
  EXPECT_TRUE(prepare_outgoing(payload, *message, facts()).empty());
  EXPECT_EQ(payload, before);
}

TEST(ArOutgoing, AnArrayOfHeadersIsLeftAlone)
{
  const auto message = MessageDescriptionBuilder("my_pkg/msg/Many")
    .field(FieldDescription::nested("headers", header()).unbounded_array()).build();
  UiValue payload = UiValue::object();
  UiValue list = UiValue::array();
  UiValue one = qar_ui_model::make_default_value(*header());
  list.push_back(one);
  payload.set("headers", list);
  EXPECT_TRUE(prepare_outgoing(payload, *message, facts()).empty());
  EXPECT_EQ(*payload.find("headers")->at(0), one);
}

TEST(ArOutgoing, AZeroCovarianceGetsTheDiagonalOfThePoseEstimate)
{
  const auto message = stamped(
    "geometry_msgs/msg/PoseWithCovarianceStamped", "pose", pose_with_covariance());
  UiValue payload = qar_ui_model::make_default_value(*message);
  prepare_outgoing(payload, *message, facts());
  const UiValue * covariance = payload.find("pose")->find("covariance");
  ASSERT_NE(covariance, nullptr);
  ASSERT_EQ(covariance->size(), 36u);
  EXPECT_DOUBLE_EQ(covariance->at(0)->as_double(), 0.25);
  EXPECT_DOUBLE_EQ(covariance->at(7)->as_double(), 0.25);
  EXPECT_DOUBLE_EQ(covariance->at(35)->as_double(), 0.06853891945200942);
  EXPECT_DOUBLE_EQ(covariance->at(1)->as_double(), 0.0);
  EXPECT_DOUBLE_EQ(covariance->at(14)->as_double(), 0.0);
}

TEST(ArOutgoing, ACovarianceThatSomebodySetStays)
{
  const auto message = stamped(
    "geometry_msgs/msg/PoseWithCovarianceStamped", "pose", pose_with_covariance());
  UiValue payload = qar_ui_model::make_default_value(*message);
  *payload.find("pose")->find("covariance")->at(21) = UiValue(0.5);
  prepare_outgoing(payload, *message, facts());
  const UiValue * covariance = payload.find("pose")->find("covariance");
  EXPECT_DOUBLE_EQ(covariance->at(21)->as_double(), 0.5);
  EXPECT_DOUBLE_EQ(covariance->at(0)->as_double(), 0.0);
}

TEST(ArOutgoing, AnOrientationThatWasNeverTouchedBecomesTheIdentity)
{
  const auto message = stamped("geometry_msgs/msg/PoseStamped", "pose", pose());
  UiValue payload = qar_ui_model::make_default_value(*message);
  const auto changes = prepare_outgoing(payload, *message, facts());
  EXPECT_DOUBLE_EQ(number_at(payload, "pose", "orientation", "w"), 1.0);
  bool named = false;
  for (const std::string & change : changes) {
    named = named || change == "pose.orientation: identity orientation";
  }
  EXPECT_TRUE(named);
}

TEST(ArOutgoing, AChosenOrientationStays)
{
  const auto message = stamped("geometry_msgs/msg/PoseStamped", "pose", pose());
  UiValue payload = qar_ui_model::make_default_value(*message);
  UiValue * orientation = payload.find("pose")->find("orientation");
  orientation->set("z", UiValue(0.7071067811865476));
  orientation->set("w", UiValue(0.7071067811865476));
  prepare_outgoing(payload, *message, facts());
  EXPECT_NEAR(number_at(payload, "pose", "orientation", "w"), 0.7071067811865476, 1e-12);
  EXPECT_NEAR(number_at(payload, "pose", "orientation", "z"), 0.7071067811865476, 1e-12);
}

TEST(ArOutgoing, ATopLevelQuaternionThatWasNeverTouchedBecomesTheIdentityToo)
{
  const auto message = quaternion();
  UiValue payload = qar_ui_model::make_default_value(*message);
  EXPECT_DOUBLE_EQ(number_at(payload, "w"), 0.0) << "an untouched draft is all zero";
  const auto changes = prepare_outgoing(payload, *message, facts());
  EXPECT_DOUBLE_EQ(number_at(payload, "x"), 0.0);
  EXPECT_DOUBLE_EQ(number_at(payload, "y"), 0.0);
  EXPECT_DOUBLE_EQ(number_at(payload, "z"), 0.0);
  EXPECT_DOUBLE_EQ(number_at(payload, "w"), 1.0);
  ASSERT_EQ(changes.size(), 1u);
  EXPECT_EQ(changes.front(), "orientation: identity orientation");

  // A chosen orientation stays, and a stamped quaternion is filled by its parent only once.
  UiValue chosen = qar_ui_model::make_default_value(*message);
  chosen.set("y", UiValue(0.7071067811865476));
  chosen.set("w", UiValue(0.7071067811865476));
  EXPECT_TRUE(prepare_outgoing(chosen, *message, facts()).empty());
  EXPECT_NEAR(number_at(chosen, "w"), 0.7071067811865476, 1e-12);
  const auto stamped_quaternion = stamped("geometry_msgs/msg/QuaternionStamped", "quaternion",
    quaternion());
  UiValue payload2 = qar_ui_model::make_default_value(*stamped_quaternion);
  const auto changes2 = prepare_outgoing(payload2, *stamped_quaternion, facts());
  EXPECT_DOUBLE_EQ(number_at(payload2, "quaternion", "w"), 1.0);
  int identities = 0;
  for (const std::string & change : changes2) {
    identities += change.find("identity orientation") != std::string::npos ? 1 : 0;
  }
  EXPECT_EQ(identities, 1);
}

TfTransformRecord record(const std::string & parent, const std::string & child)
{
  TfTransformRecord out;
  out.parent = parent;
  out.child = child;
  return out;
}

TfTreeModel tree()
{
  TfTreeModel model;
  model.apply(record("map", "odom"));
  model.apply(record("odom", "base_link"));
  model.apply(record("base_link", "laser"));
  model.apply(record("world", "arm_base"));
  return model;
}

TEST(ArOutgoing, TheFrameListStartsWithTheFixedFrameThenItsTreeThenTheOthers)
{
  const std::vector<std::string> frames = offered_frames(tree(), "odom");
  const std::vector<std::string> expected = {
    "odom", "base_link", "laser", "map", "arm_base", "world"};
  EXPECT_EQ(frames, expected);
}

TEST(ArOutgoing, TheFixedFrameIsOfferedEvenWhenTfDoesNotKnowIt)
{
  const std::vector<std::string> frames = offered_frames(TfTreeModel{}, "map");
  const std::vector<std::string> expected = {"map"};
  EXPECT_EQ(frames, expected);
  EXPECT_TRUE(offered_frames(TfTreeModel{}, "").empty());
}

TEST(ArOutgoing, TheFrameListIsCutAtTheLimitAndHasNoDoubles)
{
  TfTreeModel model;
  for (int i = 0; i < 100; ++i) {
    model.apply(record("root", "f" + std::to_string(1000 + i)));
  }
  const std::vector<std::string> frames = offered_frames(model, "/root");
  ASSERT_EQ(frames.size(), qar_rviz_streaming::kMaxOfferedFrames);
  EXPECT_EQ(frames.front(), "root");
  EXPECT_EQ(frames[1], "f1000");
  EXPECT_EQ(offered_frames(model, "root", 3).size(), 3u);
}

TEST(ArOutgoing, AZeroVelocityIsRecognisedWhateverItsHeaderSays)
{
  const auto message = stamped("geometry_msgs/msg/TwistStamped", "twist",
    MessageDescriptionBuilder("geometry_msgs/msg/Twist")
    .field(FieldDescription::nested("linear", vec3("geometry_msgs/msg/Vector3")))
    .field(FieldDescription::nested("angular", vec3("geometry_msgs/msg/Vector3"))).build());
  UiValue payload = qar_ui_model::make_default_value(*message);
  prepare_outgoing(payload, *message, facts());  // a stamp is a number, but not a motion
  EXPECT_TRUE(is_zero_command(payload));
  payload.find("twist")->find("angular")->set("z", UiValue(-0.1));
  EXPECT_FALSE(is_zero_command(payload));
}

TEST(ArOutgoing, AVelocityCommandStartsInBaseLinkWhenTfHasItElseInTheFixedFrame)
{
  EXPECT_EQ(default_draft_frame(true, tree(), "map"), "base_link");
  EXPECT_EQ(default_draft_frame(true, TfTreeModel{}, "map"), "map");
  EXPECT_EQ(default_draft_frame(false, tree(), "map"), "map");
  EXPECT_EQ(default_draft_frame(false, tree(), "/odom"), "odom");
}

MessageDescriptionPtr twist()
{
  return MessageDescriptionBuilder("geometry_msgs/msg/Twist")
         .field(FieldDescription::nested("linear", vec3("geometry_msgs/msg/Vector3")))
         .field(FieldDescription::nested("angular", vec3("geometry_msgs/msg/Vector3"))).build();
}

TEST(ArOutgoing, TheSummaryOfAVelocityNamesTheCommand)
{
  const auto message = twist();
  UiValue payload = qar_ui_model::make_default_value(*message);
  EXPECT_EQ(velocity_summary(payload, ""), "zero");
  payload.find("linear")->set("x", UiValue(0.3));
  payload.find("angular")->set("z", UiValue(-0.5));
  EXPECT_EQ(velocity_summary(payload, ""), "forward 0.30 m/s, strafe 0.00 m/s, turn -0.50 rad/s");
  payload.find("angular")->set("x", UiValue(0.1));
  EXPECT_EQ(
    velocity_summary(payload, ""),
    "forward 0.30 m/s, strafe 0.00 m/s, turn -0.50 rad/s, other axes not zero");
  // A value that rounds to zero is never written as -0.00.
  UiValue tiny = qar_ui_model::make_default_value(*message);
  tiny.find("linear")->set("y", UiValue(-0.0001));
  tiny.find("linear")->set("x", UiValue(0.2));
  EXPECT_EQ(velocity_summary(tiny, ""), "forward 0.20 m/s, strafe 0.00 m/s, turn 0.00 rad/s");
}

TEST(ArOutgoing, TheSummaryOfAStampedVelocityReadsTheTwistInside)
{
  const auto message = stamped("geometry_msgs/msg/TwistStamped", "twist", twist());
  UiValue payload = qar_ui_model::make_default_value(*message);
  prepare_outgoing(payload, *message, facts());
  EXPECT_EQ(velocity_summary(payload, "twist"), "zero");
  payload.find("twist")->find("linear")->set("y", UiValue(0.15));
  EXPECT_EQ(
    velocity_summary(payload, "twist"), "forward 0.00 m/s, strafe 0.15 m/s, turn 0.00 rad/s");
}

TEST(ArOutgoing, AJogSetsOneAxisOfTheDefaultMessage)
{
  const auto message = twist();
  const JogSpeeds speeds{0.10, 0.05, 0.30};
  struct Row
  {
    const char * direction;
    const char * group;
    const char * axis;
    double value;
  };
  const Row rows[] = {
    {"forward", "linear", "x", 0.10}, {"back", "linear", "x", -0.10},
    {"strafe_left", "linear", "y", 0.05}, {"strafe_right", "linear", "y", -0.05},
    {"turn_left", "angular", "z", 0.30}, {"turn_right", "angular", "z", -0.30}};
  for (const Row & row : rows) {
    UiValue out;
    std::string error;
    ASSERT_TRUE(jog_command(*message, "", row.direction, speeds, nullptr, out, error))
      << row.direction << ": " << error;
    EXPECT_DOUBLE_EQ(out.find(row.group)->find(row.axis)->as_double(), row.value) << row.direction;
    EXPECT_FALSE(is_zero_command(out)) << row.direction;
    // Every other number stays zero: the command is one axis.
    out.find(row.group)->set(row.axis, UiValue(0.0));
    EXPECT_TRUE(is_zero_command(out)) << row.direction;
  }
}

TEST(ArOutgoing, ACurveIsForwardAtTheForwardSpeedWithHalfTheTurnRate)
{
  const auto message = twist();
  for (const JogSpeeds & speeds :
    {JogSpeeds{0.10, 0.05, 0.30}, JogSpeeds{0.25, 0.15, 0.60}, JogSpeeds{0.50, 0.25, 1.00}})
  {
    UiValue left;
    UiValue right;
    std::string error;
    ASSERT_TRUE(jog_command(*message, "", "curve_left", speeds, nullptr, left, error)) << error;
    ASSERT_TRUE(jog_command(*message, "", "curve_right", speeds, nullptr, right, error)) << error;
    EXPECT_DOUBLE_EQ(left.find("linear")->find("x")->as_double(), speeds.forward);
    EXPECT_DOUBLE_EQ(right.find("linear")->find("x")->as_double(), speeds.forward);
    EXPECT_DOUBLE_EQ(left.find("angular")->find("z")->as_double(), 0.5 * speeds.turn);
    EXPECT_DOUBLE_EQ(right.find("angular")->find("z")->as_double(), -0.5 * speeds.turn);
    // Nothing else moves: strafe stays zero, and the turn is gentler than the turn button.
    EXPECT_DOUBLE_EQ(left.find("linear")->find("y")->as_double(), 0.0);
    EXPECT_DOUBLE_EQ(right.find("linear")->find("y")->as_double(), 0.0);
    EXPECT_FALSE(is_zero_command(left));
  }
  UiValue out;
  std::string error;
  ASSERT_TRUE(jog_command(
    *message, "", "curve_left", JogSpeeds{0.10, 0.05, 0.30}, nullptr, out, error)) << error;
  EXPECT_EQ(
    velocity_summary(out, ""), "forward 0.10 m/s, strafe 0.00 m/s, turn 0.15 rad/s");
}

TEST(ArOutgoing, ACurveOfAStampedVelocityHasTheFrameAndBothAxes)
{
  const auto message = stamped("geometry_msgs/msg/TwistStamped", "twist", twist());
  UiValue draft = qar_ui_model::make_default_value(*message);
  draft.find("header")->set("frame_id", UiValue(std::string("base_link")));
  UiValue out;
  std::string error;
  ASSERT_TRUE(jog_command(
    *message, "twist", "curve_right", JogSpeeds{0.10, 0.05, 0.30}, &draft, out, error)) << error;
  EXPECT_EQ(out.find("header")->find("frame_id")->as_string(), "base_link");
  EXPECT_EQ(
    velocity_summary(out, "twist"), "forward 0.10 m/s, strafe 0.00 m/s, turn -0.15 rad/s");
}

TEST(ArOutgoing, AJogOfAStampedVelocityCopiesTheHeaderOfTheDraft)
{
  const auto message = stamped("geometry_msgs/msg/TwistStamped", "twist", twist());
  UiValue draft = qar_ui_model::make_default_value(*message);
  draft.find("header")->set("frame_id", UiValue(std::string("base_link")));
  UiValue out;
  std::string error;
  ASSERT_TRUE(jog_command(
    *message, "twist", "turn_left", JogSpeeds{0.10, 0.05, 0.30}, &draft, out, error)) << error;
  EXPECT_EQ(out.find("header")->find("frame_id")->as_string(), "base_link");
  EXPECT_DOUBLE_EQ(out.find("twist")->find("angular")->find("z")->as_double(), 0.30);
  EXPECT_EQ(velocity_summary(out, "twist"), "forward 0.00 m/s, strafe 0.00 m/s, turn 0.30 rad/s");
}

TEST(ArOutgoing, AJogRefusesAnUnknownDirectionAndAMessageWithoutTheAxis)
{
  const auto message = twist();
  UiValue out = UiValue(1.0);
  std::string error;
  EXPECT_FALSE(jog_command(*message, "", "up", JogSpeeds{1, 1, 1}, nullptr, out, error));
  EXPECT_NE(error.find("unknown jog direction"), std::string::npos);
  EXPECT_TRUE(out.is_number());  // the output stays as it was
  const auto pose_message = pose();
  EXPECT_FALSE(jog_command(*pose_message, "", "forward", JogSpeeds{1, 1, 1}, nullptr, out, error));
  EXPECT_NE(error.find("no linear.x"), std::string::npos);
}

}  // namespace
