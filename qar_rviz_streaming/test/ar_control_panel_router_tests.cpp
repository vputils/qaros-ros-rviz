// Copyright 2026 QuaternAR
// SPDX-License-Identifier: MIT
//
// The router of the AR control page: a control frame from a browser in a headset becomes a
// command, or a refusal with its reason. Nothing in the frame is trusted.

#include "qar_rviz_streaming/ar_control_panel_router.hpp"

#include <string>
#include <utility>
#include <vector>

#include <gtest/gtest.h>

#include "qar_rviz_streaming/ar_control_panel_model.hpp"

namespace
{

using qar_rviz_streaming::ArCopySize;
using qar_rviz_streaming::ArPickMode;
using qar_rviz_streaming::ControlPanelCommandKind;
using qar_rviz_streaming::ControlPanelRouting;
using qar_rviz_streaming::ControlTab;
using qar_rviz_streaming::route_control_panel_event;
using qar_rviz_streaming::ToolView;
using qar_rviz_streaming::TopicsFilter;
using qar_ui_model::UiValue;
namespace ac = qar_rviz_streaming::ar_control;
using Kind = ControlPanelCommandKind;

ControlPanelRouting route(
  const std::string & control, const std::string & action, UiValue value = UiValue())
{
  qar_ui_model::ControlBody body;
  body.control = control;
  body.action = action;
  body.value = std::move(value);
  return route_control_panel_event(body);
}

void expect_refused(const ControlPanelRouting & routing, const std::string & fragment)
{
  EXPECT_FALSE(routing.ok);
  EXPECT_NE(routing.error.find(fragment), std::string::npos)
    << "'" << routing.error << "' does not say '" << fragment << "'";
  EXPECT_EQ(routing.command.kind, Kind::None);
}

}  // namespace

TEST(ArControlPanelRouter, TheTabChoiceGivesSetTabWithItsWord)
{
  const struct
  {
    const char * word;
    ControlTab tab;
  } cases[] = {{"panels", ControlTab::Panels}, {"tools", ControlTab::Tools},
    {"topics", ControlTab::Topics}};
  for (const auto & c : cases) {
    const ControlPanelRouting r = route("cp_tabs", ac::kActionTab, UiValue(c.word));
    ASSERT_TRUE(r.ok) << c.word << ": " << r.error;
    EXPECT_EQ(r.command.kind, Kind::SetTab);
    EXPECT_EQ(r.command.tab, c.tab);
  }
  expect_refused(route("cp_tabs", ac::kActionTab, UiValue("Panels")), "not a tab: 'Panels'");
  expect_refused(route("cp_tabs", ac::kActionTab, UiValue(1)), "not a tab: '1'");
  expect_refused(route("cp_tabs", ac::kActionTab), "not a tab: 'null'");
  EXPECT_TRUE(route("cp_tabs", "", UiValue("tools")).ok)
    << "no action named reads as the declared one";
}

TEST(ArControlPanelRouter, ThePagerButtonsGivePageStepAndAFrameCannotSwapTheirDirections)
{
  const ControlPanelRouting prev = route("cp_page_prev", ac::kActionPage, UiValue("prev"));
  ASSERT_TRUE(prev.ok) << prev.error;
  EXPECT_EQ(prev.command.kind, Kind::PageStep);
  EXPECT_EQ(prev.command.page_step, -1);
  const ControlPanelRouting next = route("cp_page_next", ac::kActionPage, UiValue("next"));
  ASSERT_TRUE(next.ok) << next.error;
  EXPECT_EQ(next.command.page_step, 1);
  expect_refused(route("cp_page_prev", ac::kActionPage, UiValue("next")), "not a page step");
  expect_refused(route("cp_page_next", ac::kActionPage, UiValue("prev")), "not a page step");
  expect_refused(route("cp_page_next", ac::kActionPage, UiValue("up")), "not a page step: 'up'");
  expect_refused(route("cp_page_next", ac::kActionPage), "not a page step: 'null'");
  expect_refused(route("cp_page_text", ac::kActionPage, UiValue("next")), "has no action");
}

TEST(ArControlPanelRouter, AToolButtonGivesOpenToolWithItsSlot)
{
  for (std::size_t slot : {0u, 1u, 7u, 11u}) {
    const ControlPanelRouting r = route("cp_tool_" + std::to_string(slot), ac::kActionToolOpen);
    ASSERT_TRUE(r.ok) << slot << ": " << r.error;
    EXPECT_EQ(r.command.kind, Kind::OpenTool);
    EXPECT_EQ(r.command.slot, slot);
  }
  expect_refused(route("cp_tool_12", ac::kActionToolOpen), "unknown control 'cp_tool_12'");
  expect_refused(route("cp_tool_007", ac::kActionToolOpen), "unknown control");
  expect_refused(route("cp_tool_-1", ac::kActionToolOpen), "unknown control");
  expect_refused(route("cp_tool_name", ac::kActionToolOpen), "has no action");
  EXPECT_FALSE(qar_rviz_streaming::control_command_is_deferred(Kind::OpenTool));
}

TEST(ArControlPanelRouter, TheBackButtonOfAToolGivesToolBack)
{
  const ControlPanelRouting r = route("cp_tool_back", ac::kActionToolBack);
  ASSERT_TRUE(r.ok) << r.error;
  EXPECT_EQ(r.command.kind, Kind::ToolBack);
  expect_refused(route("cp_tool_back", ac::kActionToolOpen), "declares action 'cp.tool.back'");
}

TEST(ArControlPanelRouter, BothViewChoicesOfAToolGiveSetToolViewWithTheWord)
{
  for (const char * id : {"cp_tool_view3", "cp_tool_view2"}) {
    for (const auto & pair : std::vector<std::pair<const char *, ToolView>>{
        {"controls", ToolView::Controls}, {"text", ToolView::Text},
        {"animation", ToolView::Animation}})
    {
      const ControlPanelRouting r = route(id, ac::kActionToolView, UiValue(pair.first));
      ASSERT_TRUE(r.ok) << id << " " << pair.first << ": " << r.error;
      EXPECT_EQ(r.command.kind, Kind::SetToolView);
      EXPECT_EQ(r.command.tool_view, pair.second);
    }
    expect_refused(route(id, ac::kActionToolView, UiValue("video")), "not a tool view: 'video'");
    expect_refused(route(id, ac::kActionToolView, UiValue(true)), "not a tool view: 'true'");
  }
}

TEST(ArControlPanelRouter, ArmingTheOpenToolGivesArmToolWithOnOrOff)
{
  const ControlPanelRouting on = route("cp_pick_arm", ac::kActionPickArm, UiValue("armed"));
  ASSERT_TRUE(on.ok) << on.error;
  EXPECT_EQ(on.command.kind, Kind::ArmTool);
  EXPECT_TRUE(on.command.on);
  const ControlPanelRouting off = route("cp_pick_arm", ac::kActionPickArm, UiValue("off"));
  ASSERT_TRUE(off.ok) << off.error;
  EXPECT_FALSE(off.command.on);
  expect_refused(
    route("cp_pick_arm", ac::kActionPickArm, UiValue("point")), "not a pick arming: 'point'");
  expect_refused(route("cp_pick_arm", ac::kActionPickArm, UiValue(true)), "not a pick arming");
  expect_refused(route("cp_pick_arm", ac::kActionPickArm), "not a pick arming: 'null'");
  // The old choice of a pick mode is gone from the page.
  expect_refused(
    route("cp_pick_mode", "cp.pick.mode", UiValue("point")), "unknown control 'cp_pick_mode'");
}

TEST(ArControlPanelRouter, TheOffButtonOfTheStripGivesSetPickModeOff)
{
  const ControlPanelRouting r = route("cp_pick_off", ac::kActionPickOff);
  ASSERT_TRUE(r.ok) << r.error;
  EXPECT_EQ(r.command.kind, Kind::SetPickMode);
  EXPECT_EQ(r.command.pick_mode, ArPickMode::Off);
  EXPECT_TRUE(route("cp_pick_off", "").ok);
}

TEST(ArControlPanelRouter, ConfirmAndCancelTakeNoValue)
{
  const ControlPanelRouting confirm = route("cp_pick_confirm", ac::kActionPickConfirm);
  ASSERT_TRUE(confirm.ok) << confirm.error;
  EXPECT_EQ(confirm.command.kind, Kind::ConfirmPick);
  const ControlPanelRouting cancel = route("cp_pick_cancel", ac::kActionPickCancel);
  ASSERT_TRUE(cancel.ok) << cancel.error;
  EXPECT_EQ(cancel.command.kind, Kind::CancelPick);
  // A frame cannot turn Confirm into Cancel by naming the other action.
  expect_refused(
    route("cp_pick_confirm", ac::kActionPickCancel),
    "control 'cp_pick_confirm' declares action 'cp.pick.confirm' but the event named "
    "'cp.pick.cancel'");
  EXPECT_FALSE(qar_rviz_streaming::control_command_is_deferred(Kind::ConfirmPick));
}

TEST(ArControlPanelRouter, ASwitchOfAPanelGivesSetPanelOnWithItsSlot)
{
  const ControlPanelRouting r = route("cp_panel_3", ac::kActionPanelToggle, UiValue(true));
  ASSERT_TRUE(r.ok) << r.error;
  EXPECT_EQ(r.command.kind, Kind::SetPanelOn);
  EXPECT_EQ(r.command.slot, 3u);
  EXPECT_TRUE(r.command.on);
  const ControlPanelRouting off = route("cp_panel_0", ac::kActionPanelToggle, UiValue(false));
  ASSERT_TRUE(off.ok);
  EXPECT_FALSE(off.command.on);
}

TEST(ArControlPanelRouter, SlotNineIsAcceptedAndSlotTenIsRefused)
{
  EXPECT_TRUE(route("cp_panel_9", ac::kActionPanelToggle, UiValue(true)).ok);
  expect_refused(route("cp_panel_10", ac::kActionPanelToggle, UiValue(true)), "unknown control");
  expect_refused(route("cp_panel_16", ac::kActionPanelToggle, UiValue(true)), "unknown control");
  expect_refused(route("cp_panel_", ac::kActionPanelToggle, UiValue(true)), "unknown control");
}

TEST(ArControlPanelRouter, ASwitchNeedsABoolean)
{
  expect_refused(
    route("cp_panel_1", ac::kActionPanelToggle, UiValue("on")), "a panel switch needs on or off");
  expect_refused(route("cp_panel_1", ac::kActionPanelToggle), "a panel switch needs on or off");
  expect_refused(
    route("cp_pick_topic_1", ac::kActionPickTopic, UiValue(1)), "a topic switch needs on or off");
  expect_refused(
    route("cp_topic_1", ac::kActionTopicToggle, UiValue("x")), "a topic switch needs on or off");
  expect_refused(route("cp_tf_on", ac::kActionTfOn, UiValue(1)), "a TF switch needs on or off");
  expect_refused(route("cp_topics_shown", ac::kActionTopicsShown, UiValue("on")),
    "a Topics panel switch needs on or off");
}

TEST(ArControlPanelRouter, ATopicSwitchOfAPickToolGivesSetPickTopicWithItsSlot)
{
  for (std::size_t slot = 0; slot < ac::kPickTopicSlots; ++slot) {
    const ControlPanelRouting r =
      route("cp_pick_topic_" + std::to_string(slot), ac::kActionPickTopic, UiValue(true));
    ASSERT_TRUE(r.ok) << slot << ": " << r.error;
    EXPECT_EQ(r.command.kind, Kind::SetPickTopic);
    EXPECT_EQ(r.command.slot, slot);
    EXPECT_TRUE(r.command.on);
  }
  expect_refused(route("cp_pick_topic_4", ac::kActionPickTopic, UiValue(true)), "unknown control");
  // The line "Publishes to" shows something and sends nothing.
  expect_refused(route("cp_pick_topic", ac::kActionPickTopic, UiValue(true)), "has no action");
}

TEST(ArControlPanelRouter, TheSizeChoiceOfTheQtPanelsGivesSetArCopySizeWithTheWord)
{
  const ControlPanelRouting enlarged =
    route("cp_ar_copy_size", ac::kActionArCopySize, UiValue("enlarged"));
  ASSERT_TRUE(enlarged.ok) << enlarged.error;
  EXPECT_EQ(enlarged.command.kind, Kind::SetArCopySize);
  EXPECT_EQ(enlarged.command.ar_copy_size, ArCopySize::Enlarged);
  const ControlPanelRouting native =
    route("cp_ar_copy_size", ac::kActionArCopySize, UiValue("native"));
  ASSERT_TRUE(native.ok) << native.error;
  EXPECT_EQ(native.command.ar_copy_size, ArCopySize::Native);
  expect_refused(
    route("cp_ar_copy_size", ac::kActionArCopySize, UiValue("huge")),
    "not a Qt panel size: 'huge'");
  expect_refused(
    route("cp_ar_copy_size", ac::kActionArCopySize, UiValue(2)), "not a Qt panel size: '2'");
  expect_refused(
    route("cp_ar_copy_size", ac::kActionArCopySize, UiValue("Enlarged")),
    "not a Qt panel size");
}

TEST(ArControlPanelRouter, TheSwitchesOfTheTopicsTabGiveTheirCommands)
{
  const ControlPanelRouting tf = route("cp_tf_on", ac::kActionTfOn, UiValue(true));
  ASSERT_TRUE(tf.ok) << tf.error;
  EXPECT_EQ(tf.command.kind, Kind::SetTfOn);
  EXPECT_TRUE(tf.command.on);
  const ControlPanelRouting shown =
    route("cp_topics_shown", ac::kActionTopicsShown, UiValue(false));
  ASSERT_TRUE(shown.ok) << shown.error;
  EXPECT_EQ(shown.command.kind, Kind::SetTopicsPanelShown);
  EXPECT_FALSE(shown.command.on);
  for (std::size_t slot = 0; slot < ac::kListSlots; ++slot) {
    const ControlPanelRouting r =
      route("cp_topic_" + std::to_string(slot), ac::kActionTopicToggle, UiValue(true));
    ASSERT_TRUE(r.ok) << slot << ": " << r.error;
    EXPECT_EQ(r.command.kind, Kind::SetTopicOn);
    EXPECT_EQ(r.command.slot, slot);
  }
  expect_refused(route("cp_topic_5", ac::kActionTopicToggle, UiValue(true)), "unknown control");
}

TEST(ArControlPanelRouter, TheFilterChoiceGivesSetTopicsFilterWithItsWord)
{
  const struct
  {
    const char * word;
    TopicsFilter filter;
  } cases[] = {{"all", TopicsFilter::All}, {"view", TopicsFilter::WithView},
    {"chosen", TopicsFilter::Chosen}};
  for (const auto & c : cases) {
    const ControlPanelRouting r =
      route("cp_topics_filter", ac::kActionTopicsFilter, UiValue(c.word));
    ASSERT_TRUE(r.ok) << c.word << ": " << r.error;
    EXPECT_EQ(r.command.kind, Kind::SetTopicsFilter);
    EXPECT_EQ(r.command.filter, c.filter);
  }
  expect_refused(route("cp_topics_filter", ac::kActionTopicsFilter, UiValue("with a view")),
    "not a topic filter: 'with a view'");
}

TEST(ArControlPanelRouter, AGroupButtonAndASubGroupButtonGiveOpenGroupFromTheirList)
{
  for (std::size_t slot = 0; slot < ac::kGroupSlots; ++slot) {
    const ControlPanelRouting r = route("cp_group_" + std::to_string(slot), ac::kActionGroupOpen);
    ASSERT_TRUE(r.ok) << slot << ": " << r.error;
    EXPECT_EQ(r.command.kind, Kind::OpenGroup);
    EXPECT_EQ(r.command.slot, slot);
    EXPECT_FALSE(r.command.from_list);
  }
  for (std::size_t slot = 0; slot < ac::kListSlots; ++slot) {
    const ControlPanelRouting r = route("cp_sub_" + std::to_string(slot), ac::kActionGroupOpenSub);
    ASSERT_TRUE(r.ok) << slot << ": " << r.error;
    EXPECT_EQ(r.command.kind, Kind::OpenGroup);
    EXPECT_EQ(r.command.slot, slot);
    EXPECT_TRUE(r.command.from_list);
  }
  expect_refused(route("cp_group_8", ac::kActionGroupOpen), "unknown control");
  expect_refused(route("cp_sub_5", ac::kActionGroupOpenSub), "unknown control");
  // A sub-group button cannot pose as a group button, nor the other way round.
  expect_refused(route("cp_sub_0", ac::kActionGroupOpen), "declares action 'cp.group.open_sub'");
  expect_refused(route("cp_group_0", ac::kActionGroupOpenSub), "declares action 'cp.group.open'");
  const ControlPanelRouting back = route("cp_group_back", ac::kActionGroupBack);
  ASSERT_TRUE(back.ok) << back.error;
  EXPECT_EQ(back.command.kind, Kind::GroupBack);
  expect_refused(route("cp_group_name", ac::kActionGroupBack), "has no action");
}

TEST(ArControlPanelRouter, WhatOnlyShowsSomethingHasNoAction)
{
  for (const char * id : {"cp_conn", "cp_answer", "cp_notice_line", "cp_pick_caption",
      "cp_tool_name",
      "cp_help_0", "cp_page_text", "cp_topics_empty", "cp_more_topics",
      "cp_status", "cp_tab_panels", "cp_tools_grid", "cp_prow_0", "cp_anim_pose", "qar_control"})
  {
    expect_refused(route(id, ""), "control '" + std::string(id) + "' has no action");
  }
}

TEST(ArControlPanelRouter, AnUnknownControlIsRefusedWithAPrintableEcho)
{
  expect_refused(route("", ""), "control event names no widget");
  expect_refused(route("cp_nonsense", "x"), "unknown control 'cp_nonsense'");
  expect_refused(route("cp_peers", "x"), "unknown control 'cp_peers'");
  expect_refused(route("cp_error", "x"), "unknown control 'cp_error'");
  const ControlPanelRouting odd = route("cp_\xc3\xa9\x01" + std::string(80, 'x'), "x");
  EXPECT_FALSE(odd.ok);
  EXPECT_NE(odd.error.find("cp_??"), std::string::npos) << odd.error;
  EXPECT_NE(odd.error.find("..."), std::string::npos) << "a long id is cut";
  EXPECT_LT(odd.error.size(), 80u);
  for (const char c : odd.error) {
    EXPECT_TRUE(c >= 0x20 && c < 0x7f) << "printable ASCII only";
  }
}

TEST(ArControlPanelRouter, AForeignActionIsRefusedAndAnEmptyOneReadsAsTheDeclared)
{
  expect_refused(
    route("cp_panel_1", ac::kActionToolOpen, UiValue(true)),
    "control 'cp_panel_1' declares action 'cp.panel.toggle' but the event named 'cp.tool.open'");
  expect_refused(route("cp_tabs", "cp.page", UiValue("tools")), "declares action 'cp.tab'");
  expect_refused(route("cp_tool_0", "x\xc3\xa9"), "but the event named 'x??'");
  EXPECT_TRUE(route("cp_panel_1", "", UiValue(true)).ok);
  EXPECT_TRUE(route("cp_tool_0", "").ok);
}

TEST(ArControlPanelRouter, TheDeferredKindsAreTheOnesThatCallQarosOrChangeTheTopicsPanel)
{
  for (const Kind kind : {Kind::SetPanelOn, Kind::SetToolOn, Kind::SetTfOn,
      Kind::SetTopicsPanelShown, Kind::SetTopicOn, Kind::SetTopicWritable})
  {
    EXPECT_TRUE(qar_rviz_streaming::control_command_is_deferred(kind))
      << qar_rviz_streaming::to_string(kind);
  }
  for (const Kind kind : {Kind::None, Kind::SetPickMode, Kind::ConfirmPick, Kind::CancelPick,
      Kind::SetPickTopic, Kind::SetArCopySize, Kind::SetTab, Kind::PageStep, Kind::OpenTool,
      Kind::ToolBack, Kind::SetToolView, Kind::ArmTool, Kind::SetTopicsFilter, Kind::OpenGroup,
      Kind::GroupBack, Kind::SetAutoConfirm})
  {
    EXPECT_FALSE(qar_rviz_streaming::control_command_is_deferred(kind))
      << qar_rviz_streaming::to_string(kind);
  }
}

TEST(ArControlPanelRouter, TheWordsOfTheKindsAndOfThePickModesAreStable)
{
  using qar_rviz_streaming::to_string;
  EXPECT_STREQ(to_string(Kind::None), "none");
  EXPECT_STREQ(to_string(Kind::SetPickMode), "set_pick_mode");
  EXPECT_STREQ(to_string(Kind::SetArCopySize), "set_ar_copy_size");
  EXPECT_STREQ(to_string(Kind::SetTab), "set_tab");
  EXPECT_STREQ(to_string(Kind::PageStep), "page_step");
  EXPECT_STREQ(to_string(Kind::OpenTool), "open_tool");
  EXPECT_STREQ(to_string(Kind::ToolBack), "tool_back");
  EXPECT_STREQ(to_string(Kind::SetToolView), "set_tool_view");
  EXPECT_STREQ(to_string(Kind::ArmTool), "arm_tool");
  EXPECT_STREQ(to_string(Kind::SetTfOn), "set_tf_on");
  EXPECT_STREQ(to_string(Kind::SetTopicsPanelShown), "set_topics_panel_shown");
  EXPECT_STREQ(to_string(Kind::SetTopicsFilter), "set_topics_filter");
  EXPECT_STREQ(to_string(Kind::OpenGroup), "open_group");
  EXPECT_STREQ(to_string(Kind::GroupBack), "group_back");
  EXPECT_STREQ(to_string(Kind::SetTopicOn), "set_topic_on");
  EXPECT_STREQ(to_string(Kind::SetAutoConfirm), "set_auto_confirm");
  EXPECT_STREQ(to_string(Kind::SetTopicWritable), "set_topic_writable");

  for (const ArPickMode mode :
    {ArPickMode::Off, ArPickMode::Point, ArPickMode::NavGoal, ArPickMode::InitialPose})
  {
    ArPickMode back = ArPickMode::Off;
    ASSERT_TRUE(qar_rviz_streaming::ar_pick_mode_from_string(to_string(mode), back));
    EXPECT_EQ(back, mode);
  }
  EXPECT_STREQ(to_string(ArPickMode::InitialPose), "initial_pose");
  ArPickMode mode = ArPickMode::Point;
  EXPECT_FALSE(qar_rviz_streaming::ar_pick_mode_from_string("rectangle", mode));
  EXPECT_FALSE(qar_rviz_streaming::ar_pick_mode_from_string("Point", mode));
  EXPECT_EQ(mode, ArPickMode::Point);
}

// --- What a press on a topic switch means --------------------------------------------------------

namespace
{

using qar_rviz_streaming::plan_pick_topic_switch;
using qar_rviz_streaming::PickTopicSwitchFacts;
using qar_rviz_streaming::PickTopicSwitchPlan;

/// The page of the Publish Point tool is open; the 2D Goal Pose tool is armed.
PickTopicSwitchFacts another_tool_armed()
{
  PickTopicSwitchFacts facts;
  facts.tool_mode = ArPickMode::Point;
  facts.armed_mode = ArPickMode::NavGoal;
  facts.option_count = 3;
  facts.chosen_index = 0;
  return facts;
}

}  // namespace

TEST(ArControlPanelPickTopicSwitch, TurningOnATopicOfAToolThatIsOffArmsItAndEndsTheArmedMode)
{
  const PickTopicSwitchPlan plan = plan_pick_topic_switch(another_tool_armed(), 1, true);
  ASSERT_TRUE(plan.ok) << plan.error;
  EXPECT_EQ(plan.mode, ArPickMode::Point);
  EXPECT_EQ(plan.option, 1u);
  EXPECT_TRUE(plan.set_topic);
  EXPECT_TRUE(plan.arm);
  EXPECT_EQ(plan.disarm, ArPickMode::NavGoal);
  EXPECT_FALSE(plan.disarm_desktop_mode);
  EXPECT_FALSE(plan.resync);
}

TEST(ArControlPanelPickTopicSwitch, TheTopicInForceOfAToolThatIsOffArmsItWithoutSettingTheTopic)
{
  const PickTopicSwitchPlan plan = plan_pick_topic_switch(another_tool_armed(), 0, true);
  ASSERT_TRUE(plan.ok) << plan.error;
  EXPECT_FALSE(plan.set_topic);
  EXPECT_TRUE(plan.arm);
  EXPECT_EQ(plan.disarm, ArPickMode::NavGoal);
}

TEST(ArControlPanelPickTopicSwitch, NothingArmedArmsWithoutEndingAnything)
{
  PickTopicSwitchFacts facts = another_tool_armed();
  facts.armed_mode = ArPickMode::Off;
  const PickTopicSwitchPlan plan = plan_pick_topic_switch(facts, 2, true);
  ASSERT_TRUE(plan.ok) << plan.error;
  EXPECT_TRUE(plan.arm);
  EXPECT_TRUE(plan.set_topic);
  EXPECT_EQ(plan.disarm, ArPickMode::Off);
  EXPECT_FALSE(plan.disarm_desktop_mode);
}

TEST(ArControlPanelPickTopicSwitch, TheArmedToolChoosesItsTopicAndIsNotArmedAgain)
{
  PickTopicSwitchFacts facts = another_tool_armed();
  facts.armed_mode = ArPickMode::Point;
  const PickTopicSwitchPlan plan = plan_pick_topic_switch(facts, 2, true);
  ASSERT_TRUE(plan.ok) << plan.error;
  EXPECT_TRUE(plan.set_topic);
  EXPECT_FALSE(plan.arm);
  EXPECT_EQ(plan.disarm, ArPickMode::Off);
  // A pick of its own that waits is no obstacle: the topic change drops it, as it always did.
  facts.pick_pending = true;
  EXPECT_TRUE(plan_pick_topic_switch(facts, 1, true).ok);
}

TEST(ArControlPanelPickTopicSwitch, AModeOfTheDesktopIsEndedByTheArming)
{
  PickTopicSwitchFacts facts = another_tool_armed();
  facts.armed_mode = ArPickMode::Off;
  facts.armed_other = true;
  const PickTopicSwitchPlan plan = plan_pick_topic_switch(facts, 1, true);
  ASSERT_TRUE(plan.ok) << plan.error;
  EXPECT_TRUE(plan.arm);
  EXPECT_TRUE(plan.disarm_desktop_mode);
  EXPECT_EQ(plan.disarm, ArPickMode::Off);
}

TEST(ArControlPanelPickTopicSwitch, AWaitingPickOfAnotherModeIsNotDroppedSilently)
{
  PickTopicSwitchFacts facts = another_tool_armed();
  facts.pick_pending = true;
  PickTopicSwitchPlan plan = plan_pick_topic_switch(facts, 1, true);
  EXPECT_FALSE(plan.ok);
  EXPECT_EQ(plan.error, ac::kRefusalConfirmFirst);
  EXPECT_FALSE(plan.arm);
  EXPECT_EQ(plan.disarm, ArPickMode::Off);
  // A waiting pick of the desktop's own mode is no different.
  facts.armed_mode = ArPickMode::Off;
  facts.armed_other = true;
  plan = plan_pick_topic_switch(facts, 1, true);
  EXPECT_FALSE(plan.ok);
  EXPECT_EQ(plan.error, ac::kRefusalConfirmFirst);
}

TEST(ArControlPanelPickTopicSwitch, TheArmedSwitchRefusesWhileAnotherToolsPickWaits)
{
  using qar_rviz_streaming::pick_arm_refusal;
  PickTopicSwitchFacts facts = another_tool_armed();
  EXPECT_TRUE(pick_arm_refusal(facts).empty()) << "nothing waits: arming goes on";
  facts.pick_pending = true;
  EXPECT_EQ(pick_arm_refusal(facts), ac::kRefusalConfirmFirst);
  // A waiting pick of the desktop's own mode is no different.
  facts.armed_mode = ArPickMode::Off;
  facts.armed_other = true;
  EXPECT_EQ(pick_arm_refusal(facts), ac::kRefusalConfirmFirst);
  // The tool that is armed and holds the pick is pressed again: no refusal.
  facts.armed_mode = ArPickMode::Point;
  facts.armed_other = false;
  EXPECT_TRUE(pick_arm_refusal(facts).empty());
  // No tool open: nothing to refuse here (the host refuses that case itself).
  facts.tool_mode = ArPickMode::Off;
  facts.armed_mode = ArPickMode::NavGoal;
  EXPECT_TRUE(pick_arm_refusal(facts).empty());
}

TEST(ArControlPanelPickTopicSwitch, TurningASwitchOffChangesNothing)
{
  const PickTopicSwitchPlan plan = plan_pick_topic_switch(another_tool_armed(), 0, false);
  ASSERT_TRUE(plan.ok) << plan.error;
  EXPECT_TRUE(plan.resync);
  EXPECT_FALSE(plan.arm);
  EXPECT_FALSE(plan.set_topic);
  EXPECT_EQ(plan.disarm, ArPickMode::Off);
}

TEST(ArControlPanelPickTopicSwitch, ASlotWithoutATopicOrWithoutAPickToolIsRefused)
{
  PickTopicSwitchPlan plan = plan_pick_topic_switch(another_tool_armed(), 3, true);
  EXPECT_FALSE(plan.ok);
  EXPECT_EQ(plan.error, ac::kRefusalNoTopicInSlot);
  PickTopicSwitchFacts many = another_tool_armed();
  many.option_count = 9;
  plan = plan_pick_topic_switch(many, ac::kPickTopicSlots, true);
  EXPECT_FALSE(plan.ok) << "the page has four switches whatever the host holds";
  EXPECT_EQ(plan.error, ac::kRefusalNoTopicInSlot);

  PickTopicSwitchFacts none;
  none.option_count = 2;
  plan = plan_pick_topic_switch(none, 0, true);
  EXPECT_FALSE(plan.ok);
  EXPECT_EQ(plan.error, ac::kRefusalNoPickTool);
  // A mode of the desktop and no pick tool open: nothing to choose a topic of.
  none.armed_other = true;
  EXPECT_EQ(plan_pick_topic_switch(none, 0, true).error, ac::kRefusalNoPickTool);
}

TEST(ArControlPanelPickTopicSwitch, WithNoPickToolOpenThePressMeansTheArmedMode)
{
  PickTopicSwitchFacts facts;
  facts.armed_mode = ArPickMode::InitialPose;
  facts.option_count = 2;
  facts.chosen_index = 0;
  const PickTopicSwitchPlan plan = plan_pick_topic_switch(facts, 1, true);
  ASSERT_TRUE(plan.ok) << plan.error;
  EXPECT_EQ(plan.mode, ArPickMode::InitialPose);
  EXPECT_TRUE(plan.set_topic);
  EXPECT_FALSE(plan.arm);
}

TEST(ArControlPanelPickTopicSwitch, TheWidgetsOfTheSwitchesStillRouteToSetPickTopic)
{
  // The ids and the action are unchanged: only what the host does with the press differs.
  for (std::size_t slot = 0; slot < ac::kPickTopicSlots; ++slot) {
    const ControlPanelRouting routing =
      route(ac::pick_topic_toggle_id(slot), ac::kActionPickTopic, UiValue(true));
    ASSERT_TRUE(routing.ok) << routing.error;
    EXPECT_EQ(routing.command.kind, Kind::SetPickTopic);
    EXPECT_EQ(routing.command.slot, slot);
    EXPECT_TRUE(routing.command.on);
  }
  // The notice is not pressable.
  for (const char * id : {ac::kIdPickOther, ac::kIdPickOtherTitle, ac::kIdPickOtherLine,
      ac::kIdPickOtherHint})
  {
    expect_refused(route(id, ""), "has no action");
  }
}

// --- The Auto-confirm switch ---------------------------------------------------------------------

TEST(ArControlPanelAutoConfirm, TheSwitchGivesSetAutoConfirmWithItsValue)
{
  for (const bool on : {true, false}) {
    const ControlPanelRouting r =
      route(ac::kIdPickAutoConfirm, ac::kActionPickAutoConfirm, UiValue(on));
    ASSERT_TRUE(r.ok) << r.error;
    EXPECT_EQ(r.command.kind, Kind::SetAutoConfirm);
    EXPECT_EQ(r.command.on, on);
  }
  EXPECT_TRUE(route(ac::kIdPickAutoConfirm, "", UiValue(true)).ok)
    << "no action named reads as the declared one";
  expect_refused(route(ac::kIdPickAutoConfirm, ac::kActionPickAutoConfirm), "auto-confirm switch");
  expect_refused(
    route(ac::kIdPickAutoConfirm, ac::kActionPickAutoConfirm, UiValue("on")),
    "an auto-confirm switch needs on or off");
  expect_refused(
    route(ac::kIdPickAutoConfirm, ac::kActionPickArm, UiValue(true)),
    "declares action 'cp.pick.auto_confirm'");
  // A frame cannot turn another widget into the switch.
  expect_refused(
    route("cp_pick_arm", ac::kActionPickAutoConfirm, UiValue(true)),
    "declares action 'cp.pick.arm'");
  // It acts at once: no render tick is needed.
  EXPECT_FALSE(qar_rviz_streaming::control_command_is_deferred(Kind::SetAutoConfirm));
}

TEST(ArControlPanelAutoConfirm, TheEnvironmentDecidesAndAWaitingPickBlocksTurningItOn)
{
  using qar_rviz_streaming::auto_confirm_refusal;
  using qar_rviz_streaming::AutoConfirmFacts;
  AutoConfirmFacts facts;
  EXPECT_EQ(auto_confirm_refusal(facts, true), "");
  EXPECT_EQ(auto_confirm_refusal(facts, false), "");

  facts.pick_pending = true;
  EXPECT_EQ(auto_confirm_refusal(facts, true), ac::kRefusalConfirmFirst);
  EXPECT_EQ(auto_confirm_refusal(facts, false), "") << "turning it off never strands a pick";

  facts.environment_decides = true;
  EXPECT_EQ(auto_confirm_refusal(facts, true), ac::kRefusalAutoConfirmFromEnvironment);
  EXPECT_EQ(auto_confirm_refusal(facts, false), ac::kRefusalAutoConfirmFromEnvironment);
  facts.pick_pending = false;
  EXPECT_EQ(auto_confirm_refusal(facts, true), ac::kRefusalAutoConfirmFromEnvironment);
  EXPECT_STREQ(ac::kRefusalAutoConfirmFromEnvironment, "Auto-confirm is set by the environment");
}

// --- The Writable switch of a topic --------------------------------------------------------------

namespace
{

using qar_rviz_streaming::plan_topic_writable;
using qar_rviz_streaming::TopicWritableAction;
using qar_rviz_streaming::TopicWritableFacts;

TopicWritableFacts topic_facts(bool chosen, bool writable, bool can_write = true)
{
  TopicWritableFacts facts;
  facts.is_topic = true;
  facts.can_write = can_write;
  facts.chosen = chosen;
  facts.writable = writable;
  return facts;
}

}  // namespace

TEST(ArControlPanelTopicWritable, TheWidgetsOfTheSwitchesRouteToSetTopicWritableWithTheirSlot)
{
  for (std::size_t slot = 0; slot < ac::kListSlots; ++slot) {
    for (const bool on : {true, false}) {
      const ControlPanelRouting r =
        route(ac::topic_writable_id(slot), ac::kActionTopicWritable, UiValue(on));
      ASSERT_TRUE(r.ok) << slot << ": " << r.error;
      EXPECT_EQ(r.command.kind, Kind::SetTopicWritable);
      EXPECT_EQ(r.command.slot, slot);
      EXPECT_EQ(r.command.on, on);
    }
    // The switch of the topic itself is a widget of its own and keeps its command.
    const ControlPanelRouting topic =
      route(ac::topic_toggle_id(slot), ac::kActionTopicToggle, UiValue(true));
    ASSERT_TRUE(topic.ok) << topic.error;
    EXPECT_EQ(topic.command.kind, Kind::SetTopicOn);
  }
  expect_refused(route("cp_topicw_5", ac::kActionTopicWritable, UiValue(true)), "unknown control");
  expect_refused(route("cp_topicw_05", ac::kActionTopicWritable, UiValue(true)), "unknown control");
  expect_refused(
    route(ac::topic_writable_id(0), ac::kActionTopicWritable, UiValue(1)),
    "a writable switch needs on or off");
  expect_refused(
    route(ac::topic_writable_id(0), ac::kActionTopicToggle, UiValue(true)),
    "declares action 'cp.topic.writable'");
  expect_refused(
    route(ac::topic_toggle_id(0), ac::kActionTopicWritable, UiValue(true)),
    "declares action 'cp.topic.toggle'");
}

TEST(ArControlPanelTopicWritable, ATopicThatIsNotInThePanelIsAddedWritable)
{
  const auto plan = plan_topic_writable(topic_facts(false, false), true);
  ASSERT_TRUE(plan.ok) << plan.error;
  EXPECT_EQ(plan.action, TopicWritableAction::AddWritable);
  EXPECT_FALSE(plan.resync);
}

TEST(ArControlPanelTopicWritable, ATopicInThePanelChangesItsViewBothWays)
{
  const auto up = plan_topic_writable(topic_facts(true, false), true);
  ASSERT_TRUE(up.ok) << up.error;
  EXPECT_EQ(up.action, TopicWritableAction::MakeWritable);
  EXPECT_FALSE(up.resync);
  const auto down = plan_topic_writable(topic_facts(true, true), false);
  ASSERT_TRUE(down.ok) << down.error;
  EXPECT_EQ(down.action, TopicWritableAction::MakeReadOnly);
  EXPECT_FALSE(down.resync);
}

TEST(ArControlPanelTopicWritable, APressThatChangesNothingAsksForAResync)
{
  // Already writable, turned on again.
  auto plan = plan_topic_writable(topic_facts(true, true), true);
  ASSERT_TRUE(plan.ok);
  EXPECT_EQ(plan.action, TopicWritableAction::None);
  EXPECT_TRUE(plan.resync);
  // Read-only in the panel, turned off.
  plan = plan_topic_writable(topic_facts(true, false), false);
  ASSERT_TRUE(plan.ok);
  EXPECT_EQ(plan.action, TopicWritableAction::None);
  EXPECT_TRUE(plan.resync);
  // Not in the panel: there is nothing to turn off.
  plan = plan_topic_writable(topic_facts(false, false), false);
  ASSERT_TRUE(plan.ok);
  EXPECT_EQ(plan.action, TopicWritableAction::None);
  EXPECT_TRUE(plan.resync);
}

TEST(ArControlPanelTopicWritable, ASlotWithoutATopicOrATopicWithoutAWritableViewIsRefused)
{
  const auto none = plan_topic_writable(TopicWritableFacts{}, true);
  EXPECT_FALSE(none.ok);
  EXPECT_EQ(none.error, ac::kRefusalNoTopicInSlot);
  EXPECT_EQ(none.action, TopicWritableAction::None);

  for (const bool on : {true, false}) {
    const auto plan = plan_topic_writable(topic_facts(true, false, false), on);
    EXPECT_FALSE(plan.ok);
    EXPECT_EQ(plan.error, ac::kRefusalNotWritable);
    EXPECT_EQ(plan.action, TopicWritableAction::None);
  }
  EXPECT_STREQ(ac::kRefusalNotWritable, "This topic has no writable view");
}
