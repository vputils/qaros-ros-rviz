// Copyright 2026 QuaternAR
// SPDX-License-Identifier: MIT
//
// When a velocity page owes the robot a zero, and the timing of a jog. Standard library only.

#include "qar_rviz_streaming/ar_velocity_guard.hpp"

#include <atomic>
#include <chrono>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <gtest/gtest.h>

namespace
{

using qar_rviz_streaming::JogDeadline;
using qar_rviz_streaming::JogFacts;
using qar_rviz_streaming::JogStart;
using qar_rviz_streaming::JogStep;
using qar_rviz_streaming::kVelocityPlaceNone;
using qar_rviz_streaming::kVelocityPlaceStrip;
using qar_rviz_streaming::kJogDeadlineGrace;
using qar_rviz_streaming::kJogLength;
using qar_rviz_streaming::kJogZeroTries;
using qar_rviz_streaming::velocity_leave_line;
using qar_rviz_streaming::velocity_place;
using qar_rviz_streaming::VelocityContext;
using qar_rviz_streaming::VelocityGuard;
using qar_rviz_streaming::VelocityJog;
using qar_rviz_streaming::VelocityLeave;
using qar_rviz_streaming::VelocityOwed;
using qar_rviz_streaming::VelocityPlace;
using qar_rviz_streaming::VelocityPlaceFacts;

constexpr char kTopic[] = "/cmd_vel";

VelocityPlace on_show()
{
  return VelocityPlace{kVelocityPlaceStrip, {}};
}

VelocityPlace elsewhere(const std::string & reason)
{
  return VelocityPlace{kVelocityPlaceNone, reason};
}

VelocityPlace popped(int slot)
{
  return VelocityPlace{slot, {}};
}

VelocityContext context(bool switch_on, bool jog = false, bool publisher = true)
{
  VelocityContext result;
  result.switch_on = switch_on;
  result.has_publisher = publisher;
  result.jog_running = jog;
  return result;
}

std::string line(const VelocityLeave & leave, const std::string & failure = {})
{
  return velocity_leave_line(kTopic, leave, failure);
}

// The host does what the decision says: a zero that went out is a successful send.
VelocityLeave act(VelocityGuard & guard, const std::optional<VelocityLeave> & leave)
{
  EXPECT_TRUE(leave.has_value());
  if (!leave) {
    return {};
  }
  if (leave->owed == VelocityOwed::SendZero) {
    guard.on_sent(false, {}, 0);
  }
  return *leave;
}

TEST(VelocityGuard, ThePageOfAToolThatSentNothingOwesNothingAndSaysSo)
{
  VelocityGuard guard;
  EXPECT_FALSE(guard.on_tick(on_show(), true, context(true)).has_value());
  const auto leave = guard.on_tick(elsewhere("its tab is hidden"), true, context(true));
  ASSERT_TRUE(leave.has_value());
  EXPECT_EQ(leave->owed, VelocityOwed::NothingSent);
  EXPECT_EQ(
    line(*leave),
    "AR VELOCITY: /cmd_vel page left (its tab is hidden) - nothing sent from AR, nothing to send");
}

TEST(VelocityGuard, ALastCommandThatWasZeroOwesNothing)
{
  VelocityGuard guard;
  guard.on_tick(on_show(), true, context(true));
  guard.on_sent(true, "tok", 7);
  guard.on_sent(false, "tok", 7);  // STOP
  const auto leave =
    guard.on_tick(elsewhere("another tab is on show (/goal_pose)"), true, context(true));
  ASSERT_TRUE(leave.has_value());
  EXPECT_EQ(leave->owed, VelocityOwed::LastWasZero);
  EXPECT_EQ(
    line(*leave),
    "AR VELOCITY: /cmd_vel page left (another tab is on show (/goal_pose)) - "
    "last command zero, nothing to send");
}

TEST(VelocityGuard, ANotZeroCommandAndTheSwitchOnSendsOneZeroAndNoSecond)
{
  VelocityGuard guard;
  guard.on_tick(on_show(), true, context(true));
  guard.on_sent(true, "tok", 7);
  const VelocityLeave leave = act(
    guard, guard.on_tick(elsewhere("the Topics panel is hidden"), true, context(true)));
  EXPECT_EQ(leave.owed, VelocityOwed::SendZero);
  EXPECT_EQ(
    line(leave),
    "AR VELOCITY: /cmd_vel page left (the Topics panel is hidden) - "
    "last command not zero: sent one zero velocity");
  EXPECT_FALSE(guard.last_sent_nonzero());
  // The page stays away: no further decision on later ticks.
  EXPECT_FALSE(guard.on_tick(elsewhere("x"), true, context(true)).has_value());
  EXPECT_FALSE(guard.on_tick(elsewhere("y"), true, context(true)).has_value());
}

TEST(VelocityGuard, AZeroThatCouldNotBeSentIsLoggedWithItsReason)
{
  VelocityGuard guard;
  guard.on_tick(on_show(), true, context(true));
  guard.on_sent(true, "tok", 7);
  const auto leave = guard.on_tick(elsewhere("its tab is hidden"), true, context(true));
  ASSERT_TRUE(leave.has_value());
  EXPECT_EQ(
    line(*leave, "no subscriber"),
    "AR VELOCITY: /cmd_vel page left (its tab is hidden) - "
    "last command not zero: could not send the zero velocity (no subscriber)");
  // The host did not call on_sent(false): the command is still owed.
  EXPECT_TRUE(guard.last_sent_nonzero());
}

TEST(VelocityGuard, ANotZeroCommandWithoutAPublisherIsSaidSo)
{
  VelocityGuard guard;
  guard.on_tick(on_show(), true, context(true));
  guard.on_sent(true, "tok", 7);
  const auto leave =
    guard.on_tick(elsewhere("its tab is hidden"), true, context(true, false, false));
  ASSERT_TRUE(leave.has_value());
  EXPECT_EQ(leave->owed, VelocityOwed::NoPublisher);
  EXPECT_EQ(
    line(*leave),
    "AR VELOCITY: /cmd_vel page left (its tab is hidden) - "
    "last command not zero, but there is no publisher");
}

// The sequence of re-check 4: a skip with the switch off must not clear the fact that the robot
// still runs at the last command.
TEST(VelocityGuard, ASkipWithTheSwitchOffKeepsTheZeroOwedForTheNextLeaveWithTheSwitchOn)
{
  VelocityGuard guard;
  std::vector<std::string> log;
  // The switch is off; two not-zero commands come from the page.
  guard.on_tick(on_show(), true, context(false));
  guard.on_sent(true, "tok", 7);
  guard.on_sent(true, "tok", 7);
  // Another tab comes on show, switch off: nothing is sent, the fact stays.
  VelocityLeave leave = act(
    guard, guard.on_tick(elsewhere("another tab is on show (/odom)"), true, context(false)));
  EXPECT_EQ(leave.owed, VelocityOwed::SwitchedOff);
  log.push_back(line(leave));
  EXPECT_TRUE(guard.last_sent_nonzero());
  // Another tab, still away: no decision.
  EXPECT_FALSE(guard.on_tick(elsewhere("another tab is on show (/map)"), true, context(false))
    .has_value());
  // The switch is turned on while the page is away: nothing happens by itself.
  EXPECT_FALSE(guard.on_tick(elsewhere("another tab is on show (/map)"), true, context(true))
    .has_value());
  // The person goes back to the page, then leaves it again with the switch on.
  EXPECT_FALSE(guard.on_tick(on_show(), true, context(true)).has_value());
  leave = act(
    guard, guard.on_tick(elsewhere("another tab is on show (/odom)"), true, context(true)));
  EXPECT_EQ(leave.owed, VelocityOwed::SendZero);
  log.push_back(line(leave));
  // More tab switches while the page is away: silent.
  EXPECT_FALSE(guard.on_tick(elsewhere("another tab is on show (/map)"), true, context(true))
    .has_value());
  // Back and away once more: the last command was the zero.
  EXPECT_FALSE(guard.on_tick(on_show(), true, context(true)).has_value());
  leave = act(guard, guard.on_tick(elsewhere("its tab is hidden"), true, context(true)));
  EXPECT_EQ(leave.owed, VelocityOwed::LastWasZero);
  log.push_back(line(leave));

  const std::vector<std::string> expected = {
    "AR VELOCITY: /cmd_vel page left (another tab is on show (/odom)) - "
    "last command not zero, switched off on its page: nothing sent",
    "AR VELOCITY: /cmd_vel page left (another tab is on show (/odom)) - "
    "last command not zero: sent one zero velocity",
    "AR VELOCITY: /cmd_vel page left (its tab is hidden) - last command zero, nothing to send"};
  EXPECT_EQ(log, expected);
}

TEST(VelocityGuard, APopOutAndThePopBackAreTwoEdges)
{
  VelocityGuard guard;
  guard.on_tick(on_show(), true, context(true));
  guard.on_sent(true, "tok", 7);
  VelocityLeave leave = act(guard, guard.on_tick(popped(2), true, context(true)));
  EXPECT_EQ(leave.why, "its tab was popped out");
  EXPECT_EQ(leave.owed, VelocityOwed::SendZero);
  EXPECT_FALSE(guard.on_tick(popped(2), true, context(true)).has_value());
  leave = act(guard, guard.on_tick(on_show(), true, context(true)));
  EXPECT_EQ(leave.why, "its tab was popped back");
  EXPECT_EQ(leave.owed, VelocityOwed::LastWasZero);
  leave = act(guard, guard.on_tick(popped(0), true, context(true)));
  EXPECT_EQ(leave.why, "its tab was popped out");
  leave = act(guard, guard.on_tick(popped(1), true, context(true)));
  EXPECT_EQ(leave.why, "its tab moved to another pop-out panel");
}

TEST(VelocityGuard, ANotZeroSendWhileTheNewTabIsOnShowIsStoppedOnceAndThenSilent)
{
  // A click that lands just after a tab switch: the tick already took the edge, the Publish
  // arrives afterwards and no further edge follows.
  VelocityGuard guard;
  guard.on_tick(on_show(), true, context(true));
  EXPECT_EQ(
    act(guard, guard.on_tick(elsewhere("another tab is on show (/odom)"), true, context(true)))
      .owed,
    VelocityOwed::NothingSent);
  guard.on_sent(true, "tok", 7);
  const VelocityLeave leave = act(
    guard, guard.on_tick(elsewhere("another tab is on show (/odom)"), true, context(true)));
  EXPECT_EQ(leave.owed, VelocityOwed::SendZero);
  EXPECT_EQ(
    line(leave),
    "AR VELOCITY: /cmd_vel page left (another tab is on show (/odom), when its last command "
    "came) - last command not zero: sent one zero velocity");
  EXPECT_FALSE(guard.last_sent_nonzero());
  for (int i = 0; i < 5; ++i) {
    EXPECT_FALSE(guard.on_tick(elsewhere("another tab is on show (/odom)"), true, context(true))
      .has_value());
    EXPECT_FALSE(guard.on_tick(elsewhere("another tab is on show (/odom)"), false, context(true))
      .has_value());
  }
}

TEST(VelocityGuard, ANotZeroSendWhileAwayWithTheSwitchOffIsOneSkipLineAndTheFactStays)
{
  VelocityGuard guard;
  guard.on_tick(on_show(), true, context(false));
  guard.on_tick(elsewhere("its tab is hidden"), true, context(false));
  guard.on_sent(true, "tok", 7);  // a second viewer publishes
  VelocityLeave leave =
    act(guard, guard.on_tick(elsewhere("its tab is hidden"), true, context(false)));
  EXPECT_EQ(leave.owed, VelocityOwed::SwitchedOff);
  EXPECT_EQ(
    line(leave),
    "AR VELOCITY: /cmd_vel page left (its tab is hidden, when its last command came) - "
    "last command not zero, switched off on its page: nothing sent");
  EXPECT_TRUE(guard.last_sent_nonzero());
  // One line per such message: neither later ticks nor the loss of the browser repeat it.
  EXPECT_FALSE(guard.on_tick(elsewhere("its tab is hidden"), true, context(false)).has_value());
  EXPECT_FALSE(guard.on_tick(elsewhere("its tab is hidden"), false, context(false)).has_value());
  // The next not-zero message while away is a decision of its own.
  guard.on_sent(true, "tok", 7);
  leave = act(guard, guard.on_tick(elsewhere("its tab is hidden"), true, context(true)));
  EXPECT_EQ(leave.owed, VelocityOwed::SendZero);
  EXPECT_FALSE(guard.last_sent_nonzero());
}

TEST(VelocityGuard, ThePlaceNoneToShownIsNoEdgeAndAMessageSentBeforeAnyTickIsDecidedOnce)
{
  VelocityGuard guard;
  guard.on_sent(true, "tok", 7);
  const auto leave = guard.on_tick(elsewhere("its tab is hidden"), true, context(true));
  ASSERT_TRUE(leave.has_value());
  EXPECT_EQ(leave->owed, VelocityOwed::SendZero);
  EXPECT_FALSE(guard.on_tick(elsewhere("its tab is hidden"), true, context(true)).has_value());
  EXPECT_FALSE(guard.on_tick(on_show(), true, context(true)).has_value());
  EXPECT_EQ(guard.page_place(), kVelocityPlaceStrip);
  // A zero that did not go out is still owed, but is not reported on every tick.
  VelocityGuard failing;
  failing.on_sent(true, "tok", 7);
  EXPECT_TRUE(failing.on_tick(elsewhere("x"), true, context(true)).has_value());
  EXPECT_TRUE(failing.last_sent_nonzero());
  EXPECT_FALSE(failing.on_tick(elsewhere("x"), true, context(true)).has_value());
}

TEST(VelocityGuard, AJogThatEndedWithoutItsZeroIsOwedTheZeroWhateverTheSwitchSays)
{
  VelocityGuard guard;
  guard.on_tick(on_show(), true, context(false));
  guard.on_sent(true, "tok", 7);  // the jog message
  guard.set_jog_zero_owed(true);  // the end zero failed
  EXPECT_TRUE(guard.jog_zero_owed());
  const auto leave = guard.on_tick(elsewhere("its tab is hidden"), true, context(false));
  ASSERT_TRUE(leave.has_value());
  EXPECT_EQ(leave->owed, VelocityOwed::SendZero);
  EXPECT_FALSE(leave->jog_running);  // no jog runs; the debt alone decides
  // The zero went out: the debt is paid and a later leave with the switch off sends nothing.
  guard.on_sent(false, {}, 0);
  EXPECT_FALSE(guard.jog_zero_owed());
  guard.on_sent(true, "tok", 7);  // a plain Publish
  guard.on_tick(on_show(), true, context(false));
  const auto skipped = guard.on_tick(elsewhere("its tab is hidden"), true, context(false));
  ASSERT_TRUE(skipped.has_value());
  EXPECT_EQ(skipped->owed, VelocityOwed::SwitchedOff);
}

TEST(VelocityGuard, ANewMessageOfAnyKindReplacesTheDebtOfTheJog)
{
  VelocityGuard guard;
  guard.on_sent(true, "tok", 7);
  guard.set_jog_zero_owed(true);
  guard.on_sent(true, "tok", 7);  // a Publish after the failed zero
  EXPECT_FALSE(guard.jog_zero_owed());
  guard.set_jog_zero_owed(true);
  EXPECT_EQ(
    guard.on_event("RViz is closing", context(false, false, false)).owed,
    VelocityOwed::NoPublisher);
}

TEST(VelocityGuard, TheLossOfTheDrivingBrowserIsReportedOncePerNotZeroCommand)
{
  VelocityGuard guard;
  guard.on_tick(on_show(), true, context(true));
  EXPECT_FALSE(guard.wants_browser_check());
  guard.on_sent(true, "tok", 7);
  EXPECT_TRUE(guard.wants_browser_check());
  EXPECT_FALSE(guard.on_tick(on_show(), true, context(true)).has_value());
  VelocityLeave leave = act(guard, guard.on_tick(on_show(), false, context(true)));
  EXPECT_EQ(leave.why, "its browser is gone");
  EXPECT_EQ(leave.owed, VelocityOwed::SendZero);
  EXPECT_FALSE(guard.wants_browser_check());  // the zero went out

  // With the switch off the decision is a skip, the fact stays and is not reported again.
  guard.on_sent(true, "tok", 7);
  leave = act(guard, guard.on_tick(on_show(), false, context(false)));
  EXPECT_EQ(leave.owed, VelocityOwed::SwitchedOff);
  EXPECT_TRUE(guard.last_sent_nonzero());
  EXPECT_FALSE(guard.wants_browser_check());
  EXPECT_FALSE(guard.on_tick(on_show(), false, context(false)).has_value());
  // A new not-zero command arms it again.
  guard.on_sent(true, "tok2", 8);
  EXPECT_TRUE(guard.wants_browser_check());
  EXPECT_EQ(guard.last_page(), "tok2");
  EXPECT_EQ(guard.last_client(), 8u);
}

TEST(VelocityGuard, AnEventAlwaysYieldsOneDecision)
{
  VelocityGuard fresh;
  EXPECT_EQ(fresh.on_event("RViz is closing", context(true)).owed, VelocityOwed::NothingSent);

  VelocityGuard guard;
  guard.on_sent(true, "tok", 7);
  VelocityLeave leave = guard.on_event("the QarOS link is reconnecting", context(true));
  EXPECT_EQ(leave.owed, VelocityOwed::SendZero);
  EXPECT_EQ(
    line(leave),
    "AR VELOCITY: /cmd_vel page left (the QarOS link is reconnecting) - "
    "last command not zero: sent one zero velocity");
  leave = guard.on_event("the QarOS session ended (x)", context(false));
  EXPECT_EQ(leave.owed, VelocityOwed::SwitchedOff);
}

TEST(VelocityGuard, ARunningJogIsEndedByTheLeaveWhateverTheSwitchSays)
{
  VelocityGuard guard;
  guard.on_tick(on_show(), true, context(false));
  guard.on_sent(true, "tok", 7);  // the first message of the jog
  const auto leave = guard.on_tick(elsewhere("its tab is hidden"), true, context(false, true));
  ASSERT_TRUE(leave.has_value());
  EXPECT_EQ(leave->owed, VelocityOwed::SendZero);
  EXPECT_TRUE(leave->jog_running);
  EXPECT_EQ(
    line(*leave),
    "AR VELOCITY: /cmd_vel page left (its tab is hidden) - "
    "last command not zero: sent one zero velocity (a jog was running)");
  // Without a publisher even a jog cannot send anything.
  VelocityGuard other;
  other.on_sent(true, "tok", 7);
  EXPECT_EQ(
    other.on_event("RViz is closing", context(true, true, false)).owed, VelocityOwed::NoPublisher);
}

using Clock = VelocityJog::Clock;

Clock::time_point at(int milliseconds)
{
  return Clock::time_point{} + std::chrono::milliseconds(milliseconds);
}

TEST(VelocityJog, ATapSendsThenResendsAtTenHertzAndEndsOneSecondLater)
{
  VelocityJog jog;
  EXPECT_FALSE(jog.running());
  EXPECT_EQ(jog.tick(at(0)), JogStep::None);
  EXPECT_EQ(jog.start("forward", at(0)), JogStart::Started);
  EXPECT_TRUE(jog.running());
  int resends = 0;
  JogFacts facts;
  JogStep end = JogStep::None;
  // A tick every 16 ms (a render tick) on a fake clock.
  for (int t = 16; t <= 1200 && end == JogStep::None; t += 16) {
    const JogStep step = jog.tick(at(t), &facts);
    if (step == JogStep::Resend) {
      ++resends;
    } else if (step == JogStep::End) {
      end = step;
      EXPECT_GE(t, 1000);
      EXPECT_LT(t, 1016);
    }
  }
  EXPECT_EQ(end, JogStep::End);
  // About every 100 ms; a tick that comes late re-sends once and the next one is 100 ms later.
  EXPECT_GE(resends, 8);
  EXPECT_LE(resends, 9);
  EXPECT_EQ(facts.messages, static_cast<std::size_t>(resends + 1));  // the tap itself counts
  EXPECT_EQ(facts.direction, "forward");
  EXPECT_EQ(facts.elapsed, std::chrono::milliseconds(1000));
  EXPECT_FALSE(jog.running());
  EXPECT_EQ(jog.tick(at(2000)), JogStep::None);  // exactly one end
}

TEST(VelocityJog, TheCadenceHoldsOnAnExactClock)
{
  VelocityJog jog;
  jog.start("back", at(0));
  EXPECT_EQ(jog.tick(at(99)), JogStep::None);
  EXPECT_EQ(jog.tick(at(100)), JogStep::Resend);
  EXPECT_EQ(jog.tick(at(150)), JogStep::None);
  EXPECT_EQ(jog.tick(at(200)), JogStep::Resend);
  EXPECT_EQ(jog.tick(at(300)), JogStep::Resend);
  EXPECT_EQ(jog.tick(at(999)), JogStep::Resend);
  EXPECT_EQ(jog.tick(at(1000)), JogStep::End);
}

TEST(VelocityJog, AStalledTickResendsOnceAndDoesNotBurst)
{
  VelocityJog jog;
  jog.start("forward", at(0));
  EXPECT_EQ(jog.tick(at(450)), JogStep::Resend);
  EXPECT_EQ(jog.tick(at(451)), JogStep::None);
  EXPECT_EQ(jog.tick(at(550)), JogStep::Resend);
}

TEST(VelocityJog, AnotherTapOfTheSameArrowExtendsAndAnotherArrowReplaces)
{
  VelocityJog jog;
  EXPECT_EQ(jog.start("forward", at(0)), JogStart::Started);
  EXPECT_EQ(jog.start("forward", at(600)), JogStart::Extended);
  EXPECT_EQ(jog.tick(at(1000)), JogStep::Resend);  // not over: the last tap was at 600
  EXPECT_EQ(jog.start("turn_left", at(1300)), JogStart::Replaced);
  EXPECT_EQ(jog.direction(), "turn_left");
  JogFacts facts;
  EXPECT_EQ(jog.tick(at(2299), &facts), JogStep::Resend);
  EXPECT_EQ(jog.tick(at(2300), &facts), JogStep::End);
  EXPECT_EQ(facts.direction, "turn_left");
  EXPECT_EQ(facts.elapsed, std::chrono::milliseconds(2300));
}

TEST(VelocityJog, ACancelStopsItWithoutAnEndZero)
{
  VelocityJog jog;
  JogFacts facts;
  EXPECT_FALSE(jog.cancel(at(0), &facts));
  jog.start("strafe_left", at(0));
  jog.tick(at(100));
  EXPECT_TRUE(jog.cancel(at(250), &facts));
  EXPECT_EQ(facts.direction, "strafe_left");
  EXPECT_EQ(facts.elapsed, std::chrono::milliseconds(250));
  EXPECT_EQ(facts.messages, 2u);
  EXPECT_EQ(jog.tick(at(1500)), JogStep::None);
  EXPECT_FALSE(jog.cancel(at(1600)));
  // A tap after a cancel starts a jog with a fresh count.
  EXPECT_EQ(jog.start("strafe_left", at(2000)), JogStart::Started);
  EXPECT_TRUE(jog.cancel(at(2010), &facts));
  EXPECT_EQ(facts.messages, 1u);
}

TEST(VelocityJog, AZeroThatDidNotGoOutIsTriedAgainAtTenHertzThreeTimesAndThenLeftToTheLeave)
{
  VelocityJog jog;
  JogFacts facts;
  jog.start("forward", at(0));
  EXPECT_EQ(jog.tick(at(1000), &facts), JogStep::End);  // the host's zero failed
  jog.owe_zero(at(1000));
  EXPECT_TRUE(jog.zero_owed());
  EXPECT_EQ(jog.tick(at(1050), &facts), JogStep::None);
  EXPECT_EQ(jog.tick(at(1100), &facts), JogStep::RetryZero);
  EXPECT_EQ(facts.tries, 1u);
  EXPECT_EQ(jog.tick(at(1150), &facts), JogStep::None);
  EXPECT_EQ(jog.tick(at(1200), &facts), JogStep::RetryZero);
  EXPECT_EQ(facts.tries, 2u);
  EXPECT_EQ(jog.tick(at(1500), &facts), JogStep::RetryZero);  // a stalled tick tries once
  EXPECT_EQ(facts.tries, kJogZeroTries);
  EXPECT_FALSE(jog.zero_owed());
  EXPECT_EQ(jog.tick(at(2000), &facts), JogStep::None);  // bounded
}

TEST(VelocityJog, ASentZeroACancelAndANewTapEndTheTries)
{
  VelocityJog jog;
  jog.owe_zero(at(0));
  EXPECT_EQ(jog.tick(at(100)), JogStep::RetryZero);
  jog.zero_sent();
  EXPECT_EQ(jog.tick(at(200)), JogStep::None);
  jog.owe_zero(at(300));
  EXPECT_FALSE(jog.cancel(at(310)));  // nothing ran, but the debt is forgotten
  EXPECT_EQ(jog.tick(at(400)), JogStep::None);
  jog.owe_zero(at(500));
  EXPECT_EQ(jog.start("back", at(510)), JogStart::Started);  // a new jog owes its own zero
  EXPECT_FALSE(jog.zero_owed());
  EXPECT_EQ(jog.tick(at(610)), JogStep::Resend);
}

TEST(VelocityJog, TheDeadlineIsHalfASecondAfterThePlannedEnd)
{
  VelocityJog jog;
  jog.start("forward", at(0));
  EXPECT_EQ(jog.until(), at(1000));
  EXPECT_EQ(jog.deadline(), at(1500));
  EXPECT_EQ(jog.deadline() - jog.until(), kJogDeadlineGrace);
  jog.start("forward", at(700));  // the last tap moves both
  EXPECT_EQ(jog.until(), at(0) + kJogLength + std::chrono::milliseconds(700));
  EXPECT_EQ(jog.deadline(), at(2200));
}

bool wait_for_fire(JogDeadline & deadline, JogDeadline::Fired & out)
{
  const auto limit = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while (std::chrono::steady_clock::now() < limit) {
    out = deadline.take_fired();
    if (out.fired) {
      return true;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  return false;
}

TEST(JogDeadline, TheWorkerRunsTheActionOnceAfterTheDeadlineOnAnotherThread)
{
  std::atomic<int> calls{0};
  std::thread::id caller;
  JogDeadline deadline;
  const std::thread::id gui = std::this_thread::get_id();
  deadline.arm(
    std::chrono::steady_clock::now() + std::chrono::milliseconds(30), [&] {
      ++calls;
      caller = std::this_thread::get_id();
      return std::string();
    });
  EXPECT_TRUE(deadline.armed());
  JogDeadline::Fired fired;
  ASSERT_TRUE(wait_for_fire(deadline, fired));
  EXPECT_TRUE(fired.failure.empty());
  EXPECT_EQ(calls.load(), 1);
  EXPECT_NE(caller, gui);
  EXPECT_FALSE(deadline.armed());
  EXPECT_FALSE(deadline.take_fired().fired);  // taken once
  std::this_thread::sleep_for(std::chrono::milliseconds(80));
  EXPECT_EQ(calls.load(), 1);  // and acts once
}

TEST(JogDeadline, ADisarmBeforeTheDeadlineKeepsTheWorkerQuietAndArmAgainWorks)
{
  std::atomic<int> calls{0};
  JogDeadline deadline;
  const auto count = [&] {
    ++calls;
    return std::string();
  };
  deadline.arm(std::chrono::steady_clock::now() + std::chrono::milliseconds(60), count);
  deadline.disarm();
  EXPECT_FALSE(deadline.armed());
  std::this_thread::sleep_for(std::chrono::milliseconds(150));
  EXPECT_EQ(calls.load(), 0);
  EXPECT_FALSE(deadline.take_fired().fired);
  // Armed again without an action: the one kept runs; a later deadline moves the time.
  deadline.arm(std::chrono::steady_clock::now() + std::chrono::milliseconds(40));
  deadline.arm(std::chrono::steady_clock::now() + std::chrono::milliseconds(400));
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  EXPECT_EQ(calls.load(), 0);  // the moved deadline has not passed
  JogDeadline::Fired fired;
  ASSERT_TRUE(wait_for_fire(deadline, fired));
  EXPECT_EQ(calls.load(), 1);
}

TEST(JogDeadline, AFailureAndAnExceptionOfTheActionAreReported)
{
  JogDeadline deadline;
  deadline.arm(
    std::chrono::steady_clock::now(), [] {return std::string("no subscriber");});
  JogDeadline::Fired fired;
  ASSERT_TRUE(wait_for_fire(deadline, fired));
  EXPECT_EQ(fired.failure, "no subscriber");
  deadline.arm(
    std::chrono::steady_clock::now(), []() -> std::string {throw std::runtime_error("boom");});
  ASSERT_TRUE(wait_for_fire(deadline, fired));
  EXPECT_EQ(fired.failure, "boom");
  deadline.arm(std::chrono::steady_clock::now(), []() -> std::string {throw 7;});
  ASSERT_TRUE(wait_for_fire(deadline, fired));
  EXPECT_EQ(fired.failure, "unknown error");
}

TEST(JogDeadline, ANewArmDropsAResultThatTheGuiThreadHasNotTaken)
{
  JogDeadline deadline;
  deadline.arm(std::chrono::steady_clock::now(), [] {return std::string();});
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  deadline.arm(std::chrono::steady_clock::now() + std::chrono::seconds(60));
  EXPECT_FALSE(deadline.take_fired().fired);
}

TEST(JogDeadline, TheDestructorNeverHangsAndNeverFiresAPendingDeadline)
{
  std::atomic<int> calls{0};
  const auto start = std::chrono::steady_clock::now();
  {
    JogDeadline waiting;
    waiting.arm(start + std::chrono::seconds(60), [&] {
      ++calls;
      return std::string();
    });
    JogDeadline never_armed;
    JogDeadline disarmed;
    disarmed.arm(start + std::chrono::seconds(60), [] {return std::string();});
    disarmed.disarm();
  }
  EXPECT_LT(std::chrono::steady_clock::now() - start, std::chrono::seconds(2));
  EXPECT_EQ(calls.load(), 0);
}

TEST(JogDeadline, AWorkerStuckInItsActionIsLetGoOfWithinTheBoundAndFinishesOnItsOwn)
{
  // The flags are shared: the action outlives the object, and the test too if it must.
  const auto release = std::make_shared<std::atomic<bool>>(false);
  const auto running = std::make_shared<std::atomic<bool>>(false);
  const auto finished = std::make_shared<std::atomic<bool>>(false);
  const int detached_before = JogDeadline::detached_workers();
  auto deadline = std::make_unique<JogDeadline>();
  deadline->arm(std::chrono::steady_clock::now(), [release, running, finished] {
    *running = true;
    while (!*release) {
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    *finished = true;
    return std::string();
  });
  while (!*running) {
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
  }
  const auto start = std::chrono::steady_clock::now();
  deadline.reset();  // the worker is inside its action: the destructor lets it go after 250 ms
  const auto waited = std::chrono::steady_clock::now() - start;
  EXPECT_GE(waited, std::chrono::milliseconds(200));
  EXPECT_LT(waited, std::chrono::milliseconds(1500));
  EXPECT_EQ(JogDeadline::detached_workers(), detached_before + 1);
  // The action finishes after the object is gone.
  *release = true;
  for (int i = 0; i < 500 && !*finished; ++i) {
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
  }
  EXPECT_TRUE(*finished);
}

TEST(JogDeadline, AWorkerThatIsIdleOrDoneIsJoinedAndNotCounted)
{
  const int detached_before = JogDeadline::detached_workers();
  {
    JogDeadline idle;
    idle.arm(
      std::chrono::steady_clock::now() + std::chrono::seconds(60), [] {return std::string();});
    idle.disarm();
  }
  {
    JogDeadline done;
    done.arm(std::chrono::steady_clock::now(), [] {return std::string();});
    JogDeadline::Fired fired;
    ASSERT_TRUE(wait_for_fire(done, fired));
  }
  EXPECT_EQ(JogDeadline::detached_workers(), detached_before);
}

TEST(JogDeadline, ASlowActionDoesNotBlockTheGuiThreadCalls)
{
  std::atomic<bool> release{false};
  std::atomic<bool> running{false};
  auto deadline = std::make_unique<JogDeadline>();
  deadline->arm(std::chrono::steady_clock::now(), [&] {
    running = true;
    while (!release) {
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    return std::string();
  });
  while (!running) {
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
  }
  const auto start = std::chrono::steady_clock::now();
  deadline->arm(std::chrono::steady_clock::now() + std::chrono::seconds(60));
  deadline->disarm();
  EXPECT_FALSE(deadline->take_fired().fired);
  EXPECT_LT(std::chrono::steady_clock::now() - start, std::chrono::milliseconds(200));
  // Let the action finish before the object goes, so that the test owns no stray thread.
  release = true;
  JogDeadline::Fired fired;
  ASSERT_TRUE(wait_for_fire(*deadline, fired));
  deadline.reset();
}

VelocityPlaceFacts strip_tab()
{
  VelocityPlaceFacts facts;
  facts.tab_found = true;
  facts.topics_shown = true;
  facts.tab_active = true;
  facts.active_name = "/cmd_vel";
  return facts;
}

TEST(VelocityPlace, TheReasonAndThePlaceFollowTheTabInTheOrderOfTheHost)
{
  VelocityPlaceFacts facts = strip_tab();
  EXPECT_EQ(velocity_place(facts).place, kVelocityPlaceStrip);

  facts.tab_active = false;
  facts.active_name = "/odom";
  const VelocityPlace place = velocity_place(facts);
  EXPECT_EQ(place.place, kVelocityPlaceNone);
  EXPECT_EQ(place.absent_reason, "another tab is on show (/odom)");
  facts.active_name.clear();
  EXPECT_EQ(velocity_place(facts).absent_reason, "another tab is on show");

  facts = strip_tab();
  facts.topics_shown = false;
  EXPECT_EQ(velocity_place(facts).absent_reason, "the Topics panel is hidden");

  facts = strip_tab();
  facts.tab_hidden = true;
  EXPECT_EQ(velocity_place(facts).absent_reason, "its tab is hidden");

  facts = strip_tab();
  facts.tab_found = false;
  EXPECT_EQ(velocity_place(facts).absent_reason, "its tab left the Topics panel");

  // A popped-out tab is on show whatever the strip does, unless it is hidden or gone.
  facts = strip_tab();
  facts.ring_slot = 2;
  facts.topics_shown = false;
  facts.tab_active = false;
  EXPECT_EQ(velocity_place(facts).place, 2);
  facts.tab_hidden = true;
  EXPECT_EQ(velocity_place(facts).place, kVelocityPlaceNone);
  facts.tab_hidden = false;
  facts.tab_found = false;
  EXPECT_EQ(velocity_place(facts).absent_reason, "its tab left the Topics panel");
  facts = strip_tab();
  facts.ring_slot = 0;
  EXPECT_EQ(velocity_place(facts).place, 0);
}

// The order the host follows on a tick: the guard first (a leave cancels the jog and sends its
// zero), then the jog. These tests run the contract of that order on the pure parts.
TEST(VelocityGuard, ALeaveBeforeTheJogTickCancelsTheJogAndTheZeroGoesOutOnce)
{
  VelocityGuard guard;
  VelocityJog jog;
  guard.on_tick(on_show(), true, context(false));
  jog.start("forward", at(0));
  guard.on_sent(true, "tok", 7);
  int zeros = 0;
  // 300 ms later the person leaves the page; the host asks the guard, then ticks the jog.
  const auto leave = guard.on_tick(
    elsewhere("its tab is hidden"), true, context(false, jog.running()));
  ASSERT_TRUE(leave.has_value());
  EXPECT_EQ(leave->owed, VelocityOwed::SendZero);
  EXPECT_TRUE(leave->jog_running);
  EXPECT_TRUE(jog.cancel(at(300)));
  ++zeros;
  guard.on_sent(false, {}, 0);
  EXPECT_EQ(jog.tick(at(1000)), JogStep::None);  // no End: no second zero
  EXPECT_EQ(zeros, 1);
  EXPECT_FALSE(guard.last_sent_nonzero());
}

TEST(VelocityGuard, APublishOrStopReplacesTheJogAndLatchesItsOwnValue)
{
  VelocityGuard guard;
  VelocityJog jog;
  guard.on_tick(on_show(), true, context(true));
  jog.start("forward", at(0));
  guard.on_sent(true, "tok", 7);
  // Publish with a not-zero value: the jog ends without a zero, the publish is the new fact.
  JogFacts facts;
  EXPECT_TRUE(jog.cancel(at(200), &facts));
  guard.on_sent(true, "tok", 7);
  EXPECT_EQ(jog.tick(at(1500)), JogStep::None);
  EXPECT_TRUE(guard.last_sent_nonzero());
  // STOP is a Publish of zero: nothing is owed at the next leave.
  jog.start("back", at(2000));
  guard.on_sent(true, "tok", 7);
  EXPECT_TRUE(jog.cancel(at(2100), &facts));
  guard.on_sent(false, "tok", 7);
  const auto leave = guard.on_tick(elsewhere("its tab is hidden"), true, context(true));
  ASSERT_TRUE(leave.has_value());
  EXPECT_EQ(leave->owed, VelocityOwed::LastWasZero);
}

// --- The panel that shows the page: minimised, hidden or closed in AR ------------------------

using qar_rviz_streaming::kPanelHiddenGrace;
using qar_rviz_streaming::kPanelWatchTopicsKey;
using qar_rviz_streaming::panel_seen_name;
using qar_rviz_streaming::panel_watch_line;
using qar_rviz_streaming::PanelSeen;
using qar_rviz_streaming::PanelWatch;

PanelWatch::Clock::time_point tick_at(int milliseconds)
{
  return PanelWatch::Clock::time_point{} + std::chrono::milliseconds(milliseconds);
}

TEST(PanelWatch, AReportedStateIsALogLineOnceAndAChangeIsAnotherOne)
{
  PanelWatch watch;
  // Nothing reported: no change, and the state that counts is unknown.
  EXPECT_FALSE(watch.update(2, PanelSeen::Unknown, tick_at(0)).has_value());
  EXPECT_EQ(watch.effective(tick_at(0)), PanelSeen::Unknown);
  auto change = watch.update(2, PanelSeen::Visible, tick_at(100));
  ASSERT_TRUE(change.has_value());
  EXPECT_EQ(change->from, PanelSeen::Unknown);
  EXPECT_EQ(change->to, PanelSeen::Visible);
  EXPECT_EQ(
    panel_watch_line("/cmd_vel", "pop-out", *change),
    "AR VELOCITY: /cmd_vel pop-out panel state unknown -> VISIBLE");
  // The same report on every later tick is no change.
  for (int ms = 200; ms < 5000; ms += 100) {
    EXPECT_FALSE(watch.update(2, PanelSeen::Visible, tick_at(ms)).has_value()) << ms;
  }
  change = watch.update(2, PanelSeen::Minimized, tick_at(5000));
  ASSERT_TRUE(change.has_value());
  EXPECT_EQ(
    panel_watch_line("/cmd_vel", "pop-out", *change),
    "AR VELOCITY: /cmd_vel pop-out panel state VISIBLE -> MINIMIZED");
  EXPECT_FALSE(watch.update(2, PanelSeen::Minimized, tick_at(5100)).has_value());
  change = watch.update(2, PanelSeen::Visible, tick_at(9000));
  ASSERT_TRUE(change.has_value());
  EXPECT_EQ(change->from, PanelSeen::Minimized);
  EXPECT_STREQ(panel_seen_name(PanelSeen::Closed), "CLOSED");
  EXPECT_STREQ(panel_seen_name(PanelSeen::Hidden), "HIDDEN");
}

TEST(PanelWatch, MinimizedAndClosedCountAtOnceAndHiddenOnlyAfterTheGrace)
{
  PanelWatch watch;
  watch.update(0, PanelSeen::Visible, tick_at(0));
  watch.update(0, PanelSeen::Minimized, tick_at(1000));
  EXPECT_EQ(watch.effective(tick_at(1000)), PanelSeen::Minimized);
  watch.update(0, PanelSeen::Closed, tick_at(2000));
  EXPECT_EQ(watch.effective(tick_at(2000)), PanelSeen::Closed);
  // A HIDDEN report right after a show can be a stale one: it counts only when it stands.
  watch.update(0, PanelSeen::Hidden, tick_at(3000));
  EXPECT_EQ(watch.effective(tick_at(3000)), PanelSeen::Visible);
  EXPECT_EQ(
    watch.effective(tick_at(3000) + kPanelHiddenGrace - std::chrono::milliseconds(1)),
    PanelSeen::Visible);
  EXPECT_EQ(watch.effective(tick_at(3000) + kPanelHiddenGrace), PanelSeen::Hidden);
  // The runtime then reports the panel shown: the stale HIDDEN never counted.
  watch.update(0, PanelSeen::Hidden, tick_at(3500));
  watch.update(0, PanelSeen::Visible, tick_at(4000));
  EXPECT_EQ(watch.effective(tick_at(9000)), PanelSeen::Visible);
}

TEST(PanelWatch, AnotherPanelStartsAgainAndAGonePanelIsNoChange)
{
  PanelWatch watch;
  watch.update(1, PanelSeen::Minimized, tick_at(0));
  // The page moved to the pop-out of slot 2: what the runtime said about slot 1 is forgotten.
  EXPECT_FALSE(watch.update(2, PanelSeen::Unknown, tick_at(100)).has_value());
  EXPECT_EQ(watch.effective(tick_at(100)), PanelSeen::Unknown);
  const auto change = watch.update(2, PanelSeen::Visible, tick_at(200));
  ASSERT_TRUE(change.has_value());
  EXPECT_EQ(change->from, PanelSeen::Unknown);
  // The panel is gone (no report any more): no line, nothing counts.
  EXPECT_FALSE(watch.update(2, PanelSeen::Unknown, tick_at(300)).has_value());
  EXPECT_EQ(watch.effective(tick_at(300)), PanelSeen::Unknown);
  // No panel at all (the page is not shown).
  EXPECT_FALSE(watch.update(kVelocityPlaceNone, PanelSeen::Unknown, tick_at(400)).has_value());
}

TEST(VelocityPlace, AMinimizedHiddenOrClosedPanelShowsNoPage)
{
  VelocityPlaceFacts facts = strip_tab();
  facts.ring_slot = 3;
  for (const PanelSeen seen : {PanelSeen::Unknown, PanelSeen::Visible}) {
    facts.panel_seen = seen;
    EXPECT_EQ(velocity_place(facts).place, 3) << panel_seen_name(seen);
  }
  facts.panel_seen = PanelSeen::Minimized;
  EXPECT_EQ(velocity_place(facts).place, kVelocityPlaceNone);
  EXPECT_EQ(velocity_place(facts).absent_reason, "its pop-out panel is minimized in AR");
  facts.panel_seen = PanelSeen::Hidden;
  EXPECT_EQ(velocity_place(facts).absent_reason, "its pop-out panel is hidden in AR");
  facts.panel_seen = PanelSeen::Closed;
  EXPECT_EQ(velocity_place(facts).absent_reason, "its pop-out panel is closed in AR");
  // The state of a pop-out panel says nothing about a page that is in the strip.
  facts = strip_tab();
  facts.panel_seen = PanelSeen::Minimized;
  EXPECT_EQ(velocity_place(facts).place, kVelocityPlaceStrip);
  // A hidden tab or a tab that left the panel keeps its own reason.
  facts = strip_tab();
  facts.ring_slot = 1;
  facts.panel_seen = PanelSeen::Minimized;
  facts.tab_hidden = true;
  EXPECT_EQ(velocity_place(facts).absent_reason, "its tab is hidden");
}

// The case of the re-check: a pop-out that drives the robot is minimized, restored, minimized.
TEST(VelocityGuard, AMinimizedPopOutIsAPageLeftOnceAndTheRestoreIsNoLeave)
{
  PanelWatch watch;
  VelocityGuard guard;
  VelocityPlaceFacts facts = strip_tab();
  facts.ring_slot = 0;
  int ms = 0;
  const auto tick = [&](PanelSeen reported) {
      watch.update(0, reported, tick_at(ms));
      facts.panel_seen = watch.effective(tick_at(ms));
      ms += 100;
      return guard.on_tick(velocity_place(facts), true, context(true));
    };
  EXPECT_FALSE(tick(PanelSeen::Visible).has_value());
  guard.on_sent(true, "tok", 7);
  EXPECT_FALSE(tick(PanelSeen::Visible).has_value());
  // The person minimizes the panel: one leave, one zero.
  const auto leave = tick(PanelSeen::Minimized);
  ASSERT_TRUE(leave.has_value());
  EXPECT_EQ(leave->owed, VelocityOwed::SendZero);
  EXPECT_EQ(
    line(act(guard, leave)),
    "AR VELOCITY: /cmd_vel page left (its pop-out panel is minimized in AR) - last command not "
    "zero: sent one zero velocity");
  for (int i = 0; i < 10; ++i) {
    EXPECT_FALSE(tick(PanelSeen::Minimized).has_value());
  }
  // The person restores it: the page is back, no leave; minimizing again with a zero last
  // command owes nothing.
  EXPECT_FALSE(tick(PanelSeen::Visible).has_value());
  const auto second = tick(PanelSeen::Minimized);
  ASSERT_TRUE(second.has_value());
  EXPECT_EQ(second->owed, VelocityOwed::LastWasZero);
}

TEST(VelocityGuard, ANotZeroSendInAMinimizedPanelIsOneDecisionAndTheSwitchOffSkipsIt)
{
  PanelWatch watch;
  VelocityGuard guard;
  VelocityPlaceFacts facts = strip_tab();
  facts.ring_slot = 0;
  watch.update(0, PanelSeen::Minimized, tick_at(0));
  facts.panel_seen = watch.effective(tick_at(0));
  EXPECT_FALSE(guard.on_tick(velocity_place(facts), true, context(false)).has_value());
  // A viewer of the page that is out of sight sends a message: one decision, and with the switch
  // off a skip that keeps the fact.
  guard.on_sent(true, "tok", 7);
  const auto skip = guard.on_tick(velocity_place(facts), true, context(false));
  ASSERT_TRUE(skip.has_value());
  EXPECT_EQ(skip->owed, VelocityOwed::SwitchedOff);
  EXPECT_NE(skip->why.find("its pop-out panel is minimized in AR"), std::string::npos) << skip->why;
  EXPECT_TRUE(guard.last_sent_nonzero());
  EXPECT_FALSE(guard.on_tick(velocity_place(facts), true, context(false)).has_value());
}

// --- The Topics panel as a whole: minimized, hidden or closed in AR -------------------------

TEST(VelocityPlace, AMinimizedHiddenOrClosedTopicsPanelShowsNoPageOfItsStrip)
{
  VelocityPlaceFacts facts = strip_tab();
  for (const PanelSeen seen : {PanelSeen::Unknown, PanelSeen::Visible}) {
    facts.topics_panel_seen = seen;
    EXPECT_EQ(velocity_place(facts).place, kVelocityPlaceStrip) << panel_seen_name(seen);
  }
  facts.topics_panel_seen = PanelSeen::Minimized;
  EXPECT_EQ(velocity_place(facts).place, kVelocityPlaceNone);
  EXPECT_EQ(velocity_place(facts).absent_reason, "the Topics panel is minimized in AR");
  facts.topics_panel_seen = PanelSeen::Hidden;
  EXPECT_EQ(velocity_place(facts).absent_reason, "the Topics panel is hidden in AR");
  facts.topics_panel_seen = PanelSeen::Closed;
  EXPECT_EQ(velocity_place(facts).absent_reason, "the Topics panel is closed in AR");
  // The state of the Topics panel says nothing about a tab that is popped out into a panel.
  facts = strip_tab();
  facts.ring_slot = 2;
  facts.topics_panel_seen = PanelSeen::Minimized;
  EXPECT_EQ(velocity_place(facts).place, 2);
  // The reasons of the plugin's own switch and of another tab keep their words.
  facts = strip_tab();
  facts.topics_panel_seen = PanelSeen::Minimized;
  facts.topics_shown = false;
  EXPECT_EQ(velocity_place(facts).absent_reason, "the Topics panel is hidden");
  facts.topics_shown = true;
  facts.tab_active = false;
  facts.active_name = "/goal_pose";
  EXPECT_EQ(velocity_place(facts).absent_reason, "another tab is on show (/goal_pose)");
}

TEST(PanelWatch, TheTwoPanelsOfTheTopicsPanelAreTwoKeys)
{
  PanelWatch watch;
  const int a = kPanelWatchTopicsKey;
  const int b = kPanelWatchTopicsKey + 1;
  auto change = watch.update(a, PanelSeen::Minimized, tick_at(0));
  ASSERT_TRUE(change.has_value());
  EXPECT_EQ(
    panel_watch_line("/cmd_vel", "Topics", *change),
    "AR VELOCITY: /cmd_vel Topics panel state unknown -> MINIMIZED");
  // The panels swapped: what was said about panel a does not count for panel b.
  EXPECT_FALSE(watch.update(b, PanelSeen::Unknown, tick_at(100)).has_value());
  EXPECT_EQ(watch.effective(tick_at(100)), PanelSeen::Unknown);
  change = watch.update(b, PanelSeen::Visible, tick_at(200));
  ASSERT_TRUE(change.has_value());
  EXPECT_EQ(
    panel_watch_line("/cmd_vel", "Topics", *change),
    "AR VELOCITY: /cmd_vel Topics panel state unknown -> VISIBLE");
  // The Topics panel is switched off (no panel to watch) and on again: a fresh start.
  EXPECT_FALSE(watch.update(kVelocityPlaceNone, PanelSeen::Unknown, tick_at(300)).has_value());
  EXPECT_EQ(watch.effective(tick_at(300)), PanelSeen::Unknown);
}

// The case of D-07: a velocity page is on show in the strip, the person minimizes the whole
// Topics panel in the headset, restores it, minimizes it again.
TEST(VelocityGuard, AMinimizedTopicsPanelIsAPageLeftOnceAndTheRestoreIsNoLeave)
{
  PanelWatch watch;
  VelocityGuard guard;
  VelocityPlaceFacts facts = strip_tab();
  int ms = 0;
  const auto tick = [&](PanelSeen reported) {
      watch.update(kPanelWatchTopicsKey, reported, tick_at(ms));
      facts.topics_panel_seen = watch.effective(tick_at(ms));
      ms += 100;
      return guard.on_tick(velocity_place(facts), true, context(true));
    };
  EXPECT_FALSE(tick(PanelSeen::Visible).has_value());
  guard.on_sent(true, "tok", 7);
  EXPECT_FALSE(tick(PanelSeen::Visible).has_value());
  const auto leave = tick(PanelSeen::Minimized);
  ASSERT_TRUE(leave.has_value());
  EXPECT_EQ(leave->owed, VelocityOwed::SendZero);
  EXPECT_EQ(
    line(act(guard, leave)),
    "AR VELOCITY: /cmd_vel page left (the Topics panel is minimized in AR) - last command not "
    "zero: sent one zero velocity");
  for (int i = 0; i < 10; ++i) {
    EXPECT_FALSE(tick(PanelSeen::Minimized).has_value());
  }
  EXPECT_FALSE(tick(PanelSeen::Visible).has_value());
  const auto second = tick(PanelSeen::Minimized);
  ASSERT_TRUE(second.has_value());
  EXPECT_EQ(second->owed, VelocityOwed::LastWasZero);
}

TEST(VelocityGuard, AHiddenTopicsPanelCountsAfterTheGraceAndAStaleOneNever)
{
  PanelWatch watch;
  VelocityGuard guard;
  VelocityPlaceFacts facts = strip_tab();
  const auto tick = [&](PanelSeen reported, int ms) {
      watch.update(kPanelWatchTopicsKey, reported, tick_at(ms));
      facts.topics_panel_seen = watch.effective(tick_at(ms));
      return guard.on_tick(velocity_place(facts), true, context(true));
    };
  EXPECT_FALSE(tick(PanelSeen::Visible, 0).has_value());
  guard.on_sent(true, "tok", 7);
  // A stale HIDDEN right after the panel was shown, replaced by VISIBLE within the grace.
  EXPECT_FALSE(tick(PanelSeen::Hidden, 1000).has_value());
  EXPECT_FALSE(tick(PanelSeen::Hidden, 2900).has_value());
  EXPECT_FALSE(tick(PanelSeen::Visible, 3000).has_value());
  EXPECT_FALSE(tick(PanelSeen::Visible, 9000).has_value());
  // A HIDDEN that stands for the grace is the person's doing: one leave with the 3 s gone.
  EXPECT_FALSE(tick(PanelSeen::Hidden, 10000).has_value());
  const auto leave = tick(PanelSeen::Hidden, 10000 + 3000);
  ASSERT_TRUE(leave.has_value());
  EXPECT_EQ(leave->owed, VelocityOwed::SendZero);
  EXPECT_EQ(leave->why, "the Topics panel is hidden in AR");
}

TEST(VelocityGuard, ANotZeroSendIntoAMinimizedTopicsPanelIsOneDecisionAndTheSwitchOffSkipsIt)
{
  PanelWatch watch;
  VelocityGuard guard;
  VelocityPlaceFacts facts = strip_tab();
  watch.update(kPanelWatchTopicsKey, PanelSeen::Minimized, tick_at(0));
  facts.topics_panel_seen = watch.effective(tick_at(0));
  EXPECT_FALSE(guard.on_tick(velocity_place(facts), true, context(false)).has_value());
  guard.on_sent(true, "tok", 7);
  const auto skip = guard.on_tick(velocity_place(facts), true, context(false));
  ASSERT_TRUE(skip.has_value());
  EXPECT_EQ(skip->owed, VelocityOwed::SwitchedOff);
  EXPECT_NE(skip->why.find("the Topics panel is minimized in AR"), std::string::npos)
    << skip->why;
  EXPECT_TRUE(guard.last_sent_nonzero());
  EXPECT_FALSE(guard.on_tick(velocity_place(facts), true, context(false)).has_value());
}

}  // namespace
