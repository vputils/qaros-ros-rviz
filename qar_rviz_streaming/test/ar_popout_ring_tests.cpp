// Copyright 2026 QuaternAR
// SPDX-License-Identifier: MIT
//
// The ring of four web panels that a topic of the Topics panel is popped out into, against a fake
// panel factory and a clock that the tests move: spares made ahead, hidden, navigated only while
// hidden, shown when the page is connected, moved in steps and hidden again. No QarOS, no Qt.

#include "qar_rviz_streaming/ar_popout_ring.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "qar_rviz_streaming/ar_control_panel_placement.hpp"

namespace
{

using qar_rviz_streaming::ArPopoutRing;
using qar_rviz_streaming::Clock;
using qar_rviz_streaming::PopOutResult;
using qar_rviz_streaming::RingConfig;
using qar_rviz_streaming::RingMotion;
using qar_rviz_streaming::RingSlotState;
using qar_rviz_streaming::WebPanelUpdate;
using std::chrono::milliseconds;

/// A panel that records what it is asked and remembers its state, so that a navigate of a panel
/// that is on show is counted.
class FakeAdapter : public qar_ar_core::IQarUrlPanelAdapter
{
public:
  bool navigate(const std::string & url) override
  {
    calls.push_back("navigate " + url);
    if (state == QAR_GUI_PANEL_STATE_VISIBLE) {
      ++navigates_while_visible;
    }
    return true;
  }
  bool set_placement(const qar_ar_core::UrlPanelPlacement & placement) override
  {
    calls.push_back("place");
    placed_x.push_back(placement.pose.position.x);
    placed.push_back(placement.pose);
    return true;
  }
  bool set_state(QarGuiPanelState wanted) override
  {
    calls.push_back(wanted == QAR_GUI_PANEL_STATE_VISIBLE ? "show" : "hide");
    state = wanted;
    return true;
  }
  bool set_display_name(const std::string & name) override
  {
    calls.push_back("name " + name);
    return true;
  }
  void close() override { calls.push_back("close"); }
  void detach() override { calls.push_back("detach"); }
  bool supports_detach() const override { return true; }
  const std::string & last_error() const override { return error; }
  bool pending() const override { return !created; }
  void drain_results(std::vector<qar_ar_core::PanelOpResult> & out) override
  {
    if (!created && complete_create) {
      created = true;
      qar_ar_core::PanelOpResult result;
      result.op = qar_ar_core::PanelOpResult::Op::Create;
      result.ok = create_ok;
      result.reattached = reattached;
      result.error = "no room";
      out.push_back(result);
    }
  }

  std::vector<std::string> calls;
  std::vector<float> placed_x;
  std::vector<QarPose> placed;
  QarGuiPanelState state = QAR_GUI_PANEL_STATE_VISIBLE;
  int navigates_while_visible = 0;
  bool created = false;
  bool complete_create = true;
  bool create_ok = true;
  bool reattached = false;
  std::string error;

  std::size_t count(const std::string & call) const
  {
    return static_cast<std::size_t>(std::count(calls.begin(), calls.end(), call));
  }
  bool has_prefix(const std::string & prefix) const
  {
    return std::any_of(calls.begin(), calls.end(), [&prefix](const std::string & call) {
        return call.compare(0, prefix.size(), prefix) == 0;
      });
  }
};

class FakeFactory : public qar_ar_core::IQarUrlPanelFactory
{
public:
  std::shared_ptr<qar_ar_core::IQarUrlPanelAdapter> create_url_panel(
    const qar_ar_core::UrlPanelDesc & desc) override
  {
    if (fail) {
      error = "no session";
      return nullptr;
    }
    descs.push_back(desc);
    auto adapter = std::make_shared<FakeAdapter>();
    adapter->state = desc.start_hidden ? QAR_GUI_PANEL_STATE_HIDDEN : QAR_GUI_PANEL_STATE_VISIBLE;
    adapter->complete_create = auto_complete;
    adapter->reattached = reattach;
    made.push_back(adapter);
    return adapter;
  }
  const std::string & last_error() const override { return error; }

  std::vector<qar_ar_core::UrlPanelDesc> descs;
  std::vector<std::shared_ptr<FakeAdapter>> made;
  bool fail = false;
  bool auto_complete = true;
  bool reattach = false;
  std::string error;

  int violations() const
  {
    int total = 0;
    for (const auto & adapter : made) {
      total += adapter->navigates_while_visible;
    }
    return total;
  }
};

const Clock::time_point kT0 = Clock::time_point{} + std::chrono::hours(1);

Clock::time_point at(long long ms)
{
  return kT0 + milliseconds(ms);
}

RingConfig config(WebPanelUpdate policy = WebPanelUpdate::Buffer)
{
  RingConfig out;
  out.policy = policy;
  out.common_names = {"topics-ring:1", "topics-ring:2", "topics-ring:3", "topics-ring:4"};
  return out;
}

qar_ar_core::UrlPanelPlacement topics_placement()
{
  qar_ar_core::UrlPanelPlacement placement;
  placement.pose.position = QarVector3{0.0f, 1.5f, -1.0f};
  placement.pose.orientation = QarQuaternion{0.0f, 0.0f, 0.0f, 1.0f};
  placement.size = QarGuiPanelSize{0.55f, 0.55f, 1.0f};
  return placement;
}

QarPose pose_at(float x)
{
  QarPose pose{};
  pose.position = QarVector3{x, 1.5f, -1.0f};
  pose.orientation = QarQuaternion{0.0f, 0.0f, 0.0f, 1.0f};
  return pose;
}

std::string joined(const std::vector<std::string> & lines)
{
  std::string text;
  for (const std::string & line : lines) {
    text += line + "\n";
  }
  return text;
}

const char * kTopicUrl = "http://127.0.0.1:1/odom";

/// A ring in which the first spare exists.
struct WithSpare
{
  FakeFactory factory;
  ArPopoutRing ring;

  explicit WithSpare(WebPanelUpdate policy = WebPanelUpdate::Buffer)
  : ring(factory, config(policy))
  {
    ring.set_topics_placement(topics_placement());
    ring.set_spare_url("http://127.0.0.1:1/spare");
    ring.want_spare(at(0));
    ring.tick(at(10), RingMotion::Animated);
    ring.tick(at(20), RingMotion::Animated);
  }

  PopOutResult pop(int slot, const std::string & cid, long long ms, std::string & why,
    const std::string & url = kTopicUrl)
  {
    return ring.pop_out(slot, cid, url, "/qar_demo/" + cid, topics_placement(), pose_at(-1.0f),
        at(ms), why);
  }

  FakeAdapter & panel(std::size_t index) { return *factory.made.at(index); }
};

}  // namespace

TEST(ArPopoutRing, ASpareIsMadeHiddenBehindTheTopicsPanelAfterItWasWantedNeverBefore)
{
  FakeFactory factory;
  ArPopoutRing ring(factory, config());
  ring.set_topics_placement(topics_placement());
  ring.set_spare_url("http://127.0.0.1:1/spare");
  ring.tick(at(0), RingMotion::Animated);
  EXPECT_TRUE(factory.descs.empty()) << "nothing is made before a spare is wanted";
  ring.want_spare(at(5));
  ring.tick(at(10), RingMotion::Animated);
  ASSERT_EQ(factory.descs.size(), 1u);
  const qar_ar_core::UrlPanelDesc & desc = factory.descs[0];
  EXPECT_EQ(desc.common_name, "topics-ring:1");
  EXPECT_TRUE(desc.start_hidden);
  EXPECT_EQ(desc.url, "http://127.0.0.1:1/spare");
  EXPECT_EQ(desc.display_name, "Topic");
  EXPECT_NEAR(desc.placement.pose.position.z, -0.98f, 1e-6f) << "0.02 m behind: along +Z";
  EXPECT_FLOAT_EQ(desc.placement.pose.position.x, 0.0f);
  EXPECT_FLOAT_EQ(desc.placement.size.width_meters, 0.55f);
  EXPECT_EQ(ring.state(0), RingSlotState::Creating);
  ring.tick(at(20), RingMotion::Animated);
  EXPECT_EQ(ring.state(0), RingSlotState::Spare);
  EXPECT_EQ(ring.made(), 1u);
  EXPECT_NE(joined(ring.take_log()).find("AR PANELS: made 'topics-ring:1' hidden (1 web panels"),
    std::string::npos);
  // One spare is enough: no second one is made while it waits.
  ring.tick(at(30), RingMotion::Animated);
  ring.tick(at(40), RingMotion::Animated);
  EXPECT_EQ(factory.descs.size(), 1u);
}

TEST(ArPopoutRing, ASpareBehindARotatedPanelIsBehindItAlongItsOwnZAxis)
{
  FakeFactory factory;
  ArPopoutRing ring(factory, config());
  qar_ar_core::UrlPanelPlacement placement = topics_placement();
  // A quarter turn about +Y: panel +Z points along room +X.
  placement.pose.orientation = QarQuaternion{0.0f, 0.70710678f, 0.0f, 0.70710678f};
  ring.set_topics_placement(placement);
  ring.set_spare_url("http://127.0.0.1:1/spare");
  ring.want_spare(at(0));
  ring.tick(at(10), RingMotion::Animated);
  ASSERT_EQ(factory.descs.size(), 1u);
  EXPECT_NEAR(factory.descs[0].placement.pose.position.x, 0.02f, 1e-5f);
  EXPECT_NEAR(factory.descs[0].placement.pose.position.z, -1.0f, 1e-5f);
}

TEST(ArPopoutRing, AFirstPopOutNavigatesTheHiddenSparePlacesItShowsItAndMovesItToItsSlot)
{
  WithSpare w;
  FakeAdapter & spare = w.panel(0);
  std::string why;
  ASSERT_EQ(w.pop(0, "c1", 100, why), PopOutResult::Started) << why;
  EXPECT_EQ(w.ring.state(0), RingSlotState::Loading);
  EXPECT_EQ(w.ring.content(0), "c1");
  EXPECT_EQ(w.ring.slot_of("c1"), 0);
  EXPECT_EQ(spare.calls, (std::vector<std::string>{
      std::string("navigate ") + kTopicUrl, "name /qar_demo/c1"}));
  EXPECT_EQ(spare.state, QAR_GUI_PANEL_STATE_HIDDEN) << "the page loads while the panel is hidden";
  EXPECT_EQ(spare.navigates_while_visible, 0);

  w.ring.on_page_connected("c1", at(300));
  EXPECT_EQ(w.ring.state(0), RingSlotState::Showing);
  ASSERT_GE(spare.calls.size(), 4u);
  EXPECT_EQ(spare.calls[2], "place") << "placed at the Topics pose before it is shown";
  EXPECT_EQ(spare.calls[3], "show");
  EXPECT_FLOAT_EQ(spare.placed_x.back(), 0.0f);
  EXPECT_EQ(spare.state, QAR_GUI_PANEL_STATE_VISIBLE);

  // Five updates 50 ms apart at 36, 64, 84, 96 and 100 percent of the way to x = -1.
  const float fractions[] = {0.36f, 0.64f, 0.84f, 0.96f, 1.0f};
  for (int step = 1; step <= 5; ++step) {
    w.ring.tick(at(300 + 50 * step), RingMotion::Animated);
    ASSERT_EQ(spare.placed_x.size(), static_cast<std::size_t>(1 + step)) << step;
    EXPECT_NEAR(spare.placed_x.back(), -fractions[step - 1], 1e-5f) << step;
  }
  EXPECT_EQ(w.ring.state(0), RingSlotState::Shown);
  w.ring.tick(at(700), RingMotion::Animated);
  EXPECT_EQ(spare.placed_x.size(), 6u) << "a motion has five updates and no more";
  const std::string log = joined(w.ring.take_log());
  EXPECT_NE(log.find("AR POP-OUT: c1 -> slot 1 in 450 ms (page connected)"), std::string::npos)
    << log;
  EXPECT_NE(log.find("AR MOTION: topics-ring:1 5 steps in 250 ms (animated)"), std::string::npos)
    << log;
  EXPECT_EQ(w.factory.violations(), 0);
}

TEST(ArPopoutRing, ThePopOutNeverMakesAPanelAtThePressAndTheNextSpareFollowsTheUseOfTheLast)
{
  WithSpare w;
  std::string why;
  EXPECT_EQ(w.ring.made(), 1u);
  ASSERT_EQ(w.pop(0, "c1", 100, why), PopOutResult::Started);
  EXPECT_EQ(w.ring.made(), 1u) << "nothing was made by the press";
  EXPECT_EQ(w.factory.descs.size(), 1u);
  w.ring.tick(at(110), RingMotion::Animated);
  ASSERT_EQ(w.factory.descs.size(), 2u) << "the next spare is made after the last one was used";
  EXPECT_EQ(w.factory.descs[1].common_name, "topics-ring:2");
  EXPECT_TRUE(w.factory.descs[1].start_hidden);
  w.ring.tick(at(120), RingMotion::Animated);
  EXPECT_EQ(w.ring.state(1), RingSlotState::Spare);
  ASSERT_EQ(w.pop(1, "c2", 200, why), PopOutResult::Started);
  w.ring.tick(at(210), RingMotion::Animated);
  w.ring.tick(at(220), RingMotion::Animated);
  ASSERT_EQ(w.pop(2, "c3", 300, why), PopOutResult::Started);
  w.ring.tick(at(310), RingMotion::Animated);
  w.ring.tick(at(320), RingMotion::Animated);
  ASSERT_EQ(w.pop(3, "c4", 400, why), PopOutResult::Started);
  EXPECT_EQ(w.ring.in_use(), 4u);
  w.ring.tick(at(410), RingMotion::Animated);
  w.ring.tick(at(420), RingMotion::Animated);
  EXPECT_EQ(w.factory.descs.size(), 5u) << "the ring grows: a fifth spare follows the fourth use";
  EXPECT_EQ(w.factory.descs[4].common_name, "topics-ring:5");
  EXPECT_EQ(w.ring.made(), 5u);
  EXPECT_EQ(w.factory.violations(), 0);
}

TEST(ArPopoutRing, ANavigateReachesAPanelOnlyWhileItIsASpare)
{
  WithSpare w;
  std::string why;
  ASSERT_EQ(w.pop(0, "c1", 100, why), PopOutResult::Started);
  w.ring.on_page_connected("c1", at(200));
  for (int i = 1; i <= 5; ++i) {
    w.ring.tick(at(200 + 50 * i), RingMotion::Animated);
  }
  ASSERT_EQ(w.ring.state(0), RingSlotState::Shown);
  // The panel is shown now: another topic cannot be put into it.
  EXPECT_EQ(w.pop(0, "c2", 600, why, "http://127.0.0.1:1/other"), PopOutResult::Refused);
  EXPECT_EQ(why, "that panel is in use");
  EXPECT_EQ(w.panel(0).count("navigate http://127.0.0.1:1/other"), 0u);
  // Back: the panel is hidden, a spare again, and may be navigated.
  w.ring.back("c1", pose_at(0.0f), at(700));
  for (int i = 1; i <= 5; ++i) {
    w.ring.tick(at(700 + 50 * i), RingMotion::Animated);
  }
  ASSERT_EQ(w.ring.state(0), RingSlotState::Spare);
  ASSERT_EQ(w.pop(0, "c2", 1000, why, "http://127.0.0.1:1/other"), PopOutResult::Started);
  EXPECT_EQ(w.panel(0).count("navigate http://127.0.0.1:1/other"), 1u);
  EXPECT_EQ(w.factory.violations(), 0) << "no navigate ever reached a panel that was visible";
}

TEST(ArPopoutRing, APageThatGetsNoViewerIsShownAfterOneAndAHalfSeconds)
{
  WithSpare w;
  std::string why;
  ASSERT_EQ(w.pop(0, "c1", 100, why), PopOutResult::Started);
  w.ring.tick(at(1599), RingMotion::Animated);
  EXPECT_EQ(w.ring.state(0), RingSlotState::Loading);
  w.ring.tick(at(1600), RingMotion::Animated);
  EXPECT_EQ(w.ring.state(0), RingSlotState::Showing);
  EXPECT_EQ(w.panel(0).state, QAR_GUI_PANEL_STATE_VISIBLE);
  for (int i = 1; i <= 5; ++i) {
    w.ring.tick(at(1600 + 50 * i), RingMotion::Animated);
  }
  EXPECT_EQ(w.ring.state(0), RingSlotState::Shown);
  EXPECT_NE(joined(w.ring.take_log()).find("AR POP-OUT: c1 -> slot 1 in 1750 ms (timeout)"),
    std::string::npos);
  EXPECT_EQ(w.ring.counters().timeouts, 1u);
  // A viewer that comes late changes nothing.
  w.ring.on_page_connected("c1", at(2000));
  EXPECT_EQ(w.ring.state(0), RingSlotState::Shown);
}

TEST(ArPopoutRing, ALateTickSendsTheNewestStepAndSkipsTheOnesBeforeIt)
{
  WithSpare w;
  std::string why;
  ASSERT_EQ(w.pop(0, "c1", 100, why), PopOutResult::Started);
  w.ring.on_page_connected("c1", at(200));
  const std::size_t before = w.panel(0).placed_x.size();
  w.ring.tick(at(330), RingMotion::Animated);   // 130 ms after the start: step 2
  ASSERT_EQ(w.panel(0).placed_x.size(), before + 1);
  EXPECT_NEAR(w.panel(0).placed_x.back(), -0.64f, 1e-5f);
  w.ring.tick(at(1000), RingMotion::Animated);  // far beyond the end: the last step
  ASSERT_EQ(w.panel(0).placed_x.size(), before + 2);
  EXPECT_NEAR(w.panel(0).placed_x.back(), -1.0f, 1e-5f);
  EXPECT_EQ(w.ring.state(0), RingSlotState::Shown);
  EXPECT_NE(joined(w.ring.take_log()).find("AR MOTION: topics-ring:1 2 steps"), std::string::npos);
}

TEST(ArPopoutRing, AStepMotionPlacesOncePlacesAtTheSlotBeforeTheShowAndMakesNoMotion)
{
  WithSpare w;
  std::string why;
  w.ring.tick(at(30), RingMotion::Step);
  ASSERT_EQ(w.pop(0, "c1", 100, why), PopOutResult::Started);
  w.ring.on_page_connected("c1", at(200));
  FakeAdapter & spare = w.panel(0);
  EXPECT_EQ(w.ring.state(0), RingSlotState::Shown);
  ASSERT_GE(spare.calls.size(), 4u);
  EXPECT_EQ(spare.calls[spare.calls.size() - 2], "place");
  EXPECT_EQ(spare.calls.back(), "show");
  EXPECT_EQ(spare.placed_x.size(), 1u) << "one placement for the whole pop-out";
  EXPECT_FLOAT_EQ(spare.placed_x[0], -1.0f);
  w.ring.tick(at(400), RingMotion::Step);
  EXPECT_EQ(spare.placed_x.size(), 1u);

  // Back, without a motion: hidden from its slot.
  w.ring.back("c1", pose_at(0.0f), at(500));
  EXPECT_EQ(w.ring.state(0), RingSlotState::Spare);
  EXPECT_EQ(spare.calls.back(), "hide");
  EXPECT_EQ(spare.placed_x.size(), 1u);
}

TEST(ArPopoutRing, BackMovesThePanelToTheTopicsPoseInFiveStepsThenHidesItAndKeepsItsPage)
{
  WithSpare w;
  std::string why;
  ASSERT_EQ(w.pop(0, "c1", 100, why), PopOutResult::Started);
  w.ring.on_page_connected("c1", at(200));
  for (int i = 1; i <= 5; ++i) {
    w.ring.tick(at(200 + 50 * i), RingMotion::Animated);
  }
  FakeAdapter & panel = w.panel(0);
  ASSERT_FLOAT_EQ(panel.placed_x.back(), -1.0f);
  const std::size_t navigates = panel.count(std::string("navigate ") + kTopicUrl);
  w.ring.take_log();
  panel.placed_x.clear();
  w.ring.back("c1", pose_at(0.0f), at(1000));
  EXPECT_EQ(w.ring.state(0), RingSlotState::Returning);
  EXPECT_EQ(w.ring.slot_of("c1"), 0) << "it is still the panel of c1 on its way back";
  const float expected[] = {-0.64f, -0.36f, -0.16f, -0.04f, 0.0f};
  for (int i = 1; i <= 5; ++i) {
    w.ring.tick(at(1000 + 50 * i), RingMotion::Animated);
    ASSERT_EQ(panel.placed_x.size(), static_cast<std::size_t>(i)) << i;
    EXPECT_NEAR(panel.placed_x.back(), expected[i - 1], 1e-5f) << i;
  }
  EXPECT_EQ(w.ring.state(0), RingSlotState::Spare);
  EXPECT_EQ(panel.calls.back(), "hide");
  EXPECT_EQ(panel.state, QAR_GUI_PANEL_STATE_HIDDEN);
  EXPECT_EQ(w.ring.content(0), "");
  EXPECT_EQ(w.ring.slot_of("c1"), -1);
  EXPECT_EQ(panel.count("close"), 0u);
  EXPECT_EQ(panel.count(std::string("navigate ") + kTopicUrl), navigates) << "its page stays";
  EXPECT_NE(joined(w.ring.take_log()).find("AR POP-OUT: c1 back from slot 1 after 250 ms"),
    std::string::npos);

  // The same topic can go out again: the panel still shows its page, so nothing is navigated and
  // nothing is waited for.
  ASSERT_EQ(w.pop(0, "c1", 2000, why), PopOutResult::Started);
  EXPECT_EQ(panel.count(std::string("navigate ") + kTopicUrl), navigates);
  EXPECT_EQ(w.ring.state(0), RingSlotState::Showing);
  EXPECT_EQ(w.factory.violations(), 0);
}

TEST(ArPopoutRing, BackWhileThePageLoadsHidesThePanelAtOnce)
{
  WithSpare w;
  std::string why;
  ASSERT_EQ(w.pop(0, "c1", 100, why), PopOutResult::Started);
  w.ring.back("c1", pose_at(0.0f), at(200));
  EXPECT_EQ(w.ring.state(0), RingSlotState::Spare);
  EXPECT_EQ(w.panel(0).state, QAR_GUI_PANEL_STATE_HIDDEN);
  // The page that connects afterwards does not show it.
  w.ring.on_page_connected("c1", at(300));
  w.ring.tick(at(2000), RingMotion::Animated);
  EXPECT_EQ(w.ring.state(0), RingSlotState::Spare);
  EXPECT_EQ(w.panel(0).state, QAR_GUI_PANEL_STATE_HIDDEN);
}

TEST(ArPopoutRing, ARemovedTopicHidesItsPanelAtOnceWithoutAMotion)
{
  WithSpare w;
  std::string why;
  ASSERT_EQ(w.pop(0, "c1", 100, why), PopOutResult::Started);
  w.ring.on_page_connected("c1", at(200));
  for (int i = 1; i <= 5; ++i) {
    w.ring.tick(at(200 + 50 * i), RingMotion::Animated);
  }
  const std::size_t placements = w.panel(0).placed_x.size();
  w.ring.remove("c1", at(600));
  EXPECT_EQ(w.ring.state(0), RingSlotState::Spare);
  EXPECT_EQ(w.panel(0).state, QAR_GUI_PANEL_STATE_HIDDEN);
  EXPECT_EQ(w.panel(0).placed_x.size(), placements);
  EXPECT_EQ(w.ring.slot_of("c1"), -1);
  w.ring.remove("c1", at(700));
  w.ring.remove("nothing", at(700));
}

TEST(ArPopoutRing, APopOutThatFindsNoSparePressAgainAfterOpeningAndIsRefusedAfterThreeSeconds)
{
  FakeFactory factory;
  factory.auto_complete = false;
  ArPopoutRing ring(factory, config());
  ring.set_topics_placement(topics_placement());
  ring.set_spare_url("http://127.0.0.1:1/spare");
  ring.want_spare(at(0));
  ring.tick(at(10), RingMotion::Animated);
  ASSERT_EQ(factory.made.size(), 1u);
  std::string why;
  const auto press = [&](long long ms) {
      return ring.pop_out(0, "c1", kTopicUrl, "/qar_demo/odom", topics_placement(), pose_at(-1.0f),
          at(ms), why);
    };
  EXPECT_EQ(press(100), PopOutResult::NotReady);
  EXPECT_FALSE(ring.slot_ready(0));
  EXPECT_EQ(press(1000), PopOutResult::NotReady);
  EXPECT_EQ(press(3099), PopOutResult::NotReady);
  EXPECT_EQ(press(3100), PopOutResult::Refused);
  EXPECT_EQ(why, "The pop-out panel is not ready yet: press again");
  EXPECT_NE(joined(ring.take_log()).find("not ready after 3000 ms"), std::string::npos);
  // The next press starts the wait again; once the panel is made, it is taken.
  EXPECT_EQ(press(3200), PopOutResult::NotReady);
  factory.made[0]->complete_create = true;
  ring.tick(at(3300), RingMotion::Animated);
  EXPECT_TRUE(ring.slot_ready(0));
  EXPECT_EQ(press(3400), PopOutResult::Started);
}

TEST(ArPopoutRing, ASlotThatIsNotTheFirstFreeIsMadeBeforeTheOnesBeforeIt)
{
  FakeFactory factory;
  ArPopoutRing ring(factory, config());
  ring.set_topics_placement(topics_placement());
  ring.set_spare_url("http://127.0.0.1:1/spare");
  std::string why;
  // A restore pops a topic out into slot 3 while slots 0 .. 2 are free.
  EXPECT_EQ(ring.pop_out(2, "c1", kTopicUrl, "n", topics_placement(), pose_at(-1.0f), at(0), why),
    PopOutResult::NotReady);
  ring.tick(at(10), RingMotion::Animated);
  ASSERT_EQ(factory.descs.size(), 1u);
  EXPECT_EQ(factory.descs[0].common_name, "topics-ring:3");
  ring.tick(at(20), RingMotion::Animated);
  EXPECT_EQ(ring.pop_out(2, "c1", kTopicUrl, "n", topics_placement(), pose_at(-1.0f), at(30), why),
    PopOutResult::Started);
}

TEST(ArPopoutRing, PopOutRefusesWhatCannotBeTaken)
{
  WithSpare w;
  std::string why;
  const auto press = [&](int slot, const std::string & cid) {
      return w.ring.pop_out(
        slot, cid, kTopicUrl, "n", topics_placement(), pose_at(-1.0f), at(0), why);
    };
  EXPECT_EQ(press(-1, "c1"), PopOutResult::Refused);
  EXPECT_EQ(why, "no such pop-out panel");
  EXPECT_EQ(press(qar_rviz_streaming::kRingPanels, "c1"), PopOutResult::Refused);
  EXPECT_EQ(why, "no such pop-out panel");
  EXPECT_EQ(press(0, ""), PopOutResult::Refused);
  EXPECT_FALSE(why.empty());
  ASSERT_EQ(w.pop(0, "c1", 10, why), PopOutResult::Started);
  EXPECT_EQ(w.pop(1, "c1", 20, why), PopOutResult::Refused);
  EXPECT_EQ(why, "already popped out");
  EXPECT_FALSE(w.ring.slot_ready(4));
  EXPECT_FALSE(w.ring.slot_ready(qar_rviz_streaming::kRingPanels));
  EXPECT_EQ(w.ring.state(7), RingSlotState::None);
  EXPECT_EQ(w.ring.content(-3), "");
}

/// A ring whose panels are made one at a time and whose Create results the test releases: the
/// way the Hub answers when several panels are queued.
struct SlowRing
{
  FakeFactory factory;
  ArPopoutRing ring;
  std::string why;

  explicit SlowRing(RingConfig cfg = config())
  : ring(factory, cfg)
  {
    factory.auto_complete = false;
    ring.set_topics_placement(topics_placement());
    ring.set_spare_url("http://127.0.0.1:1/spare");
  }

  /// A pop-out that nobody pressed, as the host asks it at every tick.
  PopOutResult restore(int slot, const std::string & cid, long long ms)
  {
    return ring.pop_out(
      slot, cid, kTopicUrl, "/qar_demo/" + cid, topics_placement(), pose_at(-1.0f), at(ms), why,
      true);
  }
  PopOutResult press(int slot, const std::string & cid, long long ms)
  {
    return ring.pop_out(
      slot, cid, kTopicUrl, "/qar_demo/" + cid, topics_placement(), pose_at(-1.0f), at(ms), why);
  }
  /// The Create result of the newest panel arrives.
  void release_newest(long long ms)
  {
    factory.made.back()->complete_create = true;
    ring.tick(at(ms), RingMotion::Animated);
  }
};

TEST(ArPopoutRing, ARestoreThatWaitsTenSecondsForItsPanelStillPopsOut)
{
  SlowRing w;
  ASSERT_EQ(w.restore(0, "c1", 100), PopOutResult::NotReady);
  w.ring.tick(at(110), RingMotion::Animated);
  ASSERT_EQ(w.factory.made.size(), 1u);
  EXPECT_EQ(w.restore(0, "c1", 3200), PopOutResult::NotReady) << "a press would be refused here";
  EXPECT_EQ(w.restore(0, "c1", 9000), PopOutResult::NotReady);
  w.release_newest(10100);
  EXPECT_EQ(w.ring.state(0), RingSlotState::Spare);
  EXPECT_EQ(w.restore(0, "c1", 10110), PopOutResult::Started);
  EXPECT_EQ(w.ring.slot_of("c1"), 0);
  EXPECT_EQ(joined(w.ring.take_log()).find("not ready after"), std::string::npos);
  EXPECT_TRUE(w.ring.take_failed().empty());
}

TEST(ArPopoutRing, ARestoreThatPassesItsBoundIsRefusedWithALogLineAndAPressStillRefusesAfterThree)
{
  SlowRing w;
  ASSERT_EQ(w.restore(0, "c1", 100), PopOutResult::NotReady);
  w.ring.tick(at(110), RingMotion::Animated);
  EXPECT_EQ(w.restore(0, "c1", 90099), PopOutResult::NotReady) << "90 s from the first ask";
  EXPECT_EQ(w.restore(0, "c1", 90100), PopOutResult::Refused);
  EXPECT_EQ(w.why, "The pop-out panel was not made in time");
  const std::string log = joined(w.ring.take_log());
  EXPECT_NE(log.find("AR POP-OUT: topics-ring:1 not ready after 90000 ms (restore)"),
    std::string::npos) << log;
  // The same slot, a press: the 3 s rule of a press is the old one.
  SlowRing p;
  ASSERT_EQ(p.press(0, "c2", 100), PopOutResult::NotReady);
  EXPECT_EQ(p.press(0, "c2", 3099), PopOutResult::NotReady);
  EXPECT_EQ(p.press(0, "c2", 3100), PopOutResult::Refused);
  EXPECT_EQ(p.why, "The pop-out panel is not ready yet: press again");
}

TEST(ArPopoutRing, ARestoreWhoseCreateResultFailsIsReportedByTakeFailed)
{
  SlowRing w;
  ASSERT_EQ(w.restore(1, "c1", 100), PopOutResult::NotReady);
  w.ring.tick(at(110), RingMotion::Animated);
  ASSERT_EQ(w.factory.made.size(), 1u);
  EXPECT_EQ(w.factory.descs[0].common_name, "topics-ring:2") << "the slot that waits is made first";
  w.factory.made[0]->create_ok = false;
  w.release_newest(5000);
  const std::vector<std::string> failed = w.ring.take_failed();
  ASSERT_EQ(failed.size(), 1u);
  EXPECT_EQ(failed[0], "c1");
  EXPECT_NE(joined(w.ring.take_log()).find("'topics-ring:2' could not be made - no room"),
    std::string::npos);
  EXPECT_EQ(w.ring.counters().made, 0u) << "a failed create is no panel";
  EXPECT_TRUE(w.ring.take_failed().empty()) << "reported once";
}

TEST(ArPopoutRing, ARestoreThatTheHostReturnedIsNotReportedAgainWhenItsCreateFails)
{
  SlowRing w;
  ASSERT_EQ(w.restore(0, "c1", 100), PopOutResult::NotReady);
  w.ring.tick(at(110), RingMotion::Animated);
  w.ring.back("c1", pose_at(0.0f), at(200));
  w.factory.made[0]->create_ok = false;
  w.release_newest(300);
  EXPECT_TRUE(w.ring.take_failed().empty());
}

TEST(ArPopoutRing, TwoSavedPopOutsAreBothRestoredWhenEachPanelTakesEightSeconds)
{
  // The loop of the host: every tick it asks again for each tab that the state holds popped out
  // and the ring does not, and stops at the first that is not ready.
  SlowRing w;
  std::vector<std::pair<int, std::string>> saved = {{0, "c1"}, {1, "c2"}};
  std::vector<std::string> returned;
  long long ms = 100;
  int released = 0;
  for (; ms <= 40000; ms += 500) {
    for (const auto & entry : saved) {
      if (w.ring.slot_of(entry.second) >= 0) {
        continue;
      }
      const PopOutResult result = w.restore(entry.first, entry.second, ms);
      if (result == PopOutResult::Refused) {
        returned.push_back(entry.second);
      }
      if (result != PopOutResult::Started) {
        break;
      }
    }
    w.ring.tick(at(ms + 1), RingMotion::Animated);
    // The Hub answers the newest Create eight seconds after it was asked.
    if (w.factory.made.size() > static_cast<std::size_t>(released) &&
      ms >= 8000LL * (released + 1) + 500) {
      w.factory.made.back()->complete_create = true;
      ++released;
    }
  }
  EXPECT_TRUE(returned.empty());
  EXPECT_TRUE(w.ring.take_failed().empty());
  EXPECT_EQ(w.ring.slot_of("c1"), 0);
  EXPECT_EQ(w.ring.slot_of("c2"), 1);
  EXPECT_EQ(joined(w.ring.take_log()).find("not ready after"), std::string::npos);
}

TEST(ArPopoutRing, AfterAHubRestartANewRingFindsItsPanelsByNameAndPlacesTheTopicAtItsSlot)
{
  // The path the host runs: the ring is let go at the loss, a new one is made at the re-join, the
  // saved pop-out is asked for as a restore and the panel appears at its slot without a motion
  // that starts at the Topics panel.
  WithSpare first;
  std::string why;
  ASSERT_EQ(first.pop(0, "c1", 100, why), PopOutResult::Started);
  first.ring.detach_all();
  FakeFactory & factory = first.factory;
  factory.reattach = true;
  ArPopoutRing again(factory, config());
  again.set_topics_placement(topics_placement());
  again.set_spare_url("http://127.0.0.1:1/spare");
  again.want_spare(at(1000));
  EXPECT_EQ(
    again.pop_out(0, "c1", kTopicUrl, "n", topics_placement(), pose_at(-1.0f), at(1000), why, true),
    PopOutResult::NotReady);
  again.tick(at(1010), RingMotion::Animated);
  again.tick(at(1020), RingMotion::Animated);
  ASSERT_EQ(again.state(0), RingSlotState::Spare);
  EXPECT_EQ(again.counters().made, 1u);
  EXPECT_EQ(again.counters().reattached, 1u);
  qar_ar_core::UrlPanelPlacement from = topics_placement();
  from.pose = pose_at(-1.0f);  // the host starts a restore at the pose of the slot
  EXPECT_EQ(
    again.pop_out(0, "c1", kTopicUrl, "n", from, pose_at(-1.0f), at(1030), why, true),
    PopOutResult::Started);
  again.on_page_connected("c1", at(1040));
  FakeAdapter & panel = *factory.made.back();
  ASSERT_FALSE(panel.placed_x.empty());
  EXPECT_FLOAT_EQ(panel.placed_x.back(), -1.0f);
}

TEST(ArPopoutRing, TheEndOfTheSessionHidesAndDetachesEveryPanel)
{
  WithSpare w;
  std::string why;
  ASSERT_EQ(w.pop(0, "c1", 100, why), PopOutResult::Started);
  w.ring.tick(at(110), RingMotion::Animated);
  w.ring.tick(at(120), RingMotion::Animated);
  ASSERT_GE(w.factory.made.size(), 2u);
  w.ring.detach_all();
  for (const auto & panel : w.factory.made) {
    ASSERT_GE(panel->calls.size(), 2u);
    EXPECT_EQ(panel->calls[panel->calls.size() - 2], "hide");
    EXPECT_EQ(panel->calls.back(), "detach");
    EXPECT_EQ(panel->count("close"), 0u);
  }
  EXPECT_EQ(w.ring.state(0), RingSlotState::None);
  EXPECT_EQ(w.ring.slot_of("c1"), -1);
  const std::size_t made = w.factory.made.size();
  w.ring.tick(at(200), RingMotion::Animated);
  EXPECT_EQ(w.factory.made.size(), made) << "no spare until one is wanted again";
}

TEST(ArPopoutRing, PanelsOfAnEarlierSessionThatAreFoundAgainAreCountedAndAreSpares)
{
  FakeFactory factory;
  factory.reattach = true;
  ArPopoutRing ring(factory, config());
  ring.set_topics_placement(topics_placement());
  ring.set_spare_url("http://127.0.0.1:1/spare");
  ring.want_spare(at(0));
  ring.tick(at(10), RingMotion::Animated);
  ring.tick(at(20), RingMotion::Animated);
  EXPECT_EQ(ring.state(0), RingSlotState::Spare);
  EXPECT_EQ(ring.counters().made, 1u);
  EXPECT_EQ(ring.counters().reattached, 1u);
}

TEST(ArPopoutRing, APanelThatCannotBeMadeIsAskedForAgainAfterFiveSecondsAndLoggedOnce)
{
  FakeFactory factory;
  factory.fail = true;
  ArPopoutRing ring(factory, config());
  ring.set_topics_placement(topics_placement());
  ring.set_spare_url("http://127.0.0.1:1/spare");
  ring.want_spare(at(0));
  ring.tick(at(10), RingMotion::Animated);
  ring.tick(at(3000), RingMotion::Animated);
  EXPECT_TRUE(factory.made.empty());
  EXPECT_NE(joined(ring.take_log()).find("could not make 'topics-ring:1' - no session"),
    std::string::npos);
  ring.tick(at(5011), RingMotion::Animated);
  EXPECT_EQ(joined(ring.take_log()).find("could not make"), std::string::npos);
  factory.fail = false;
  ring.tick(at(10012), RingMotion::Animated);
  EXPECT_EQ(factory.made.size(), 1u);
}

TEST(ArPopoutRing, WithoutASpareAddressNothingIsMade)
{
  FakeFactory factory;
  ArPopoutRing ring(factory, config());
  ring.set_topics_placement(topics_placement());
  ring.want_spare(at(0));
  ring.tick(at(10), RingMotion::Animated);
  EXPECT_TRUE(factory.descs.empty());
}

TEST(ArPopoutRing, InPlaceMakesNothingAheadAndMakesThePanelAtThePressVisibleWithTheTopicsPage)
{
  FakeFactory factory;
  ArPopoutRing ring(factory, config(WebPanelUpdate::InPlace));
  ring.set_topics_placement(topics_placement());
  ring.set_spare_url("http://127.0.0.1:1/spare");
  ring.want_spare(at(0));
  ring.tick(at(10), RingMotion::Animated);
  EXPECT_TRUE(factory.descs.empty()) << "no spare is made ahead";
  EXPECT_TRUE(ring.slot_ready(0));

  std::string why;
  ASSERT_EQ(ring.pop_out(0, "c1", kTopicUrl, "/qar_demo/odom", topics_placement(), pose_at(-1.0f),
      at(100), why), PopOutResult::Started) << why;
  ASSERT_EQ(factory.descs.size(), 1u);
  EXPECT_EQ(factory.descs[0].url, kTopicUrl);
  EXPECT_FALSE(factory.descs[0].start_hidden);
  EXPECT_FLOAT_EQ(factory.descs[0].placement.pose.position.x, 0.0f) << "at the Topics pose";
  EXPECT_EQ(ring.slot_of("c1"), 0);
  EXPECT_EQ(ring.in_use(), 1u);
  ring.tick(at(110), RingMotion::Animated);
  EXPECT_EQ(ring.state(0), RingSlotState::Loading);
  EXPECT_TRUE(factory.made[0]->has_prefix("name /qar_demo/odom"));
  ring.on_page_connected("c1", at(300));
  EXPECT_EQ(ring.state(0), RingSlotState::Showing);
  EXPECT_FALSE(factory.made[0]->has_prefix("show")) << "it is on show already";
  for (int i = 1; i <= 5; ++i) {
    ring.tick(at(300 + 50 * i), RingMotion::Animated);
  }
  EXPECT_EQ(ring.state(0), RingSlotState::Shown);
  EXPECT_EQ(ring.made(), 1u);
  EXPECT_NE(joined(ring.take_log()).find("AR POP-OUT: c1 -> slot 1 in 450 ms (page connected) "
    "[made at the press]"), std::string::npos);
  EXPECT_EQ(factory.violations(), 0);
}

TEST(ArPopoutRing, InPlaceReusesAPanelByNavigatingItWhileHiddenAndShowingItAfterwards)
{
  FakeFactory factory;
  ArPopoutRing ring(factory, config(WebPanelUpdate::InPlace));
  ring.set_topics_placement(topics_placement());
  std::string why;
  ASSERT_EQ(ring.pop_out(0, "c1", kTopicUrl, "n", topics_placement(), pose_at(-1.0f), at(0), why),
    PopOutResult::Started);
  ring.tick(at(10), RingMotion::Animated);
  ring.on_page_connected("c1", at(100));
  for (int i = 1; i <= 5; ++i) {
    ring.tick(at(100 + 50 * i), RingMotion::Animated);
  }
  ring.back("c1", pose_at(0.0f), at(500));
  for (int i = 1; i <= 5; ++i) {
    ring.tick(at(500 + 50 * i), RingMotion::Animated);
  }
  ASSERT_EQ(ring.state(0), RingSlotState::Spare);
  FakeAdapter & panel = *factory.made[0];
  panel.calls.clear();
  ASSERT_EQ(ring.pop_out(0, "c2", "http://127.0.0.1:1/imu", "m", topics_placement(),
      pose_at(-1.0f), at(2000), why), PopOutResult::Started);
  EXPECT_EQ(factory.made.size(), 1u) << "the panel is reused, not made again";
  EXPECT_EQ(panel.calls.front(), "navigate http://127.0.0.1:1/imu");
  EXPECT_EQ(panel.state, QAR_GUI_PANEL_STATE_HIDDEN);
  EXPECT_EQ(panel.navigates_while_visible, 0);
  ring.on_page_connected("c2", at(2200));
  EXPECT_EQ(panel.state, QAR_GUI_PANEL_STATE_VISIBLE);
  for (int i = 1; i <= 5; ++i) {
    ring.tick(at(2200 + 50 * i), RingMotion::Animated);
  }
  EXPECT_NE(joined(ring.take_log()).find("[navigate then show]"), std::string::npos);
}

TEST(ArPopoutRing, InPlaceCanShowAPanelFirstAndNavigateItWhileItIsVisible)
{
  FakeFactory factory;
  RingConfig visible = config(WebPanelUpdate::InPlace);
  visible.navigate_visible = true;
  ArPopoutRing ring(factory, visible);
  ring.set_topics_placement(topics_placement());
  std::string why;
  ASSERT_EQ(ring.pop_out(0, "c1", kTopicUrl, "n", topics_placement(), pose_at(-1.0f), at(0), why),
    PopOutResult::Started);
  ring.tick(at(10), RingMotion::Animated);
  ring.on_page_connected("c1", at(100));
  for (int i = 1; i <= 5; ++i) {
    ring.tick(at(100 + 50 * i), RingMotion::Animated);
  }
  ring.back("c1", pose_at(0.0f), at(500));
  for (int i = 1; i <= 5; ++i) {
    ring.tick(at(500 + 50 * i), RingMotion::Animated);
  }
  FakeAdapter & panel = *factory.made[0];
  panel.calls.clear();
  ASSERT_EQ(ring.pop_out(0, "c2", "http://127.0.0.1:1/imu", "m", topics_placement(),
      pose_at(-1.0f), at(2000), why), PopOutResult::Started);
  ASSERT_GE(panel.calls.size(), 3u);
  EXPECT_EQ(panel.calls[0], "place");
  EXPECT_EQ(panel.calls[1], "show");
  EXPECT_EQ(panel.calls[2], "navigate http://127.0.0.1:1/imu") << "navigated while it is visible";
  EXPECT_EQ(panel.navigates_while_visible, 1);
  ring.on_page_connected("c2", at(2200));
  EXPECT_EQ(ring.state(0), RingSlotState::Showing);
  for (int i = 1; i <= 5; ++i) {
    ring.tick(at(2200 + 50 * i), RingMotion::Animated);
  }
  EXPECT_NE(joined(ring.take_log()).find("[show then navigate]"), std::string::npos);
}

TEST(ArPopoutRing, InPlaceReportsATopicWhosePanelCouldNotBeMade)
{
  FakeFactory factory;
  ArPopoutRing ring(factory, config(WebPanelUpdate::InPlace));
  ring.set_topics_placement(topics_placement());
  std::string why;
  ASSERT_EQ(ring.pop_out(0, "c1", kTopicUrl, "n", topics_placement(), pose_at(-1.0f), at(0), why),
    PopOutResult::Started);
  factory.made[0]->create_ok = false;
  ring.tick(at(10), RingMotion::Animated);
  EXPECT_EQ(ring.state(0), RingSlotState::None);
  EXPECT_EQ(ring.take_failed(), std::vector<std::string>{"c1"});
  EXPECT_TRUE(ring.take_failed().empty());
  EXPECT_EQ(ring.slot_of("c1"), -1);

  factory.fail = true;
  EXPECT_EQ(ring.pop_out(1, "c2", kTopicUrl, "n", topics_placement(), pose_at(-1.0f), at(20), why),
    PopOutResult::Refused);
  EXPECT_NE(why.find("could not be made"), std::string::npos);
}

TEST(ArPopoutRing, BothPoliciesCountTheSameEventsForTheSameScript)
{
  const auto run = [](WebPanelUpdate policy) {
      FakeFactory factory;
      ArPopoutRing ring(factory, config(policy));
      ring.set_topics_placement(topics_placement());
      ring.set_spare_url("http://127.0.0.1:1/spare");
      ring.want_spare(at(0));
      ring.tick(at(10), RingMotion::Animated);
      ring.tick(at(20), RingMotion::Animated);
      std::string why;
      ring.pop_out(0, "c1", kTopicUrl, "n", topics_placement(), pose_at(-1.0f), at(100), why);
      ring.tick(at(110), RingMotion::Animated);
      ring.tick(at(120), RingMotion::Animated);
      ring.on_page_connected("c1", at(200));
      ring.pop_out(1, "c2", "http://127.0.0.1:1/imu", "m", topics_placement(), pose_at(-1.5f),
        at(300), why);
      ring.tick(at(310), RingMotion::Animated);
      ring.tick(at(2000), RingMotion::Animated);
      return ring.counters();
    };
  const auto buffered = run(WebPanelUpdate::Buffer);
  const auto in_place = run(WebPanelUpdate::InPlace);
  EXPECT_EQ(buffered.swaps, in_place.swaps);
  EXPECT_EQ(buffered.timeouts, in_place.timeouts);
  EXPECT_EQ(buffered.swaps, 1u);
  EXPECT_EQ(buffered.timeouts, 1u);
  EXPECT_EQ(buffered.made, 3u) << "two used and one spare ahead";
  EXPECT_EQ(in_place.made, 2u) << "only what the pop-outs needed";
}

// ----- the place of a pop-out ---------------------------------------------------------------

namespace
{

/// An InPlace ring (a panel is made at the press) over the Topics panel at x = 0, 0.55 m wide:
/// a step is 0.60 m.
struct PlaceRig
{
  FakeFactory factory;
  ArPopoutRing ring;
  long long clock_ms = 0;

  PlaceRig()
  : ring(factory, config(WebPanelUpdate::InPlace))
  {
    ring.set_topics_placement(topics_placement());
  }

  PopOutResult pop(int slot, const std::string & cid, bool restore = false)
  {
    std::string why;
    clock_ms += 100;
    const PopOutResult result = ring.pop_out(
      slot, cid, kTopicUrl, "n", topics_placement(), std::nullopt, at(clock_ms), why, restore);
    ring.tick(at(clock_ms + 10), RingMotion::Animated);
    ring.on_page_connected(cid, at(clock_ms + 20));
    run_motion();
    return result;
  }

  void back(const std::string & cid)
  {
    clock_ms += 100;
    ring.back(cid, pose_at(0.0f), at(clock_ms));
    run_motion();
  }

  void run_motion()
  {
    for (int i = 1; i <= 6; ++i) {
      ring.tick(at(clock_ms + 50 * i), RingMotion::Animated);
    }
    clock_ms += 400;
  }

  float x_of(int slot) { return factory.made.at(static_cast<std::size_t>(slot))->placed_x.back(); }
  QarPose pose_of(int slot)
  {
    return factory.made.at(static_cast<std::size_t>(slot))->placed.back();
  }
};

}  // namespace

TEST(ArPopoutRing, APopOutStandsLeftOfTheLeftMostOneAndTheLineSaysWhere)
{
  PlaceRig rig;
  ASSERT_EQ(rig.pop(0, "c1"), PopOutResult::Started);
  ASSERT_EQ(rig.pop(1, "c2"), PopOutResult::Started);
  EXPECT_NEAR(rig.x_of(0), 0.60f, 1e-5f) << "directly left of the Topics panel";
  EXPECT_NEAR(rig.x_of(1), 1.20f, 1e-5f) << "one more step left";
  const std::string log = joined(rig.ring.take_log());
  EXPECT_NE(
    log.find("AR POP-OUT: c1 place step 1 left = +X (0.60, 1.50, -1.00)"), std::string::npos)
    << log;
  EXPECT_NE(
    log.find("AR POP-OUT: c2 place step 2 left = +X (1.20, 1.50, -1.00)"), std::string::npos)
    << log;

  // The first one returns: the next goes left of the left-most that is still on show, not into
  // the hole.
  rig.back("c1");
  ASSERT_EQ(rig.pop(0, "c3"), PopOutResult::Started);
  EXPECT_NEAR(rig.x_of(0), 1.80f, 1e-5f);
  EXPECT_NE(joined(rig.ring.take_log()).find("c3 place step 3"), std::string::npos);
}

namespace
{

double distance_xz(const QarVector3 & a, const QarVector3 & b)
{
  const double dx = static_cast<double>(a.x) - b.x;
  const double dz = static_cast<double>(a.z) - b.z;
  return std::sqrt(dx * dx + dz * dz);
}

double distance_3d(const QarVector3 & a, const QarVector3 & b)
{
  const double dy = static_cast<double>(a.y) - b.y;
  const double dxz = distance_xz(a, b);
  return std::sqrt(dxz * dxz + dy * dy);
}

/// Degrees to the head's left of the Topics panel, round the head, at which a panel stands.
double left_of_topics(const QarVector3 & head, const QarVector3 & at)
{
  return qar_rviz_streaming::left_angle_deg(head, topics_placement().pose.position, at);
}

/// The cosine of the angle between the front normal of a pose (-Z in its own space) and the
/// horizontal direction from it to the head. For a turn about +Y by yaw the normal is
/// (-sin yaw, -cos yaw).
double facing(const QarPose & pose, const QarVector3 & head)
{
  const double yaw = qar_rviz_streaming::yaw_degrees(pose) * 3.14159265358979323846 / 180.0;
  const double nx = -std::sin(yaw);
  const double nz = -std::cos(yaw);
  const double dx = static_cast<double>(head.x) - pose.position.x;
  const double dz = static_cast<double>(head.z) - pose.position.z;
  return (nx * dx + nz * dz) / std::sqrt(dx * dx + dz * dz);
}

}  // namespace

TEST(ArPopoutRing, WithAHeadAPopOutStandsLeftOfTheTopicsPanelAsThatHeadSeesItAndFacesIt)
{
  const QarVector3 behind{0.0f, 1.6f, 2.0f};    // looks towards -Z at the panel
  PlaceRig a;
  a.ring.set_viewer(behind);
  ASSERT_EQ(a.pop(0, "c1"), PopOutResult::Started);
  const QarPose pose = a.pose_of(0);
  EXPECT_LT(pose.position.x, -0.5f) << "a head at +Z has -X on its left";
  EXPECT_GT(left_of_topics(behind, pose.position), 10.0);
  EXPECT_NEAR(distance_xz(pose.position, behind), 3.0, 1e-3) << "on the circle round the head";
  EXPECT_FLOAT_EQ(pose.position.y, 1.5f) << "level with the Topics panel";
  EXPECT_NEAR(facing(pose, behind), 1.0, 1e-4);
  const std::string log = joined(a.ring.take_log());
  EXPECT_NE(log.find("AR POP-OUT: c1 for the viewer left of 'topics' ("), std::string::npos) << log;
  EXPECT_NE(log.find(") yaw "), std::string::npos) << log;
  EXPECT_EQ(log.find("place step"), std::string::npos) << "no step of the plane any more";

  const QarVector3 front{0.0f, 1.6f, -4.0f};    // on the far side, looks towards +Z
  PlaceRig b;
  b.ring.set_viewer(front);
  ASSERT_EQ(b.pop(0, "c1"), PopOutResult::Started);
  EXPECT_GT(b.pose_of(0).position.x, 0.5f) << "the same panel's left is +X for the other head";
  EXPECT_GT(left_of_topics(front, b.pose_of(0).position), 10.0);
  EXPECT_NEAR(facing(b.pose_of(0), front), 1.0, 1e-4);
}

TEST(ArPopoutRing, TheNextPopOutStandsLeftOfTheLeftMostOneForTheSamePresser)
{
  const QarVector3 head{0.0f, 1.6f, 2.0f};
  PlaceRig rig;
  rig.ring.set_presser(head, "peer 1f3a (gesture)");
  ASSERT_EQ(rig.pop(0, "c1"), PopOutResult::Started);
  ASSERT_EQ(rig.pop(1, "c2"), PopOutResult::Started);
  ASSERT_EQ(rig.pop(2, "c3"), PopOutResult::Started);
  const double first = left_of_topics(head, rig.pose_of(0).position);
  const double second = left_of_topics(head, rig.pose_of(1).position);
  const double third = left_of_topics(head, rig.pose_of(2).position);
  EXPECT_GT(second, first + 10.0);
  EXPECT_GT(third, second + 10.0);
  // The panels do not overlap: each is a width and a gap from the one before it.
  EXPECT_GT(distance_xz(rig.pose_of(1).position, rig.pose_of(0).position), 0.58);
  EXPECT_GT(distance_xz(rig.pose_of(2).position, rig.pose_of(1).position), 0.58);
  EXPECT_NEAR(distance_xz(rig.pose_of(2).position, head), 3.0, 1e-3);
  EXPECT_NEAR(facing(rig.pose_of(2), head), 1.0, 1e-4);
  const std::string log = joined(rig.ring.take_log());
  EXPECT_NE(log.find("AR POP-OUT: c1 for peer 1f3a (gesture) left of 'topics' ("),
    std::string::npos) << log;
  EXPECT_NE(log.find("AR POP-OUT: c2 for peer 1f3a (gesture) left of 'topics-ring:1' ("),
    std::string::npos) << log;
  EXPECT_NE(log.find("AR POP-OUT: c3 for peer 1f3a (gesture) left of 'topics-ring:2' ("),
    std::string::npos) << log;
}

TEST(ArPopoutRing, AnotherHeadMirrorsTheSideAndTakesTheTopicsPanelWhenTheOthersAreOnItsRight)
{
  PlaceRig rig;
  rig.ring.set_presser(QarVector3{0.0f, 1.6f, 2.0f}, "peer a (gaze)");
  ASSERT_EQ(rig.pop(0, "c1"), PopOutResult::Started);
  ASSERT_LT(rig.pose_of(0).position.x, 0.0f);
  // The person on the far side presses next: the first pop-out is on THEIR right of the Topics
  // panel, so the Topics panel is the left-most and the new one goes to +X.
  const QarVector3 other{0.0f, 1.6f, -4.0f};
  rig.ring.set_presser(other, "peer b (nearest)");
  ASSERT_EQ(rig.pop(1, "c2"), PopOutResult::Started);
  EXPECT_GT(rig.pose_of(1).position.x, 0.0f);
  EXPECT_GT(left_of_topics(other, rig.pose_of(1).position), 10.0);
  EXPECT_NEAR(facing(rig.pose_of(1), other), 1.0, 1e-4);
  const std::string log = joined(rig.ring.take_log());
  EXPECT_NE(log.find("AR POP-OUT: c2 for peer b (nearest) left of 'topics' ("),
    std::string::npos) << log;
}

TEST(ArPopoutRing, ASavedPlaceWinsOverTheHead)
{
  PlaceRig rig;
  rig.ring.set_viewer(QarVector3{0.0f, 1.6f, 2.0f});
  std::string why;
  rig.clock_ms += 100;
  ASSERT_EQ(
    rig.ring.pop_out(
      0, "c1", kTopicUrl, "n", topics_placement(), pose_at(-2.5f), at(rig.clock_ms), why),
    PopOutResult::Started);
  rig.ring.tick(at(rig.clock_ms + 10), RingMotion::Animated);
  rig.ring.on_page_connected("c1", at(rig.clock_ms + 20));
  rig.run_motion();
  EXPECT_NEAR(rig.x_of(0), -2.5f, 1e-5f);
  EXPECT_NE(joined(rig.ring.take_log()).find("AR POP-OUT: c1 place saved"), std::string::npos);
  // A pop-out with a saved place is a reference like any other, at its saved place.
  ASSERT_EQ(rig.pop(1, "c2"), PopOutResult::Started);
  EXPECT_GT(distance_xz(rig.pose_of(1).position, pose_at(-2.5f).position), 0.58);
}

TEST(ArPopoutRing, APanelThatThePersonMovedIsTheReferenceAtWhereTheHubSaysItIs)
{
  const QarVector3 head{0.0f, 1.6f, 2.0f};
  PlaceRig rig;
  rig.ring.set_viewer(head);
  ASSERT_EQ(rig.pop(0, "c1"), PopOutResult::Started);
  // The person pulled c1 far to the left and turned it round.
  QarPose moved = rig.pose_of(0);
  moved.position.x = -2.4f;
  moved.position.z = -0.5f;
  rig.ring.note_pose_read(0, moved);
  ASSERT_EQ(rig.pop(1, "c2"), PopOutResult::Started);
  const QarPose second = rig.pose_of(1);
  EXPECT_NEAR(distance_xz(second.position, moved.position), 0.6, 0.02)
    << "a width and a gap from where c1 is, not from where it was put";
  EXPECT_GT(left_of_topics(head, second.position), left_of_topics(head, moved.position));
  EXPECT_NEAR(distance_xz(second.position, head), distance_xz(moved.position, head), 1e-3);

  // A slot that does not exist is ignored.
  rig.ring.note_pose_read(-1, moved);
  rig.ring.note_pose_read(9, moved);
}

TEST(ArPopoutRing, TheTopicsPanelThatThePersonMovedIsTheFirstReference)
{
  const QarVector3 head{0.0f, 1.6f, 2.0f};
  PlaceRig rig;
  rig.ring.set_viewer(head);
  qar_ar_core::UrlPanelPlacement moved = topics_placement();
  moved.pose.position = QarVector3{1.5f, 1.2f, -0.2f};
  rig.ring.set_topics_placement(moved);
  ASSERT_EQ(rig.pop(0, "c1"), PopOutResult::Started);
  const QarPose pose = rig.pose_of(0);
  EXPECT_NEAR(distance_xz(pose.position, moved.pose.position), 0.6, 0.02);
  EXPECT_FLOAT_EQ(pose.position.y, 1.2f) << "level with the panel it stands beside";
  EXPECT_GT(
    qar_rviz_streaming::left_angle_deg(head, moved.pose.position, pose.position), 5.0);
}

TEST(ArPopoutRing, APopOutThatWentBackIsNoReferenceAndTheSlotIsFree)
{
  const QarVector3 head{0.0f, 1.6f, 2.0f};
  PlaceRig rig;
  rig.ring.set_viewer(head);
  ASSERT_EQ(rig.pop(0, "c1"), PopOutResult::Started);
  const QarPose first = rig.pose_of(0);
  rig.back("c1");
  ASSERT_EQ(rig.pop(1, "c2"), PopOutResult::Started);
  EXPECT_NEAR(rig.pose_of(1).position.x, first.position.x, 1e-4f)
    << "left of the Topics panel again, the place c1 had";
  EXPECT_NEAR(rig.pose_of(1).position.z, first.position.z, 1e-4f);
  EXPECT_NE(joined(rig.ring.take_log()).find("c2 for the viewer left of 'topics'"),
    std::string::npos);
}

TEST(ArPopoutRing, WithoutAHeadThePopOutsStayInThePlaneOfTheTopicsPanel)
{
  PlaceRig rig;
  rig.ring.set_viewer(std::nullopt);
  ASSERT_EQ(rig.pop(0, "c1"), PopOutResult::Started);
  EXPECT_NEAR(rig.x_of(0), 0.60f, 1e-5f);
  // A head that is on the vertical axis of the Topics panel has no circle: the plane is used.
  PlaceRig on_axis;
  on_axis.ring.set_viewer(QarVector3{0.0f, 1.6f, -1.0f});
  ASSERT_EQ(on_axis.pop(0, "c1"), PopOutResult::Started);
  EXPECT_NE(joined(on_axis.ring.take_log()).find("c1 place step 1 left"), std::string::npos);
}

TEST(ArPopoutRing, TheFramesPolicyMakesTheRingAsTheBufferDoes)
{
  WithSpare w(WebPanelUpdate::Frames);
  EXPECT_EQ(w.ring.state(0), RingSlotState::Spare) << "a spare was made ahead and kept hidden";
  EXPECT_TRUE(w.ring.slot_ready(0));
  std::string why;
  ASSERT_EQ(w.pop(0, "c1", 100, why), PopOutResult::Started);
  EXPECT_EQ(w.panel(0).navigates_while_visible, 0);
  EXPECT_TRUE(w.panel(0).has_prefix("navigate " + std::string(kTopicUrl)));
}

TEST(ArPopoutRing, BeyondTheLastStepTheFirstFreeStepFromTheTopicsPanelIsTaken)
{
  PlaceRig rig;
  ASSERT_EQ(rig.pop(0, "c1"), PopOutResult::Started);
  ASSERT_EQ(rig.pop(1, "c2"), PopOutResult::Started);
  ASSERT_EQ(rig.pop(2, "c3"), PopOutResult::Started);
  ASSERT_EQ(rig.pop(3, "c4"), PopOutResult::Started);
  EXPECT_NEAR(rig.x_of(3), 2.40f, 1e-5f);
  rig.back("c1");
  rig.back("c3");
  ASSERT_EQ(rig.pop(0, "c5"), PopOutResult::Started);
  EXPECT_NEAR(rig.x_of(0), 3.00f, 1e-5f) << "left of the left-most one on show: step 5";
  // Steps 6 .. 12 follow; the pop-out after step 12 fills the first free step.
  for (int slot = 4; slot < 11; ++slot) {
    ASSERT_EQ(rig.pop(slot, "d" + std::to_string(slot)), PopOutResult::Started) << slot;
  }
  EXPECT_NEAR(rig.x_of(4), 3.60f, 1e-5f) << "step 6";
  EXPECT_NEAR(rig.x_of(10), 7.20f, 1e-5f) << "step 12";
  ASSERT_EQ(rig.pop(11, "d11"), PopOutResult::Started);
  EXPECT_NEAR(rig.x_of(11), 0.60f, 1e-5f) << "step 12 is taken: the first free one, step 1";
}

TEST(ArPopoutRing, ASavedPlaceIsKeptAndDoesNotTakeAStep)
{
  PlaceRig rig;
  std::string why;
  ASSERT_EQ(rig.ring.pop_out(0, "c1", kTopicUrl, "n", topics_placement(), pose_at(-1.0f),
      at(100), why), PopOutResult::Started);
  rig.ring.tick(at(110), RingMotion::Animated);
  rig.ring.on_page_connected("c1", at(120));
  for (int i = 1; i <= 6; ++i) {
    rig.ring.tick(at(120 + 50 * i), RingMotion::Animated);
  }
  EXPECT_NEAR(rig.x_of(0), -1.0f, 1e-5f);
  EXPECT_NE(joined(rig.ring.take_log()).find("AR POP-OUT: c1 place saved (-1.00, 1.50, -1.00)"),
    std::string::npos);
  rig.clock_ms = 1000;
  ASSERT_EQ(rig.pop(1, "c2"), PopOutResult::Started);
  EXPECT_NEAR(rig.x_of(1), 0.60f, 1e-5f) << "the saved place holds no step";
}

TEST(ArPopoutRing, ARestoreWithoutASavedPlaceAppearsAtItsPlaceAtOnce)
{
  PlaceRig rig;
  ASSERT_EQ(rig.pop(0, "c1", true), PopOutResult::Started);
  const FakeAdapter & panel = *rig.factory.made.at(0);
  ASSERT_FALSE(rig.factory.descs.empty());
  EXPECT_NEAR(rig.factory.descs[0].placement.pose.position.x, 0.60f, 1e-5f)
    << "made where it belongs";
  EXPECT_NEAR(rig.x_of(0), 0.60f, 1e-5f);
  EXPECT_EQ(panel.state, QAR_GUI_PANEL_STATE_VISIBLE);
}

TEST(ArPopoutRing, ABufferedRestoreSendsItsPlaceAsTheFirstPose)
{
  WithSpare w;
  std::string why;
  ASSERT_EQ(w.ring.pop_out(0, "c1", kTopicUrl, "n", topics_placement(), std::nullopt, at(100), why,
      true), PopOutResult::Started);
  w.ring.on_page_connected("c1", at(150));
  ASSERT_FALSE(w.panel(0).placed_x.empty());
  EXPECT_NEAR(w.panel(0).placed_x.front(), 0.60f, 1e-5f) << "no slide out of the Topics panel";
  EXPECT_NEAR(w.panel(0).placed_x.back(), 0.60f, 1e-5f);
}

// ----- a ring that grows, and places that are reserved at the press -------------------------

namespace
{

/// A Buffer ring with a head, as the host sets it up: the Topics panel at x = 0, the head 3 m in
/// front of it. Panels complete at once; @ref settle lets the ring make the next spare.
struct GrowRig
{
  FakeFactory factory;
  ArPopoutRing ring;
  long long clock_ms = 0;
  std::string why;

  explicit GrowRig(bool with_head = true, WebPanelUpdate policy = WebPanelUpdate::Buffer)
  : ring(factory, config(policy))
  {
    ring.set_topics_placement(topics_placement());
    ring.set_spare_url("http://127.0.0.1:1/spare");
    if (with_head) {
      ring.set_presser(QarVector3{0.0f, 1.6f, 2.0f}, "peer a (gesture)");
    }
    ring.want_spare(at(0));
    settle();
  }

  /// Two ticks 10 ms apart: the next spare is made and its Create result is in.
  void settle()
  {
    clock_ms += 10;
    ring.tick(at(clock_ms), RingMotion::Animated);
    clock_ms += 10;
    ring.tick(at(clock_ms), RingMotion::Animated);
  }

  PopOutResult pop(int slot, const std::string & cid, const std::optional<QarPose> & saved = {})
  {
    clock_ms += 10;
    return ring.pop_out(
      slot, cid, kTopicUrl, "n", topics_placement(), saved, at(clock_ms), why);
  }

  /// The page of @p cid connects and the motion runs to its end.
  void show(const std::string & cid)
  {
    ring.on_page_connected(cid, at(clock_ms));
    for (int i = 1; i <= 6; ++i) {
      clock_ms += 50;
      ring.tick(at(clock_ms), RingMotion::Animated);
    }
  }

  QarPose reserved(const std::string & cid)
  {
    const std::optional<QarPose> place = ring.reserved_place(cid);
    EXPECT_TRUE(place.has_value()) << cid;
    return place.value_or(QarPose{});
  }
};

}  // namespace

TEST(ArPopoutRing, FourPressesWithinOneHundredMillisecondsGetFourDistinctPlacesInOrder)
{
  const QarVector3 head{0.0f, 1.6f, 2.0f};
  GrowRig rig;
  const std::vector<std::string> ids{"c1", "c2", "c3", "c4"};
  // The presses come before any of the panels is on show: each one reserves at the press.
  for (std::size_t i = 0; i < ids.size(); ++i) {
    const long long ms = rig.clock_ms + 25 * static_cast<long long>(i);
    ASSERT_TRUE(rig.ring.reserve_place(ids[i], std::nullopt, at(ms)));
  }
  EXPECT_EQ(rig.ring.reserved_count(), 4u);
  double previous = 0.0;
  for (const std::string & cid : ids) {
    const QarPose place = rig.reserved(cid);
    const double angle = qar_rviz_streaming::left_angle_deg(
      head, topics_placement().pose.position, place.position);
    EXPECT_GT(angle, previous + 10.0) << cid << ": left of the one before";
    previous = angle;
  }
  for (std::size_t i = 0; i < ids.size(); ++i) {
    for (std::size_t j = i + 1; j < ids.size(); ++j) {
      EXPECT_GT(distance_xz(rig.reserved(ids[i]).position, rig.reserved(ids[j]).position), 0.58);
    }
  }
  // The panels then take the topics one after the other, each at the place it reserved.
  std::vector<QarPose> reserved;
  for (const std::string & cid : ids) {
    reserved.push_back(rig.reserved(cid));
  }
  for (std::size_t i = 0; i < ids.size(); ++i) {
    ASSERT_EQ(rig.pop(static_cast<int>(i), ids[i]), PopOutResult::Started) << rig.why;
    rig.show(ids[i]);
    EXPECT_NEAR(rig.factory.made.at(i)->placed.back().position.x, reserved[i].position.x, 1e-4f)
      << ids[i];
  }
  EXPECT_EQ(rig.ring.reserved_count(), 0u) << "a started pop-out holds no reservation";
}

namespace
{

/// A head that stands 0.9 m from the Topics panel: every pop-out is about 40 degrees round it
/// from the one before, so the sixth is beyond the half turn from the Topics panel.
const QarVector3 kCloseHead{0.0f, 1.6f, -0.1f};

/// The turn from @p from to @p to round the head, to its left, in 0 .. 360 degrees.
double turn_left_deg(const QarVector3 & head, const QarVector3 & from, const QarVector3 & to)
{
  double angle = qar_rviz_streaming::left_angle_deg(head, from, to);
  while (angle < 0.0) {
    angle += 360.0;
  }
  return angle;
}

}  // namespace

TEST(ArPopoutRing, PressesPastTheHalfTurnRoundTheHeadStillStandLeftOfTheOneBefore)
{
  GrowRig rig;
  rig.ring.set_presser(kCloseHead, "peer a (gesture)");
  const std::vector<std::string> ids{"c1", "c2", "c3", "c4", "c5", "tf", "c7"};
  for (std::size_t i = 0; i < ids.size(); ++i) {
    const long long ms = 100 + 25 * static_cast<long long>(i);
    ASSERT_TRUE(rig.ring.reserve_place(ids[i], std::nullopt, at(ms)));
  }
  const QarVector3 topics = topics_placement().pose.position;
  for (std::size_t i = 1; i < ids.size(); ++i) {
    const double step = turn_left_deg(
      kCloseHead, rig.reserved(ids[i - 1]).position, rig.reserved(ids[i]).position);
    EXPECT_GT(step, 10.0) << ids[i] << ": left of " << ids[i - 1];
    EXPECT_LT(step, 120.0) << ids[i] << ": the next step, not a jump round the head";
  }
  // The sixth stands more than half a turn from the Topics panel: it is the case of the log.
  EXPECT_GT(turn_left_deg(kCloseHead, topics, rig.reserved("tf").position), 180.0);
  for (std::size_t i = 0; i < ids.size(); ++i) {
    for (std::size_t j = i + 1; j < ids.size(); ++j) {
      EXPECT_GT(distance_xz(rig.reserved(ids[i]).position, rig.reserved(ids[j]).position), 0.58)
        << ids[i] << " and " << ids[j] << " are on one place";
    }
  }
}

TEST(ArPopoutRing, ABurstOfSixPopOutsGivesTheSixthItsOwnPlaceWhenEachPanelIsOnShow)
{
  // The panels of the six presses are started one by one, as the host does: the sixth press finds
  // five panels that are on show or loading, the first of them beyond the half turn.
  GrowRig rig;
  rig.ring.set_presser(kCloseHead, "peer a (gesture)");
  const std::vector<std::string> ids{"c5", "c4", "c3", "c2", "c1", "tf"};
  std::vector<QarPose> places;
  for (std::size_t i = 0; i < ids.size(); ++i) {
    ASSERT_TRUE(rig.ring.reserve_place(ids[i], std::nullopt, at(rig.clock_ms)));
    places.push_back(rig.reserved(ids[i]));
    ASSERT_EQ(rig.pop(static_cast<int>(i), ids[i]), PopOutResult::Started) << ids[i] << rig.why;
    rig.settle();
  }
  for (std::size_t i = 0; i < ids.size(); ++i) {
    for (std::size_t j = i + 1; j < ids.size(); ++j) {
      EXPECT_GT(distance_xz(places[i].position, places[j].position), 0.58)
        << ids[i] << " and " << ids[j] << " are on one place";
    }
  }
}

TEST(ArPopoutRing, FourPressesWithoutAHeadTakeFourStepsOfThePlaneOfTheTopicsPanel)
{
  GrowRig rig(false);
  for (int i = 1; i <= 4; ++i) {
    ASSERT_TRUE(rig.ring.reserve_place("c" + std::to_string(i), std::nullopt, at(1000 + 20 * i)));
  }
  for (int i = 1; i <= 4; ++i) {
    EXPECT_NEAR(rig.reserved("c" + std::to_string(i)).position.x, 0.60f * i, 1e-4f) << i;
  }
}

TEST(ArPopoutRing, APressThatWaitsForItsPanelKeepsItsPlaceAndTheNextOneStandsBesideIt)
{
  // No spare yet: both presses answer NotReady, and still the second is placed beside the first.
  FakeFactory factory;
  ArPopoutRing ring(factory, config());
  ring.set_topics_placement(topics_placement());
  ring.set_spare_url("http://127.0.0.1:1/spare");
  std::string why;
  const auto press = [&](int slot, const std::string & cid, long long ms) {
      return ring.pop_out(
        slot, cid, kTopicUrl, "n", topics_placement(), std::nullopt, at(ms), why);
    };
  EXPECT_EQ(press(0, "c1", 0), PopOutResult::NotReady);
  EXPECT_EQ(press(1, "c2", 30), PopOutResult::NotReady);
  EXPECT_EQ(press(2, "c3", 60), PopOutResult::NotReady);
  ASSERT_TRUE(ring.reserved_place("c1").has_value());
  ASSERT_TRUE(ring.reserved_place("c2").has_value());
  ASSERT_TRUE(ring.reserved_place("c3").has_value());
  EXPECT_NEAR(ring.reserved_place("c1")->position.x, 0.60f, 1e-4f);
  EXPECT_NEAR(ring.reserved_place("c2")->position.x, 1.20f, 1e-4f);
  EXPECT_NEAR(ring.reserved_place("c3")->position.x, 1.80f, 1e-4f);
  // Asking again changes nothing.
  EXPECT_EQ(press(0, "c1", 90), PopOutResult::NotReady);
  EXPECT_NEAR(ring.reserved_place("c1")->position.x, 0.60f, 1e-4f);
  EXPECT_EQ(ring.reserved_count(), 3u);
}

TEST(ArPopoutRing, ACancelledOrFailedPopOutFreesItsReservationAndItsPlace)
{
  GrowRig rig(false);
  const Clock::time_point t = at(1000);
  ASSERT_TRUE(rig.ring.reserve_place("c1", std::nullopt, t));
  ASSERT_TRUE(rig.ring.reserve_place("c2", std::nullopt, t));
  ASSERT_TRUE(rig.ring.reserve_place("c3", std::nullopt, t));
  EXPECT_NEAR(rig.reserved("c3").position.x, 1.80f, 1e-4f);
  // Cancelled by the host.
  rig.ring.cancel_reservation("c1");
  EXPECT_EQ(rig.ring.reserved_count(), 2u);
  EXPECT_FALSE(rig.ring.reserved_place("c1").has_value());
  ASSERT_TRUE(rig.ring.reserve_place("c4", std::nullopt, t));
  EXPECT_NEAR(rig.reserved("c4").position.x, 2.40f, 1e-4f) << "left of the left-most reserved one";
  // Removed or returned topics free theirs.
  rig.ring.remove("c2", t);
  EXPECT_FALSE(rig.ring.reserved_place("c2").has_value());
  rig.ring.back("c3", pose_at(0.0f), t);
  EXPECT_FALSE(rig.ring.reserved_place("c3").has_value());
  EXPECT_EQ(rig.ring.reserved_count(), 1u);
  // The left-most one is given up: its step is the next one's.
  rig.ring.cancel_reservation("c4");
  ASSERT_TRUE(rig.ring.reserve_place("c5", std::nullopt, t));
  EXPECT_NEAR(rig.reserved("c5").position.x, 0.60f, 1e-4f) << "the freed step is taken again";
  // A pop-out that is refused (here: a press on a panel that never gets made) frees its place.
  FakeFactory factory;
  RingConfig cfg = config();
  ArPopoutRing ring(factory, cfg);
  ring.set_topics_placement(topics_placement());
  std::string why;
  const auto press = [&](long long ms) {
      return ring.pop_out(
        0, "c9", kTopicUrl, "n", topics_placement(), std::nullopt, at(ms), why);
    };
  EXPECT_EQ(press(0), PopOutResult::NotReady);
  EXPECT_EQ(ring.reserved_count(), 1u);
  EXPECT_EQ(press(1000), PopOutResult::NotReady);
  EXPECT_EQ(press(3100), PopOutResult::Refused);
  EXPECT_EQ(why, qar_rviz_streaming::kRefusalPopOutNotReady);
  EXPECT_EQ(ring.reserved_count(), 0u);
  // A topic without an id cannot be reserved.
  EXPECT_FALSE(rig.ring.reserve_place("", std::nullopt, t));
}

TEST(ArPopoutRing, AReservationNobodyAsksAboutIsGivenUpAfterItsTimeToLive)
{
  FakeFactory factory;
  RingConfig cfg = config();
  cfg.reservation_ttl = milliseconds(2000);
  ArPopoutRing ring(factory, cfg);
  ring.set_topics_placement(topics_placement());
  ASSERT_TRUE(ring.reserve_place("c1", std::nullopt, at(0)));
  ring.tick(at(1500), RingMotion::Animated);
  EXPECT_EQ(ring.reserved_count(), 1u);
  // Another call for the topic keeps it alive and changes nothing.
  const double x = ring.reserved_place("c1")->position.x;
  ASSERT_TRUE(ring.reserve_place("c1", std::nullopt, at(1900)));
  EXPECT_EQ(ring.reserved_place("c1")->position.x, static_cast<float>(x));
  ring.tick(at(3000), RingMotion::Animated);
  EXPECT_EQ(ring.reserved_count(), 1u);
  ring.tick(at(3950), RingMotion::Animated);
  EXPECT_EQ(ring.reserved_count(), 0u);
  ASSERT_TRUE(ring.reserve_place("c2", std::nullopt, at(4000)));
  ring.detach_all();
  EXPECT_EQ(ring.reserved_count(), 0u);
}

TEST(ArPopoutRing, ASavedPlaceIsReservedAsItIsAndTheOthersStandBesideIt)
{
  GrowRig rig;
  ASSERT_TRUE(rig.ring.reserve_place("c1", pose_at(-1.5f), at(rig.clock_ms)));
  EXPECT_NEAR(rig.reserved("c1").position.x, -1.5f, 1e-5f);
  // The head sees -X on its left: the saved place is further left than the Topics panel.
  ASSERT_TRUE(rig.ring.reserve_place("c2", std::nullopt, at(rig.clock_ms)));
  const QarVector3 head{0.0f, 1.6f, 2.0f};
  EXPECT_GT(
    qar_rviz_streaming::left_angle_deg(
      head, topics_placement().pose.position, rig.reserved("c2").position),
    qar_rviz_streaming::left_angle_deg(
      head, topics_placement().pose.position, rig.reserved("c1").position) + 5.0);
  // pop_out takes the saved place of its call over the reservation.
  EXPECT_EQ(rig.pop(0, "c1", pose_at(-1.0f)), PopOutResult::Started) << rig.why;
  rig.show("c1");
  EXPECT_NEAR(rig.factory.made.at(0)->placed.back().position.x, -1.0f, 1e-5f);
}

TEST(ArPopoutRing, TheRingGrowsOnDemandUpToTheTabLimitWithOneHiddenSpareAhead)
{
  GrowRig rig(false);
  ASSERT_EQ(qar_rviz_streaming::kRingPanels, 12);
  EXPECT_EQ(rig.factory.descs.size(), 1u) << "one spare, made before the first press";
  for (int i = 0; i < qar_rviz_streaming::kRingPanels; ++i) {
    ASSERT_EQ(rig.ring.state(i), RingSlotState::Spare) << "a spare is ready for pop-out " << i + 1;
    const std::size_t made_before = rig.factory.descs.size();
    ASSERT_EQ(rig.pop(i, "c" + std::to_string(i + 1)), PopOutResult::Started) << rig.why;
    EXPECT_EQ(rig.factory.descs.size(), made_before) << "nothing is made at the press";
    rig.settle();
    const std::size_t expected = static_cast<std::size_t>(std::min(i + 2, 12));
    EXPECT_EQ(rig.factory.descs.size(), expected) << "after pop-out " << i + 1;
  }
  EXPECT_EQ(rig.ring.in_use(), 12u);
  rig.settle();
  EXPECT_EQ(rig.factory.descs.size(), 12u) << "no thirteenth panel";
  for (std::size_t i = 0; i < rig.factory.descs.size(); ++i) {
    EXPECT_TRUE(rig.factory.descs[i].start_hidden) << i;
    EXPECT_EQ(rig.factory.descs[i].common_name, "topics-ring:" + std::to_string(i + 1)) << i;
  }
  EXPECT_EQ(rig.factory.violations(), 0);
  EXPECT_EQ(rig.pop(qar_rviz_streaming::kRingPanels, "c13"), PopOutResult::Refused);
  EXPECT_EQ(rig.why, "no such pop-out panel");
  EXPECT_EQ(rig.ring.pick_slot(), -1) << "every slot holds a topic";
  EXPECT_EQ(rig.ring.slot_of("c12"), 11);
  // A panel that went back is a spare again and is the next one chosen.
  rig.ring.back("c5", pose_at(0.0f), at(rig.clock_ms + 100));
  for (int i = 1; i <= 8; ++i) {
    rig.ring.tick(at(rig.clock_ms + 100 + 50 * i), RingMotion::Animated);
  }
  EXPECT_EQ(rig.ring.state(4), RingSlotState::Spare);
  EXPECT_EQ(rig.ring.pick_slot(), 4);
  EXPECT_EQ(rig.factory.descs.size(), 12u) << "the freed panel is reused, nothing new is made";
}

TEST(ArPopoutRing, PickSlotTakesTheLowestSpareThenTheLowestFreeSlotAndHonoursTheStateTest)
{
  GrowRig rig(false);
  EXPECT_EQ(rig.ring.pick_slot(), 0);
  ASSERT_EQ(rig.pop(0, "c1"), PopOutResult::Started);
  EXPECT_EQ(rig.ring.pick_slot(), 1) << "slot 0 holds a topic; the next spare is still to be made";
  rig.settle();
  EXPECT_EQ(rig.ring.pick_slot(), 1);
  // The state says slot 1 is taken by a tab (e.g. a restore waits for it): the next free slot,
  // which has no panel yet.
  const auto not_one = [](int slot) {return slot != 1;};
  EXPECT_EQ(rig.ring.pick_slot(not_one), 2);
  // A later spare is preferred to a slot without a panel.
  ASSERT_EQ(rig.pop(1, "c2"), PopOutResult::Started);
  rig.settle();
  ASSERT_EQ(rig.ring.state(2), RingSlotState::Spare);
  rig.ring.back("c1", pose_at(0.0f), at(rig.clock_ms + 100));
  for (int i = 1; i <= 8; ++i) {
    rig.ring.tick(at(rig.clock_ms + 100 + 50 * i), RingMotion::Animated);
  }
  EXPECT_EQ(rig.ring.pick_slot(), 0) << "the lowest spare";
  EXPECT_EQ(rig.ring.pick_slot([](int slot) {return slot != 0;}), 2) << "the next spare";
  // InPlace makes nothing ahead: the lowest free slot.
  GrowRig in_place(false, WebPanelUpdate::InPlace);
  EXPECT_EQ(in_place.ring.pick_slot(), 0);
}

// ----- a press waits from the moment the Create of its panel is asked ------------------------

TEST(ArPopoutRing, AFourPressBurstPopsOutAllFourWhenEveryCreateTakesElevenHundredMilliseconds)
{
  SlowRing w;
  const std::size_t presses = 4;
  std::vector<long long> born;       // when each panel was made
  std::vector<long long> started(presses, -1);
  std::vector<int> refused(presses, 0);
  for (long long ms = 0; ms <= 9000; ms += 50) {
    // The host asks again at every tick for the presses that wait.
    for (std::size_t i = 0; i < presses; ++i) {
      if (started[i] >= 0 || refused[i] != 0) {
        continue;
      }
      const PopOutResult result = w.press(static_cast<int>(i), "c" + std::to_string(i + 1), ms);
      if (result == PopOutResult::Started) {
        started[i] = ms;
      } else if (result == PopOutResult::Refused) {
        refused[i] = 1;
      }
    }
    w.ring.tick(at(ms), RingMotion::Animated);
    while (born.size() < w.factory.made.size()) {
      born.push_back(ms);
    }
    for (std::size_t i = 0; i < born.size(); ++i) {
      if (ms >= born[i] + 1100) {
        w.factory.made[i]->complete_create = true;
      }
    }
  }
  for (std::size_t i = 0; i < presses; ++i) {
    EXPECT_EQ(refused[i], 0) << "press " << i + 1 << " was refused";
    EXPECT_GE(started[i], 0) << "press " << i + 1 << " never started";
  }
  // The panels are made one after the other, so the last press waits longer than its 3 s, and
  // still its own Create was asked less than 3 s before it started.
  EXPECT_GT(started[presses - 1], 3000);
  EXPECT_EQ(joined(w.ring.take_log()).find("not ready after"), std::string::npos);
}

TEST(ArPopoutRing, APressBehindACreateThatNeverEndsIsRefusedAtTheCapOfTheWholeWait)
{
  SlowRing w;
  // Slot 0 is made and its Create result never comes; the press into slot 1 waits for its turn.
  ASSERT_EQ(w.press(0, "c1", 100), PopOutResult::NotReady);
  ASSERT_EQ(w.press(1, "c2", 100), PopOutResult::NotReady);
  w.ring.tick(at(110), RingMotion::Animated);
  ASSERT_EQ(w.factory.made.size(), 1u);
  for (long long ms = 200; ms < 30100; ms += 100) {
    w.ring.tick(at(ms), RingMotion::Animated);
    EXPECT_EQ(w.press(1, "c2", ms), PopOutResult::NotReady) << "at " << ms << " ms";
  }
  EXPECT_EQ(w.press(1, "c2", 30100), PopOutResult::Refused);
  EXPECT_EQ(w.why, qar_rviz_streaming::kRefusalPopOutNotReady);
  EXPECT_NE(joined(w.ring.take_log()).find("topics-ring:2 not ready after 30000 ms"),
    std::string::npos);
  EXPECT_FALSE(w.ring.reserved_place("c2").has_value());
  EXPECT_EQ(w.factory.made.size(), 1u) << "the turn of slot 1 never came";
}

TEST(ArPopoutRing, AShorterCapEndsTheWaitSooner)
{
  RingConfig cfg = config();
  cfg.press_wait_cap = milliseconds(5000);
  SlowRing w(cfg);
  ASSERT_EQ(w.press(0, "c1", 0), PopOutResult::NotReady);
  ASSERT_EQ(w.press(1, "c2", 0), PopOutResult::NotReady);
  w.ring.tick(at(10), RingMotion::Animated);
  ASSERT_EQ(w.factory.made.size(), 1u);
  EXPECT_EQ(w.press(1, "c2", 4999), PopOutResult::NotReady);
  EXPECT_EQ(w.press(1, "c2", 5000), PopOutResult::Refused);
}

// ----- the places are worked out again after the Topics panel was moved ----------------------

TEST(ArPopoutRing, PlacesReservedBeforeAReadAreWorkedOutAgainByCancelAndReserveInOrder)
{
  const QarVector3 head{0.0f, 1.6f, 2.0f};
  GrowRig rig;
  const std::vector<std::string> ids{"c1", "c2", "c3"};
  for (const std::string & cid : ids) {
    ASSERT_TRUE(rig.ring.reserve_place(cid, std::nullopt, at(rig.clock_ms)));
  }
  std::vector<QarPose> before;
  for (const std::string & cid : ids) {
    before.push_back(rig.reserved(cid));
  }
  // The Hub says the person moved the Topics panel 3 m to the right.
  qar_ar_core::UrlPanelPlacement moved = topics_placement();
  moved.pose.position.x = 3.0f;
  rig.ring.set_topics_placement(moved);
  // A reservation that is held is not worked out again by itself.
  for (const std::string & cid : ids) {
    ASSERT_TRUE(rig.ring.reserve_place(cid, std::nullopt, at(rig.clock_ms)));
  }
  for (std::size_t i = 0; i < ids.size(); ++i) {
    EXPECT_FLOAT_EQ(rig.reserved(ids[i]).position.x, before[i].position.x) << ids[i];
  }
  // Cancelled and reserved again in the order of the presses, the places stand beside the MOVED
  // panel: each one left of the one before, none on another.
  for (const std::string & cid : ids) {
    rig.ring.cancel_reservation(cid);
  }
  EXPECT_EQ(rig.ring.reserved_count(), 0u);
  for (const std::string & cid : ids) {
    ASSERT_TRUE(rig.ring.reserve_place(cid, std::nullopt, at(rig.clock_ms)));
  }
  EXPECT_EQ(rig.ring.reserved_count(), 3u);
  double previous = 0.0;
  for (const std::string & cid : ids) {
    const QarPose place = rig.reserved(cid);
    const double angle =
      qar_rviz_streaming::left_angle_deg(head, moved.pose.position, place.position);
    EXPECT_GT(angle, previous + 5.0) << cid << ": left of the one before";
    previous = angle;
  }
  EXPECT_NEAR(distance_xz(rig.reserved("c1").position, moved.pose.position), 0.6, 0.02)
    << "the first stands beside the moved panel";
  EXPECT_GT(rig.reserved("c1").position.x, 1.5f) << "not beside where the panel was";
  for (std::size_t i = 0; i < ids.size(); ++i) {
    for (std::size_t j = i + 1; j < ids.size(); ++j) {
      EXPECT_GT(distance_xz(rig.reserved(ids[i]).position, rig.reserved(ids[j]).position), 0.58);
    }
  }
}

TEST(ArPopoutRing, ACancelAndReserveAgainKeepsASavedPlaceAndStandsBesideAMovedPopOut)
{
  const QarVector3 head{0.0f, 1.6f, 2.0f};
  GrowRig rig;
  ASSERT_EQ(rig.pop(0, "c0"), PopOutResult::Started) << rig.why;
  rig.show("c0");
  QarPose moved = rig.factory.made.at(0)->placed.back();
  moved.position.x = -2.4f;
  moved.position.z = -0.5f;
  ASSERT_TRUE(rig.ring.reserve_place("c1", pose_at(-1.5f), at(rig.clock_ms)));
  ASSERT_TRUE(rig.ring.reserve_place("c2", std::nullopt, at(rig.clock_ms)));
  // The read of the moved pop-out arrives after the presses.
  rig.ring.note_pose_read(0, moved);
  for (const std::string & cid : {"c1", "c2"}) {
    rig.ring.cancel_reservation(cid);
  }
  ASSERT_TRUE(rig.ring.reserve_place("c1", pose_at(-1.5f), at(rig.clock_ms)));
  ASSERT_TRUE(rig.ring.reserve_place("c2", std::nullopt, at(rig.clock_ms)));
  EXPECT_NEAR(rig.reserved("c1").position.x, -1.5f, 1e-5f) << "a saved place stays";
  const QarPose second = rig.reserved("c2");
  EXPECT_GT(left_of_topics(head, second.position), left_of_topics(head, moved.position))
    << "left of the left-most: the pop-out where the Hub says it is";
  EXPECT_NEAR(distance_xz(second.position, moved.position), 0.6, 0.02);
}

TEST(ArPopoutRing, TwelvePressesRoundACloseHeadAllStandOnTheirOwnPlaceWhateverTheTurn)
{
  // About 38 degrees round the head from one pop-out to the next: the ninth would stand on the
  // Topics panel after one full turn, and the twelfth is past 450 degrees. From the ninth on the
  // places stand on a second ring, one panel height and gap higher at the same angles.
  GrowRig rig;
  rig.ring.set_presser(kCloseHead, "peer a (gesture)");
  std::vector<std::string> ids;
  for (int i = 1; i <= 12; ++i) {
    ids.push_back("c" + std::to_string(i));
    ASSERT_TRUE(rig.ring.reserve_place(ids.back(), std::nullopt, at(100 + 25 * i)));
  }
  const QarVector3 topics = topics_placement().pose.position;
  double turned = 0.0;
  QarVector3 before = topics;
  for (const std::string & cid : ids) {
    const QarVector3 place = rig.reserved(cid).position;
    const double step = turn_left_deg(kCloseHead, before, place);
    EXPECT_GT(step, 10.0) << cid << ": left of the one before";
    EXPECT_LT(step, 120.0) << cid << ": the next step, not a jump round the head";
    turned += step;
    before = place;
    EXPECT_GT(distance_3d(place, topics), 0.58) << cid << " stands on the Topics panel";
  }
  EXPECT_GT(turned, 450.0) << "the twelve go round the head more than once";
  for (std::size_t i = 0; i < ids.size(); ++i) {
    for (std::size_t j = i + 1; j < ids.size(); ++j) {
      EXPECT_GT(distance_3d(rig.reserved(ids[i]).position, rig.reserved(ids[j]).position), 0.58)
        << ids[i] << " and " << ids[j] << " are on one place";
    }
  }
  // The second ring has the radius of the first and stands one panel height and gap higher; no
  // place of it lies in the view cone of a panel of the first ring.
  const double first_ring = distance_xz(kCloseHead, rig.reserved("c1").position);
  const float first_height = rig.reserved("c1").position.y;
  const double rise = static_cast<double>(topics_placement().size.height_meters) + 0.05;
  EXPECT_NEAR(distance_xz(kCloseHead, rig.reserved("c8").position), first_ring, 0.02);
  EXPECT_NEAR(rig.reserved("c8").position.y, first_height, 1e-4);
  for (const char * cid : {"c9", "c10", "c11", "c12"}) {
    const QarVector3 place = rig.reserved(cid).position;
    EXPECT_NEAR(distance_xz(kCloseHead, place), first_ring, 0.02) << cid << " is on the radius";
    EXPECT_NEAR(place.y - first_height, rise, 1e-3) << cid << " is on the second ring";
  }
}

TEST(ArPopoutRing, TwelvePopOutsOnShowRoundACloseHeadStandOnTwelvePlaces)
{
  // The same with the panels on show, one press after the other as the host does it: the next
  // place is worked out from the pop-outs that stand, not from the reservations.
  GrowRig rig;
  rig.ring.set_presser(kCloseHead, "peer a (gesture)");
  std::vector<QarPose> places;
  for (int i = 0; i < 12; ++i) {
    const std::string cid = "c" + std::to_string(i + 1);
    ASSERT_TRUE(rig.ring.reserve_place(cid, std::nullopt, at(rig.clock_ms)));
    places.push_back(rig.reserved(cid));
    ASSERT_EQ(rig.pop(i, cid), PopOutResult::Started) << cid << " " << rig.why;
    rig.settle();
  }
  for (std::size_t i = 0; i < places.size(); ++i) {
    for (std::size_t j = i + 1; j < places.size(); ++j) {
      EXPECT_GT(distance_3d(places[i].position, places[j].position), 0.58)
        << "c" << i + 1 << " and c" << j + 1 << " are on one place";
    }
  }
}

TEST(ArPopoutRing, APopOutMovedFarToTheRightIsNotTakenForTheLeftMostOne)
{
  // The person moved the first pop-out 90 degrees to the right of the Topics panel (+X is the
  // head's right here). The next pop-out goes to the left of the Topics panel, not beside the
  // moved panel.
  GrowRig rig;
  rig.ring.set_presser(kCloseHead, "peer a (gesture)");
  ASSERT_TRUE(rig.ring.reserve_place("c1", std::nullopt, at(rig.clock_ms)));
  ASSERT_EQ(rig.pop(0, "c1"), PopOutResult::Started) << rig.why;
  rig.show("c1");
  QarPose moved = rig.factory.made.at(0)->placed.back();
  moved.position.x = kCloseHead.x + 0.9f;
  moved.position.z = kCloseHead.z;
  rig.ring.note_pose_read(0, moved);
  EXPECT_NEAR(left_of_topics(kCloseHead, moved.position), -90.0, 1.0);
  ASSERT_TRUE(rig.ring.reserve_place("c2", std::nullopt, at(rig.clock_ms)));
  const double second = left_of_topics(kCloseHead, rig.reserved("c2").position);
  EXPECT_GT(second, 20.0) << "left of the Topics panel";
  EXPECT_LT(second, 60.0) << "the first step beside it";
  // And a third one goes left of the second.
  ASSERT_TRUE(rig.ring.reserve_place("c3", std::nullopt, at(rig.clock_ms)));
  EXPECT_GT(
    left_of_topics(kCloseHead, rig.reserved("c3").position), second + 10.0);
}

TEST(ArPopoutRing, APopOutDraggedBehindToTheRightDoesNotShiftTheUnwrappingOfTheNextOnes)
{
  // The person drags the first pop-out 150 degrees to the right of the Topics panel (behind the
  // head). The next two go left of the Topics panel, one after the other, on their own places.
  GrowRig rig;
  rig.ring.set_presser(kCloseHead, "peer a (gesture)");
  ASSERT_TRUE(rig.ring.reserve_place("c1", std::nullopt, at(rig.clock_ms)));
  ASSERT_EQ(rig.pop(0, "c1"), PopOutResult::Started) << rig.why;
  rig.show("c1");
  QarPose moved = rig.factory.made.at(0)->placed.back();
  const double turn = 150.0 * 3.14159265358979323846 / 180.0;
  moved.position.x = kCloseHead.x + static_cast<float>(0.9 * std::sin(turn));
  moved.position.z = kCloseHead.z - static_cast<float>(0.9 * std::cos(turn));
  rig.ring.note_pose_read(0, moved);
  EXPECT_NEAR(left_of_topics(kCloseHead, moved.position), -150.0, 1.0);
  ASSERT_TRUE(rig.ring.reserve_place("c2", std::nullopt, at(rig.clock_ms)));
  ASSERT_TRUE(rig.ring.reserve_place("c3", std::nullopt, at(rig.clock_ms)));
  const QarVector3 second = rig.reserved("c2").position;
  const QarVector3 third = rig.reserved("c3").position;
  EXPECT_GT(left_of_topics(kCloseHead, second), 20.0) << "c2 is left of the Topics panel";
  EXPECT_GT(left_of_topics(kCloseHead, third), left_of_topics(kCloseHead, second) + 10.0)
    << "c3 is left of c2";
  EXPECT_GT(distance_3d(second, third), 0.58) << "c2 and c3 are on their own places";
  EXPECT_GT(distance_3d(second, topics_placement().pose.position), 0.58);
}