// Copyright 2026 QuaternAR
// SPDX-License-Identifier: MIT
//
// How the web panel of the Topics panel gets the page of an added topic: two panels taking turns
// (a navigate only ever reaches the hidden one) or one panel redirected in place. Against a fake
// panel factory and a clock that the tests move; no QarOS, no Qt.

#include "qar_rviz_streaming/ar_topics_buffer.hpp"

#include <algorithm>
#include <chrono>
#include <memory>
#include <string>
#include <vector>

#include <gtest/gtest.h>

namespace
{

using qar_rviz_streaming::ArTopicsBuffer;
using qar_rviz_streaming::Clock;
using qar_rviz_streaming::TopicsBufferConfig;
using qar_rviz_streaming::TopicsPageInfo;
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
    calls.push_back("place " + std::to_string(placement.pose.position.x));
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
  bool has(const std::string & call) const { return count(call) > 0; }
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

TopicsBufferConfig config(WebPanelUpdate policy = WebPanelUpdate::Buffer)
{
  TopicsBufferConfig out;
  out.policy = policy;
  out.common_name_a = "topics:a";
  out.common_name_b = "topics:b";
  return out;
}

TopicsPageInfo page(const std::string & name, std::size_t topics = 1)
{
  TopicsPageInfo out;
  out.url = "http://127.0.0.1:1/" + name;
  out.topics = topics;
  out.bytes = 1000 * topics;
  out.session = name;
  return out;
}

const Clock::time_point kT0 = Clock::time_point{} + std::chrono::hours(1);

Clock::time_point at(long long ms)
{
  return kT0 + milliseconds(ms);
}

std::string joined(const std::vector<std::string> & lines)
{
  std::string text;
  for (const std::string & line : lines) {
    text += line + "\n";
  }
  return text;
}

/// A buffer after the first show: a visible, b hidden, both created.
struct Shown
{
  FakeFactory factory;
  ArTopicsBuffer buffer;

  explicit Shown(WebPanelUpdate policy = WebPanelUpdate::Buffer)
  : buffer(factory, config(policy))
  {
    buffer.show_page(page("s1"), at(0));
    buffer.tick(at(10));
    buffer.tick(at(20));
  }
};

}  // namespace

TEST(ArTopicsBuffer, TheFirstShowMakesPanelAVisibleAndThenPanelBHiddenWithTheSamePage)
{
  FakeFactory factory;
  ArTopicsBuffer buffer(factory, config());
  EXPECT_EQ(buffer.current_buffer(), '-');
  qar_ar_core::UrlPanelPlacement placement;
  placement.pose.position.x = 1.5f;
  buffer.set_placement(placement);
  buffer.show_page(page("s1"), at(0));
  ASSERT_EQ(factory.descs.size(), 1u) << "b waits for the result of a";
  EXPECT_EQ(factory.descs[0].common_name, "topics:a");
  EXPECT_FALSE(factory.descs[0].start_hidden);
  EXPECT_EQ(factory.descs[0].url, page("s1").url);
  EXPECT_EQ(factory.descs[0].display_name, "Topics");
  EXPECT_FLOAT_EQ(factory.descs[0].placement.pose.position.x, 1.5f);
  EXPECT_EQ(buffer.current_buffer(), 'a');

  buffer.tick(at(10));
  ASSERT_EQ(factory.descs.size(), 2u);
  EXPECT_EQ(factory.descs[1].common_name, "topics:b");
  EXPECT_TRUE(factory.descs[1].start_hidden);
  EXPECT_EQ(factory.descs[1].url, page("s1").url);
  buffer.tick(at(20));
  EXPECT_TRUE(buffer.visible(0));
  EXPECT_FALSE(buffer.visible(1));
  EXPECT_TRUE(buffer.exists(1));
  EXPECT_EQ(buffer.counters().made, 2u);
  EXPECT_EQ(buffer.counters().navigates, 0u);
  const std::string log = joined(buffer.take_log());
  EXPECT_NE(log.find("AR PANELS: made 'topics:a' visible (1 web panels"), std::string::npos) << log;
  EXPECT_NE(log.find("AR PANELS: made 'topics:b' hidden (2 web panels"), std::string::npos) << log;
  EXPECT_NE(log.find("AR TOPICS: composed 1 topics into 1000 bytes (session s1)"),
    std::string::npos) << log;
  EXPECT_TRUE(buffer.take_log().empty());
  EXPECT_EQ(factory.violations(), 0);
}

TEST(ArTopicsBuffer, AChangedPageNavigatesOnlyTheHiddenPanelAndSwapsWhenItIsConnected)
{
  Shown shown;
  FakeAdapter & a = *shown.factory.made[0];
  FakeAdapter & b = *shown.factory.made[1];
  shown.buffer.take_log();
  shown.buffer.show_page(page("s2", 2), at(1000));
  EXPECT_TRUE(shown.buffer.swapping());
  EXPECT_TRUE(b.has("navigate " + page("s2").url));
  EXPECT_FALSE(a.has("navigate " + page("s2").url)) << "the visible panel is never navigated";
  EXPECT_EQ(a.calls.size(), 0u);
  EXPECT_EQ(b.state, QAR_GUI_PANEL_STATE_HIDDEN) << "b stays hidden while it loads";
  EXPECT_TRUE(shown.buffer.visible(0));

  shown.buffer.page_connected(at(1340));
  EXPECT_FALSE(shown.buffer.swapping());
  EXPECT_EQ(shown.buffer.current_buffer(), 'b');
  EXPECT_TRUE(shown.buffer.visible(1));
  EXPECT_FALSE(shown.buffer.visible(0));
  EXPECT_EQ(b.state, QAR_GUI_PANEL_STATE_VISIBLE);
  EXPECT_EQ(a.state, QAR_GUI_PANEL_STATE_HIDDEN);
  // The incoming panel is placed first and shown, then the outgoing one is hidden.
  ASSERT_GE(b.calls.size(), 3u);
  EXPECT_EQ(b.calls[b.calls.size() - 2], "place 0.000000");
  EXPECT_EQ(b.calls.back(), "show");
  EXPECT_EQ(a.calls.back(), "hide");
  EXPECT_EQ(shown.buffer.counters().navigates, 1u);
  EXPECT_EQ(shown.buffer.counters().swaps, 1u);
  EXPECT_EQ(shown.buffer.counters().timeouts, 0u);
  EXPECT_EQ(shown.buffer.counters().made, 2u) << "no panel is made in a swap";
  const std::string log = joined(shown.buffer.take_log());
  EXPECT_NE(log.find("AR TOPICS: composed 2 topics into 2000 bytes (session s2)"),
    std::string::npos) << log;
  EXPECT_NE(log.find("AR TOPICS: swap a->b after 340 ms (page connected)"), std::string::npos)
    << log;

  // The next change goes to a, which is hidden now.
  shown.buffer.show_page(page("s3"), at(2000));
  EXPECT_TRUE(a.has("navigate " + page("s3").url));
  EXPECT_FALSE(b.has("navigate " + page("s3").url));
  shown.buffer.page_connected(at(2100));
  EXPECT_EQ(shown.buffer.current_buffer(), 'a');
  EXPECT_NE(joined(shown.buffer.take_log()).find("swap b->a after 100 ms"), std::string::npos);
  EXPECT_EQ(shown.factory.violations(), 0);
}

TEST(ArTopicsBuffer, ASwapThatGetsNoViewerHappensAfterFiveSeconds)
{
  Shown shown;
  shown.buffer.take_log();
  shown.buffer.show_page(page("s2"), at(1000));
  shown.buffer.tick(at(5900));
  EXPECT_TRUE(shown.buffer.swapping());
  shown.buffer.tick(at(6000));
  EXPECT_FALSE(shown.buffer.swapping());
  EXPECT_EQ(shown.buffer.current_buffer(), 'b');
  EXPECT_EQ(shown.buffer.counters().timeouts, 1u);
  EXPECT_EQ(shown.buffer.counters().swaps, 0u);
  EXPECT_NE(joined(shown.buffer.take_log()).find("swap a->b after 5000 ms (timeout)"),
    std::string::npos);
  // A viewer that arrives after the swap changes nothing.
  shown.buffer.page_connected(at(6100));
  EXPECT_EQ(shown.buffer.counters().swaps, 0u);
  EXPECT_EQ(shown.factory.violations(), 0);
}

TEST(ArTopicsBuffer, APageThatChangesDuringASwapWaitsAndTheNewestOneIsNavigatedAfterIt)
{
  Shown shown;
  FakeAdapter & a = *shown.factory.made[0];
  FakeAdapter & b = *shown.factory.made[1];
  shown.buffer.show_page(page("s2"), at(1000));
  shown.buffer.show_page(page("s3"), at(1100));
  shown.buffer.show_page(page("s4"), at(1200));
  EXPECT_EQ(b.count("navigate " + page("s2").url), 1u);
  EXPECT_EQ(b.count("navigate " + page("s3").url), 0u);
  shown.buffer.page_connected(at(1300));
  EXPECT_EQ(shown.buffer.current_buffer(), 'b');
  EXPECT_FALSE(shown.buffer.swapping());
  shown.buffer.tick(at(1310));
  EXPECT_TRUE(shown.buffer.swapping()) << "the page that waited is on its way";
  EXPECT_TRUE(a.has("navigate " + page("s4").url));
  EXPECT_FALSE(a.has("navigate " + page("s3").url)) << "only the newest page of those that waited";
  shown.buffer.page_connected(at(1400));
  EXPECT_EQ(shown.buffer.current_buffer(), 'a');
  EXPECT_EQ(shown.buffer.counters().navigates, 2u);
  EXPECT_EQ(shown.factory.violations(), 0);
}

TEST(ArTopicsBuffer, APageThatArrivesBeforePanelBExistsWaitsForIt)
{
  FakeFactory factory;
  factory.auto_complete = false;
  ArTopicsBuffer buffer(factory, config());
  buffer.show_page(page("s1"), at(0));
  buffer.tick(at(10));
  ASSERT_EQ(factory.made.size(), 1u);
  factory.made[0]->complete_create = true;
  buffer.tick(at(20));
  ASSERT_EQ(factory.made.size(), 2u);
  // b was asked for and has not been made yet: the page waits, nothing is navigated.
  buffer.show_page(page("s2"), at(30));
  EXPECT_FALSE(buffer.swapping());
  EXPECT_TRUE(factory.made[1]->calls.empty());
  factory.made[1]->complete_create = true;
  buffer.tick(at(40));
  EXPECT_TRUE(buffer.swapping()) << "b exists now";
  EXPECT_TRUE(factory.made[1]->has("navigate " + page("s2").url));
  EXPECT_EQ(factory.violations(), 0);
}

TEST(ArTopicsBuffer, AChangeIsDueAfterThreeHundredMillisecondsWithoutAnotherOne)
{
  Shown shown;
  EXPECT_FALSE(shown.buffer.compose_due(at(0)));
  shown.buffer.note_composition_change(at(1000));
  EXPECT_TRUE(shown.buffer.composition_dirty());
  EXPECT_FALSE(shown.buffer.compose_due(at(1299)));
  EXPECT_TRUE(shown.buffer.compose_due(at(1300)));
  // Another change restarts the wait.
  shown.buffer.note_composition_change(at(1200));
  EXPECT_FALSE(shown.buffer.compose_due(at(1300)));
  EXPECT_TRUE(shown.buffer.compose_due(at(1500)));
  // The page is composed: the change is shown, and no new one is due while the swap runs.
  shown.buffer.show_page(page("s2"), at(1500));
  EXPECT_FALSE(shown.buffer.composition_dirty());
  shown.buffer.note_composition_change(at(1600));
  EXPECT_FALSE(shown.buffer.compose_due(at(2000))) << "the change that runs ends first";
  shown.buffer.page_connected(at(2100));
  EXPECT_TRUE(shown.buffer.compose_due(at(2100)));
}

TEST(ArTopicsBuffer, AHiddenPanelIsNavigatedAndSwappedWithoutBeingShownAndShownByTheSwitch)
{
  Shown shown;
  FakeAdapter & a = *shown.factory.made[0];
  FakeAdapter & b = *shown.factory.made[1];
  shown.buffer.set_shown(false, at(100));
  EXPECT_EQ(a.state, QAR_GUI_PANEL_STATE_HIDDEN);
  EXPECT_FALSE(shown.buffer.shown());
  shown.buffer.show_page(page("s2"), at(1000));
  EXPECT_TRUE(b.has("navigate " + page("s2").url));
  shown.buffer.page_connected(at(1200));
  EXPECT_EQ(shown.buffer.current_buffer(), 'b');
  EXPECT_EQ(a.state, QAR_GUI_PANEL_STATE_HIDDEN);
  EXPECT_EQ(b.state, QAR_GUI_PANEL_STATE_HIDDEN) << "the panel stays hidden: the switch is off";
  EXPECT_FALSE(shown.buffer.visible(0));
  EXPECT_FALSE(shown.buffer.visible(1));
  shown.buffer.set_shown(true, at(1300));
  EXPECT_EQ(b.state, QAR_GUI_PANEL_STATE_VISIBLE);
  EXPECT_TRUE(shown.buffer.visible(1));
  EXPECT_EQ(shown.factory.violations(), 0);
}

TEST(ArTopicsBuffer, APanelThatIsMadeWhileTheSwitchIsOffIsMadeHidden)
{
  FakeFactory factory;
  ArTopicsBuffer buffer(factory, config());
  buffer.set_shown(false, at(0));
  buffer.show_page(page("s1"), at(0));
  ASSERT_EQ(factory.descs.size(), 1u);
  EXPECT_TRUE(factory.descs[0].start_hidden);
  buffer.tick(at(10));
  EXPECT_FALSE(buffer.visible(0));
  buffer.set_shown(true, at(20));
  EXPECT_EQ(factory.made[0]->state, QAR_GUI_PANEL_STATE_VISIBLE);
  EXPECT_TRUE(buffer.visible(0));
}

TEST(ArTopicsBuffer, AfterALostSessionANewBufferFindsBothPanelsByNameAndCountsThemOnce)
{
  // The path the host runs: the buffer is let go at the loss and a new one is made at the re-join;
  // the factory finds the panels of the Hub again by their names.
  Shown shown;
  const std::size_t made_before = shown.buffer.counters().made;
  EXPECT_EQ(made_before, 2u);
  shown.buffer.detach_all();
  shown.factory.reattach = true;
  ArTopicsBuffer again(shown.factory, config());
  qar_ar_core::UrlPanelPlacement placement;
  placement.pose.position.x = 2.0f;
  again.set_placement(placement);
  again.show_page(page("s2"), at(5000));
  again.tick(at(5010));
  again.tick(at(5020));
  ASSERT_EQ(shown.factory.descs.size(), 4u);
  EXPECT_EQ(shown.factory.descs[2].common_name, "topics:a");
  EXPECT_EQ(shown.factory.descs[3].common_name, "topics:b");
  EXPECT_TRUE(again.visible(0));
  EXPECT_FALSE(again.visible(1));
  EXPECT_EQ(again.counters().made, 2u) << "the new buffer counts from zero: the host folds first";
  EXPECT_EQ(again.counters().reattached, 2u);
  EXPECT_EQ(shown.factory.violations(), 0);
}

TEST(ArTopicsBuffer, APanelCountsAsMadeWhenItsCreateResultIsOkNotWhenTheFactoryAnswers)
{
  FakeFactory factory;
  ArTopicsBuffer buffer(factory, config());
  buffer.show_page(page("s1"), at(0));
  EXPECT_EQ(buffer.counters().attempts, 1u);
  EXPECT_EQ(buffer.counters().made, 0u) << "the Create result is not in";
  factory.made[0]->create_ok = false;
  buffer.tick(at(10));
  EXPECT_EQ(buffer.counters().made, 0u) << "a failed create is no panel";
  EXPECT_EQ(joined(buffer.take_log()).find("AR PANELS: made"), std::string::npos);
  buffer.tick(at(5011));  // asked again
  EXPECT_EQ(buffer.counters().attempts, 2u);
  EXPECT_EQ(buffer.counters().made, 0u);
  buffer.tick(at(5020));
  EXPECT_EQ(buffer.counters().made, 1u);
  EXPECT_NE(joined(buffer.take_log()).find("AR PANELS: made 'topics:a' visible (1 web panels"),
    std::string::npos);
}

namespace
{

/// The address that fake panel @p index of @p factory shows: its first, or the last it navigated
/// to.
std::string shown_url(const FakeFactory & factory, std::size_t index)
{
  std::string url = factory.descs[index].url;
  for (const std::string & call : factory.made[index]->calls) {
    if (call.rfind("navigate ", 0) == 0) {
      url = call.substr(9);
    }
  }
  return url;
}

}  // namespace

TEST(ArTopicsBuffer, ThePageThatACompositionRemovesIsNeverTheOneOfAPanelThatIsOnShow)
{
  // The host keeps the page of the newest composition and the one before it, and a new composition
  // removes the one before. It composes only when compose_due says so. The rule that keeps the
  // removed page off every visible panel is that gate. This drives a compose, a swap, a compose,
  // a swap that ends by time, a change during a swap and a lost session.
  FakeFactory factory;
  auto buffer = std::make_unique<ArTopicsBuffer>(factory, config());
  std::string session;
  std::string previous;
  int serial = 0;
  long long ms = 0;
  std::size_t first = 0;  // the first fake panel of the buffer that runs
  int removals = 0;
  const auto compose = [&]() {
      if (!previous.empty()) {
        ++removals;
        for (std::size_t i = first; i < factory.made.size(); ++i) {
          if (factory.made[i]->state == QAR_GUI_PANEL_STATE_VISIBLE) {
            EXPECT_NE(shown_url(factory, i), page(previous).url)
              << "panel " << i << " shows the page that is removed";
          }
        }
      }
      previous = session;
      session = "s" + std::to_string(++serial);
      return page(session);
    };
  buffer->show_page(compose(), at(ms));
  buffer->tick(at(ms += 10));
  buffer->tick(at(ms += 10));
  for (int round = 0; round < 6; ++round) {
    if (round == 3) {
      // The session is lost and joined again: a new buffer shows the page of the newest
      // composition; nothing is composed for the re-join.
      buffer->detach_all();
      buffer = std::make_unique<ArTopicsBuffer>(factory, config());
      first = factory.made.size();
      buffer->show_page(page(session), at(ms += 100));
      buffer->tick(at(ms += 10));
      buffer->tick(at(ms += 10));
    }
    buffer->note_composition_change(at(ms += 100));
    EXPECT_FALSE(buffer->compose_due(at(ms += 100))) << "300 ms have not passed";
    ASSERT_TRUE(buffer->compose_due(at(ms += 250))) << "round " << round;
    buffer->show_page(compose(), at(ms));
    // A change during the page change: noted, not composed until the change has ended.
    buffer->note_composition_change(at(ms += 50));
    EXPECT_FALSE(buffer->compose_due(at(ms += 400))) << "a swap runs";
    if (round % 2 == 0) {
      buffer->page_connected(at(ms += 10));
    } else {
      buffer->tick(at(ms += 5000));  // the swap ends by the time limit
    }
    EXPECT_FALSE(buffer->swapping());
    ASSERT_TRUE(buffer->compose_due(at(ms += 300)));
    buffer->show_page(compose(), at(ms));
    buffer->page_connected(at(ms += 10));
    EXPECT_EQ(factory.violations(), 0);
  }
  EXPECT_GE(removals, 10);
}

TEST(ViewerRise, OnlyAHigherCountThanBeforeIsAConnection)
{
  qar_rviz_streaming::ViewerRise viewers;
  EXPECT_FALSE(viewers.update(0));
  EXPECT_TRUE(viewers.update(1)) << "the first viewer";
  EXPECT_FALSE(viewers.update(1));
  EXPECT_TRUE(viewers.update(2)) << "one more";
  EXPECT_FALSE(viewers.update(1)) << "a viewer left";
  EXPECT_FALSE(viewers.update(0));
  EXPECT_TRUE(viewers.update(1)) << "the next one";
  EXPECT_TRUE(viewers.update(2));
  EXPECT_FALSE(viewers.update(2)) << "the same count again";
}

TEST(ArTopicsBuffer, TheEndOfTheSessionHidesAndDetachesBothPanels)
{
  Shown shown;
  shown.buffer.detach_all();
  for (const auto & adapter : shown.factory.made) {
    ASSERT_GE(adapter->calls.size(), 2u);
    EXPECT_EQ(adapter->calls[adapter->calls.size() - 2], "hide");
    EXPECT_EQ(adapter->calls.back(), "detach");
    EXPECT_FALSE(adapter->has("close")) << "the Hub keeps the panel by its name";
  }
  EXPECT_FALSE(shown.buffer.exists(0));
  EXPECT_FALSE(shown.buffer.exists(1));
  shown.buffer.tick(at(100));
  EXPECT_EQ(shown.factory.made.size(), 2u) << "nothing is made after the end of the session";
  EXPECT_EQ(shown.buffer.current_buffer(), '-');
  shown.buffer.show_page(page("s2"), at(200));
  EXPECT_EQ(shown.factory.made.size(), 3u) << "the next show is a first show";
  EXPECT_EQ(shown.factory.descs[2].url, page("s2").url);
}

TEST(ArTopicsBuffer, APanelThatCannotBeMadeIsAskedForAgainEveryFiveSecondsAndTheFailureIsLoggedOnce)
{
  FakeFactory factory;
  factory.fail = true;
  ArTopicsBuffer buffer(factory, config());
  buffer.show_page(page("s1"), at(0));
  for (long long ms : {10, 1000, 4000}) {
    buffer.tick(at(ms));
  }
  EXPECT_TRUE(factory.made.empty());
  const std::string log = joined(buffer.take_log());
  EXPECT_NE(log.find("could not make panel a - no session; trying again every 5 s"),
    std::string::npos) << log;
  buffer.tick(at(5001));
  buffer.tick(at(10002));
  EXPECT_EQ(joined(buffer.take_log()).find("could not make"), std::string::npos)
    << "the same failure is not logged again";
  factory.fail = false;
  buffer.tick(at(15003));
  ASSERT_EQ(factory.made.size(), 1u);
  buffer.tick(at(15004));
  EXPECT_EQ(buffer.counters().made, 1u) << "counted when its Create result is OK";
}

TEST(ArTopicsBuffer, ACreateResultThatFailsLetsTheAdapterGoAndTriesAgainLater)
{
  FakeFactory factory;
  ArTopicsBuffer buffer(factory, config());
  buffer.show_page(page("s1"), at(0));
  factory.made[0]->create_ok = false;
  buffer.tick(at(10));
  EXPECT_FALSE(buffer.exists(0));
  EXPECT_NE(joined(buffer.take_log()).find("panel a could not be made - no room"),
    std::string::npos);
  buffer.tick(at(4000));
  EXPECT_EQ(factory.made.size(), 1u);
  buffer.tick(at(5011));
  EXPECT_EQ(factory.made.size(), 2u) << "asked again after five seconds";
}

TEST(ArTopicsBuffer, APanelOfAnEarlierSessionThatIsFoundAgainIsCounted)
{
  FakeFactory factory;
  factory.reattach = true;
  ArTopicsBuffer buffer(factory, config());
  buffer.show_page(page("s1"), at(0));
  buffer.tick(at(10));
  buffer.tick(at(20));
  EXPECT_EQ(buffer.counters().made, 2u);
  EXPECT_EQ(buffer.counters().reattached, 2u);
}

TEST(ArTopicsBuffer, InPlaceMakesOnePanelAndNavigatesItWhereItStands)
{
  Shown shown(WebPanelUpdate::InPlace);
  EXPECT_EQ(shown.factory.made.size(), 1u) << "no second panel in this policy";
  EXPECT_EQ(shown.buffer.counters().made, 1u);
  FakeAdapter & panel = *shown.factory.made[0];
  EXPECT_TRUE(shown.buffer.visible(0));
  shown.buffer.take_log();

  shown.buffer.show_page(page("s2", 3), at(1000));
  EXPECT_TRUE(shown.buffer.swapping());
  EXPECT_TRUE(panel.has("navigate " + page("s2").url));
  EXPECT_EQ(panel.state, QAR_GUI_PANEL_STATE_VISIBLE)
    << "the panel is navigated while it is visible";
  EXPECT_EQ(panel.navigates_while_visible, 1);
  EXPECT_FALSE(panel.has("hide"));
  EXPECT_FALSE(panel.has("show"));
  shown.buffer.page_connected(at(1250));
  EXPECT_FALSE(shown.buffer.swapping());
  EXPECT_EQ(shown.buffer.current_buffer(), 'a');
  EXPECT_EQ(shown.buffer.counters().navigates, 1u);
  EXPECT_EQ(shown.buffer.counters().swaps, 1u);
  const std::string log = joined(shown.buffer.take_log());
  EXPECT_NE(log.find("AR TOPICS: in-place navigate #1 visible"), std::string::npos) << log;
  EXPECT_NE(log.find("AR TOPICS: in-place navigate #1 done after 250 ms (page connected)"),
    std::string::npos) << log;

  shown.buffer.show_page(page("s3"), at(2000));
  shown.buffer.tick(at(7000));
  EXPECT_FALSE(shown.buffer.swapping());
  EXPECT_EQ(shown.buffer.counters().timeouts, 1u);
  EXPECT_NE(
    joined(shown.buffer.take_log()).find("in-place navigate #2 done after 5000 ms (timeout)"),
    std::string::npos);
  EXPECT_EQ(shown.factory.made.size(), 1u);
}

TEST(ArTopicsBuffer, InPlaceNavigatesAHiddenPanelAndSaysSo)
{
  Shown shown(WebPanelUpdate::InPlace);
  shown.buffer.set_shown(false, at(100));
  shown.buffer.take_log();
  shown.buffer.show_page(page("s2"), at(1000));
  EXPECT_EQ(shown.factory.made[0]->navigates_while_visible, 0);
  EXPECT_NE(joined(shown.buffer.take_log()).find("in-place navigate #1 hidden"), std::string::npos);
}

TEST(ArTopicsBuffer, BothPoliciesCountTheSameEventsForTheSameScript)
{
  const auto run = [](WebPanelUpdate policy) {
      Shown shown(policy);
      shown.buffer.show_page(page("s2"), at(1000));
      shown.buffer.page_connected(at(1200));
      shown.buffer.show_page(page("s3"), at(2000));
      shown.buffer.tick(at(7000));
      return shown.buffer.counters();
    };
  const auto buffered = run(WebPanelUpdate::Buffer);
  const auto in_place = run(WebPanelUpdate::InPlace);
  EXPECT_EQ(buffered.navigates, 2u);
  EXPECT_EQ(in_place.navigates, 2u);
  EXPECT_EQ(buffered.swaps, 1u);
  EXPECT_EQ(in_place.swaps, 1u);
  EXPECT_EQ(buffered.timeouts, 1u);
  EXPECT_EQ(in_place.timeouts, 1u);
  EXPECT_EQ(buffered.made, 2u);
  EXPECT_EQ(in_place.made, 1u);
}

TEST(ArTopicsBuffer, ThePolicyWordsAreTheThreeOfTheSetting)
{
  EXPECT_STREQ(to_string(WebPanelUpdate::Buffer), "buffer");
  EXPECT_STREQ(to_string(WebPanelUpdate::InPlace), "inplace");
  EXPECT_STREQ(to_string(WebPanelUpdate::Frames), "frames");
  WebPanelUpdate update = WebPanelUpdate::Buffer;
  EXPECT_TRUE(qar_rviz_streaming::web_panel_update_from_string("inplace", update));
  EXPECT_EQ(update, WebPanelUpdate::InPlace);
  EXPECT_TRUE(qar_rviz_streaming::web_panel_update_from_string("buffer", update));
  EXPECT_EQ(update, WebPanelUpdate::Buffer);
  EXPECT_TRUE(qar_rviz_streaming::web_panel_update_from_string("frames", update));
  EXPECT_EQ(update, WebPanelUpdate::Frames);
  for (const char * bad : {"", "Buffer", "in-place", "inplace ", "both", "Frames", "frame"}) {
    update = WebPanelUpdate::InPlace;
    EXPECT_FALSE(qar_rviz_streaming::web_panel_update_from_string(bad, update)) << bad;
    EXPECT_EQ(update, WebPanelUpdate::InPlace);
  }
}

TEST(ArTopicsBuffer, FramesMakesOnePanelOnceAndNeverNavigatesIt)
{
  FakeFactory factory;
  ArTopicsBuffer buffer(factory, config(WebPanelUpdate::Frames));
  buffer.show_page(page("s1"), at(0));
  buffer.tick(at(10));
  buffer.tick(at(20));
  ASSERT_EQ(factory.descs.size(), 1u) << "no second panel: nothing takes turns";
  EXPECT_EQ(factory.descs[0].common_name, "topics:a");
  EXPECT_FALSE(factory.descs[0].start_hidden);
  EXPECT_TRUE(buffer.visible(0));
  EXPECT_FALSE(buffer.exists(1));
  EXPECT_EQ(buffer.counters().made, 1u);

  // Topics come and go: the host notes the change, and nothing is due, composed or navigated,
  // even when a page is offered.
  buffer.note_composition_change(at(1000));
  EXPECT_FALSE(buffer.composition_dirty());
  EXPECT_FALSE(buffer.compose_due(at(5000)));
  buffer.show_page(page("s2", 3), at(5000));
  buffer.tick(at(5100));
  buffer.tick(at(11000));
  EXPECT_EQ(factory.descs.size(), 1u);
  EXPECT_EQ(buffer.counters().navigates, 0u);
  EXPECT_EQ(buffer.counters().swaps, 0u);
  EXPECT_EQ(buffer.counters().timeouts, 0u);
  EXPECT_FALSE(buffer.swapping());
  EXPECT_EQ(buffer.ignored_pages(), 1u);
  EXPECT_EQ(factory.made[0]->count("navigate " + page("s2", 3).url), 0u);
  EXPECT_EQ(factory.made[0]->calls.size(), 0u) << "the panel got no call after its creation";
  const std::string log = joined(buffer.take_log());
  EXPECT_NE(log.find("AR TOPICS: frames - a later page is ignored"), std::string::npos) << log;
}

TEST(ArTopicsBuffer, FramesStartsAgainAfterTheEndOfTheSession)
{
  FakeFactory factory;
  ArTopicsBuffer buffer(factory, config(WebPanelUpdate::Frames));
  buffer.show_page(page("s1"), at(0));
  buffer.tick(at(10));
  buffer.detach_all();
  buffer.show_page(page("s9"), at(1000));
  buffer.tick(at(1010));
  ASSERT_EQ(factory.descs.size(), 2u);
  EXPECT_EQ(factory.descs[1].url, page("s9").url);
  EXPECT_EQ(buffer.ignored_pages(), 0u);
}

TEST(ArTopicsBuffer, TheProbeTurnsFramesIntoTheBufferOnlyWhenFramesDoNotLoad)
{
  using qar_rviz_streaming::topics_policy_for_probe;
  EXPECT_EQ(topics_policy_for_probe(WebPanelUpdate::Frames, false), WebPanelUpdate::Frames)
    << "frames load, or the probe has not answered";
  EXPECT_EQ(topics_policy_for_probe(WebPanelUpdate::Frames, true), WebPanelUpdate::Buffer);
  EXPECT_EQ(topics_policy_for_probe(WebPanelUpdate::Buffer, true), WebPanelUpdate::Buffer);
  EXPECT_EQ(topics_policy_for_probe(WebPanelUpdate::InPlace, true), WebPanelUpdate::InPlace)
    << "a choice of the operator is kept";
  EXPECT_EQ(topics_policy_for_probe(WebPanelUpdate::InPlace, false), WebPanelUpdate::InPlace);
}

TEST(ArTopicsBuffer, ThePolicyChangeOfAFramesBufferKeepsItsPanelAndComposesThePageForTheBuffer)
{
  FakeFactory factory;
  ArTopicsBuffer buffer(factory, config(WebPanelUpdate::Frames));
  buffer.show_page(page("s1"), at(0));
  buffer.tick(at(10));
  buffer.tick(at(20));
  ASSERT_EQ(factory.descs.size(), 1u);
  FakeAdapter & a = *factory.made[0];
  buffer.take_log();

  buffer.switch_policy(WebPanelUpdate::Buffer, at(100));
  EXPECT_EQ(buffer.policy(), WebPanelUpdate::Buffer);
  EXPECT_TRUE(buffer.composition_dirty());
  EXPECT_FALSE(buffer.compose_due(at(200)));
  EXPECT_TRUE(buffer.compose_due(at(500)));
  EXPECT_EQ(a.calls.size(), 0u) << "the panel is not detached, hidden or navigated";
  EXPECT_NE(
    joined(buffer.take_log()).find("AR TOPICS: policy frames -> buffer; the panel is kept"),
    std::string::npos);

  // The second panel is made hidden, and the composed page reaches it, not the panel that shows.
  buffer.tick(at(510));
  buffer.tick(at(520));
  ASSERT_EQ(factory.descs.size(), 2u) << "panel a is not made again";
  EXPECT_EQ(factory.descs[1].common_name, "topics:b");
  EXPECT_TRUE(factory.descs[1].start_hidden);
  buffer.show_page(page("s2", 3), at(530));
  FakeAdapter & b = *factory.made[1];
  EXPECT_TRUE(b.has("navigate " + page("s2", 3).url));
  EXPECT_EQ(a.count("navigate " + page("s2", 3).url), 0u);
  buffer.page_connected(at(900));
  EXPECT_EQ(buffer.current_buffer(), 'b');
  EXPECT_EQ(a.count("detach"), 0u);
  EXPECT_EQ(buffer.counters().made, 2u);
  EXPECT_EQ(buffer.counters().swaps, 1u);
  EXPECT_EQ(factory.violations(), 0);

  // The same policy again changes nothing.
  buffer.take_log();
  buffer.switch_policy(WebPanelUpdate::Buffer, at(1000));
  EXPECT_FALSE(buffer.composition_dirty());
  EXPECT_TRUE(buffer.take_log().empty());
}
