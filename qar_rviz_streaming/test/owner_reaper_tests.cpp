// Copyright 2026 QuaternAR
// SPDX-License-Identifier: MIT
//
// The owner reaper against a fake owner whose destructor waits for as long as the test lets it
// (the real owner waits up to 3.5 s inside a QAROS call): handing the owner over returns at once,
// the destructor runs on the reaper thread, the Qt-thread side reads atomics only, and the
// owners end in the order they were handed over. The process-wide functions answer "no reaper"
// while none was started; this test process never starts one.

#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "qar_rviz_streaming/owner_reaper.hpp"

namespace
{

using qar_rviz_streaming::OwnerReaper;
using qar_rviz_streaming::StallClock;
using qar_rviz_streaming::StallSink;

constexpr std::int64_t kMs = 1'000'000;

class SteadyClock : public StallClock
{
public:
  std::int64_t steady_ns() const override
  {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::steady_clock::now().time_since_epoch()).count();
  }
  std::int64_t local_ms_of_day(std::int64_t at_ns) const override {return at_ns / kMs;}
};

class LockedSink : public StallSink
{
public:
  void write(const char * text, std::size_t length) override
  {
    std::lock_guard<std::mutex> lock(mutex_);
    text_.append(text, length);
  }
  std::string text() const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return text_;
  }

private:
  mutable std::mutex mutex_;
  std::string text_;
};

/// What the fake owners share: a gate that holds every destructor until the test opens it (with
/// a limit of five seconds, as the real owner has its own), and a record of what happened.
struct Gate
{
  void open()
  {
    {
      std::lock_guard<std::mutex> lock(mutex);
      opened = true;
    }
    cv.notify_all();
  }

  std::mutex mutex;
  std::condition_variable cv;
  bool opened = false;
  std::atomic<int> entered{0};
  std::atomic<int> left{0};
  std::mutex order_mutex;
  std::vector<int> order;
  std::thread::id destructor_thread;
};

class FakeOwner
{
public:
  FakeOwner(Gate * gate, int id)
  : gate_(gate), id_(id) {}

  ~FakeOwner()
  {
    gate_->destructor_thread = std::this_thread::get_id();
    gate_->entered.fetch_add(1);
    std::unique_lock<std::mutex> lock(gate_->mutex);
    gate_->cv.wait_for(lock, std::chrono::seconds(5), [this] {return gate_->opened;});
    lock.unlock();
    {
      std::lock_guard<std::mutex> order_lock(gate_->order_mutex);
      gate_->order.push_back(id_);
    }
    gate_->left.fetch_add(1);
  }

private:
  Gate * gate_;
  int id_;
};

template<typename Condition>
bool wait_for(Condition condition, std::chrono::milliseconds limit = std::chrono::seconds(5))
{
  const auto end = std::chrono::steady_clock::now() + limit;
  while (!condition()) {
    if (std::chrono::steady_clock::now() > end) {
      return false;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
  }
  return true;
}

std::size_t count_of(const std::string & text, const std::string & needle)
{
  std::size_t count = 0;
  for (std::size_t at = text.find(needle); at != std::string::npos;
    at = text.find(needle, at + 1))
  {
    ++count;
  }
  return count;
}

struct Fixture
{
  SteadyClock clock;
  LockedSink sink;
  Gate gate;
};

}  // namespace

TEST(OwnerReaper, HandingOverReturnsAtOnceWhileTheDestructorBlocks)
{
  Fixture f;
  OwnerReaper reaper(&f.clock, &f.sink);
  reaper.start();
  std::shared_ptr<void> owner = std::make_shared<FakeOwner>(&f.gate, 1);

  const auto begin = std::chrono::steady_clock::now();
  EXPECT_TRUE(reaper.hand_over(std::move(owner)));
  const auto took = std::chrono::steady_clock::now() - begin;
  EXPECT_LT(took, std::chrono::milliseconds(50)) << "the caller never waits for the owner";
  EXPECT_EQ(owner, nullptr) << "the reference moved to the reaper";

  ASSERT_TRUE(wait_for([&f] {return f.gate.entered.load() == 1;}));
  EXPECT_EQ(reaper.pending(), 1U);
  EXPECT_EQ(reaper.completed(), 0U);
  EXPECT_EQ(f.gate.left.load(), 0) << "the destructor is still waiting";
  EXPECT_NE(f.gate.destructor_thread, std::this_thread::get_id())
    << "the destructor runs on the reaper thread";

  f.gate.open();
  ASSERT_TRUE(wait_for([&reaper] {return reaper.pending() == 0;}));
  EXPECT_EQ(reaper.completed(), 1U);
  EXPECT_EQ(f.gate.left.load(), 1);
}

TEST(OwnerReaper, TheLinesNameTheHandOverAndTheEnd)
{
  Fixture f;
  OwnerReaper reaper(&f.clock, &f.sink);
  reaper.start();
  std::shared_ptr<void> owner = std::make_shared<FakeOwner>(&f.gate, 1);
  ASSERT_TRUE(reaper.hand_over(std::move(owner)));
  ASSERT_TRUE(wait_for([&f] {return f.gate.entered.load() == 1;}));
  std::this_thread::sleep_for(std::chrono::milliseconds(60));
  f.gate.open();
  ASSERT_TRUE(wait_for([&reaper] {return reaper.pending() == 0;}));
  const std::string text = f.sink.text();
  EXPECT_EQ(count_of(
      text, " QAROS: the session owner leaves on a thread of its own (RViz keeps running)\n"), 1U)
    << text;
  EXPECT_EQ(count_of(text, " QAROS: the session owner of the closed panel ended after "), 1U)
    << text;
  EXPECT_EQ(text.find("[qar-panel] "), 0U) << text;
  EXPECT_NE(text.find(" ms\n"), std::string::npos) << text;
  // The end line gives at least the time the destructor was held.
  const std::size_t at = text.find("ended after ");
  ASSERT_NE(at, std::string::npos);
  EXPECT_GE(std::stoi(text.substr(at + 12)), 50) << text;
}

TEST(OwnerReaper, TheWaitingTimeGrowsWhilePendingAndIsZeroWhenIdle)
{
  Fixture f;
  OwnerReaper reaper(&f.clock, &f.sink);
  reaper.start();
  EXPECT_EQ(reaper.waiting_ns(), 0);
  std::shared_ptr<void> owner = std::make_shared<FakeOwner>(&f.gate, 1);
  ASSERT_TRUE(reaper.hand_over(std::move(owner)));
  const std::int64_t first = reaper.waiting_ns();
  EXPECT_GE(first, 0);
  std::this_thread::sleep_for(std::chrono::milliseconds(80));
  const std::int64_t later = reaper.waiting_ns();
  EXPECT_GE(later, first + 70 * kMs);
  EXPECT_LT(later, 2000 * kMs);
  f.gate.open();
  ASSERT_TRUE(wait_for([&reaper] {return reaper.pending() == 0;}));
  EXPECT_EQ(reaper.waiting_ns(), 0);
}

TEST(OwnerReaper, OwnersEndOneAfterTheOtherInTheOrderTheyWereHandedOver)
{
  Fixture f;
  OwnerReaper reaper(&f.clock, &f.sink);
  reaper.start();
  for (int id = 1; id <= 3; ++id) {
    std::shared_ptr<void> owner = std::make_shared<FakeOwner>(&f.gate, id);
    ASSERT_TRUE(reaper.hand_over(std::move(owner)));
  }
  ASSERT_TRUE(wait_for([&f] {return f.gate.entered.load() == 1;}));
  EXPECT_EQ(reaper.pending(), 3U);
  std::this_thread::sleep_for(std::chrono::milliseconds(40));
  EXPECT_EQ(f.gate.entered.load(), 1) << "the second waits for the first";
  f.gate.open();
  ASSERT_TRUE(wait_for([&reaper] {return reaper.pending() == 0;}));
  EXPECT_EQ(reaper.completed(), 3U);
  std::lock_guard<std::mutex> lock(f.gate.order_mutex);
  EXPECT_EQ(f.gate.order, (std::vector<int>{1, 2, 3}));
}

TEST(OwnerReaper, AReaperThatIsNotStartedTakesNothing)
{
  Fixture f;
  OwnerReaper reaper(&f.clock, &f.sink);
  EXPECT_FALSE(reaper.running());
  std::shared_ptr<void> owner = std::make_shared<FakeOwner>(&f.gate, 1);
  EXPECT_FALSE(reaper.hand_over(std::move(owner)));
  EXPECT_NE(owner, nullptr) << "the caller still holds the owner and ends it itself";
  EXPECT_EQ(reaper.pending(), 0U);
  f.gate.open();  // the owner ends here, on this thread, without waiting
  owner.reset();
  EXPECT_EQ(f.gate.left.load(), 1);
  EXPECT_EQ(f.gate.destructor_thread, std::this_thread::get_id());
}

TEST(OwnerReaper, ANullOwnerIsNothingToDo)
{
  Fixture f;
  OwnerReaper reaper(&f.clock, &f.sink);
  reaper.start();
  std::shared_ptr<void> none;
  EXPECT_TRUE(reaper.hand_over(std::move(none)));
  EXPECT_EQ(reaper.pending(), 0U);
  EXPECT_TRUE(f.sink.text().empty());
}

TEST(OwnerReaper, AnIdleReaperEndsAtOnce)
{
  Fixture f;
  const auto begin = std::chrono::steady_clock::now();
  {
    OwnerReaper reaper(&f.clock, &f.sink);
    reaper.start();
    reaper.start();  // a second start makes no second thread
    EXPECT_TRUE(reaper.running());
  }
  EXPECT_LT(std::chrono::steady_clock::now() - begin, std::chrono::seconds(1));
  EXPECT_TRUE(f.sink.text().empty());
}

TEST(OwnerReaper, TheDestructorOfTheReaperLetsTheHandedOverOwnersEnd)
{
  Fixture f;
  {
    OwnerReaper reaper(&f.clock, &f.sink);
    reaper.start();
    std::shared_ptr<void> owner = std::make_shared<FakeOwner>(&f.gate, 1);
    ASSERT_TRUE(reaper.hand_over(std::move(owner)));
    f.gate.open();
  }
  EXPECT_EQ(f.gate.left.load(), 1);
}

TEST(OwnerReaper, TheProcessWideFunctionsDoNothingWhileTheReaperIsNotStarted)
{
  using namespace qar_rviz_streaming;
  EXPECT_FALSE(process_owner_reaper_running());
  std::shared_ptr<void> owner = std::make_shared<int>(7);
  EXPECT_FALSE(hand_over_to_process_reaper(std::move(owner)));
  EXPECT_NE(owner, nullptr);
  EXPECT_EQ(process_owner_reaper_pending(), 0U);
  EXPECT_EQ(process_owner_reaper_waiting_s(), 0.0);
  pin_plugin_module_once();  // idempotent, and harmless in a test process
  pin_plugin_module_once();
  SUCCEED();
}
