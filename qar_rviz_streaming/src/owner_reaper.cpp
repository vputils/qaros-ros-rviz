// Copyright 2026 QuaternAR
// SPDX-License-Identifier: MIT

#include "qar_rviz_streaming/owner_reaper.hpp"

#include <algorithm>
#include <utility>

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#else
#include <unistd.h>
#endif

namespace qar_rviz_streaming
{

namespace
{

/// A line in a buffer on the stack. Nothing here allocates, locks or calls the C library.
class LineBuilder
{
public:
  void text(const char * s)
  {
    if (s == nullptr) {
      return;
    }
    while (*s != '\0' && length_ < kCapacity) {
      buffer_[length_++] = *s++;
    }
  }

  void unsigned_number(std::uint64_t value)
  {
    char digits[24];
    int count = 0;
    do {
      digits[count++] = static_cast<char>('0' + value % 10);
      value /= 10;
    } while (value != 0);
    while (count > 0 && length_ < kCapacity) {
      buffer_[length_++] = digits[--count];
    }
  }

  void clock(std::int64_t ms_of_day)
  {
    char stamp[16];
    format_stall_clock(ms_of_day, stamp);
    text(stamp);
  }

  /// Ends the line with a line feed and gives its length.
  std::size_t finish()
  {
    if (length_ >= kCapacity) {
      length_ = kCapacity - 1;
    }
    buffer_[length_++] = '\n';
    return length_;
  }

  const char * data() const { return buffer_; }

private:
  static constexpr std::size_t kCapacity = 300;
  char buffer_[kCapacity + 1];
  std::size_t length_ = 0;
};

constexpr std::int64_t kNsPerMs = 1'000'000;

}  // namespace

OwnerReaper::OwnerReaper(const StallClock * clock, StallSink * sink)
: clock_(clock), sink_(sink)
{
}

OwnerReaper::~OwnerReaper()
{
  {
    std::lock_guard<std::mutex> lock(mutex_);
    stop_ = true;
  }
  wake_.notify_all();
  if (thread_.joinable()) {
    thread_.join();
  }
}

void OwnerReaper::start()
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (started_) {
    return;
  }
  started_ = true;
  running_.store(true, std::memory_order_release);
  thread_ = std::thread([this] { run(); });
}

bool OwnerReaper::running() const
{
  return running_.load(std::memory_order_acquire);
}

bool OwnerReaper::hand_over(std::shared_ptr<void> && owner)
{
  if (!owner) {
    return true;  // nothing to end
  }
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!started_ || stop_) {
      return false;
    }
    const std::int64_t now = clock_->steady_ns();
    if (pending_.load(std::memory_order_relaxed) == 0) {
      oldest_ns_.store(now, std::memory_order_relaxed);
    }
    pending_.fetch_add(1, std::memory_order_relaxed);
    queue_.push_back(Item{std::move(owner), now});
  }
  wake_.notify_one();
  return true;
}

std::int64_t OwnerReaper::waiting_ns() const
{
  if (pending_.load(std::memory_order_relaxed) == 0) {
    return 0;
  }
  const std::int64_t since = oldest_ns_.load(std::memory_order_relaxed);
  return since == 0 ? 0 : std::max<std::int64_t>(0, clock_->steady_ns() - since);
}

void OwnerReaper::run()
{
  std::unique_lock<std::mutex> lock(mutex_);
  while (!stop_ || !queue_.empty()) {
    if (queue_.empty()) {
      wake_.wait(lock, [this] { return stop_ || !queue_.empty(); });
      continue;
    }
    Item item = std::move(queue_.front());
    queue_.pop_front();
    lock.unlock();

    {
      LineBuilder line;
      line.text("[qar-panel] ");
      line.clock(clock_->local_ms_of_day(clock_->steady_ns()));
      line.text(" QAROS: the session owner leaves on a thread of its own (RViz keeps running)");
      const std::size_t length = line.finish();
      sink_->write(line.data(), length);
    }
    const std::int64_t begin = clock_->steady_ns();
    item.owner.reset();  // the destructor of the owner, and its bounded wait, runs here
    const std::int64_t end = clock_->steady_ns();
    {
      LineBuilder line;
      line.text("[qar-panel] ");
      line.clock(clock_->local_ms_of_day(end));
      line.text(" QAROS: the session owner of the closed panel ended after ");
      line.unsigned_number(static_cast<std::uint64_t>(std::max<std::int64_t>(0, end - begin)) /
        static_cast<std::uint64_t>(kNsPerMs));
      line.text(" ms");
      const std::size_t length = line.finish();
      sink_->write(line.data(), length);
    }

    lock.lock();
    oldest_ns_.store(queue_.empty() ? 0 : queue_.front().handed_ns, std::memory_order_relaxed);
    completed_.fetch_add(1, std::memory_order_relaxed);
    pending_.fetch_sub(1, std::memory_order_release);
  }
}

// ------------------------------------------------------------------------------------------
// The process-wide reaper
// ------------------------------------------------------------------------------------------

namespace
{

#ifndef _WIN32
class StderrReaperSink : public StallSink
{
public:
  void write(const char * text, std::size_t length) override
  {
    const ssize_t written = ::write(2, text, length);
    (void)written;
  }
};
#endif

/// What the process-wide reaper reads from. Made first, never destroyed.
struct ReaperParts
{
  SystemStallClock clock;
#ifdef _WIN32
  // The handle is taken before any library is loaded and written with one WriteFile call.
  FileHandleStallSink sink{GetStdHandle(STD_ERROR_HANDLE)};
#else
  StderrReaperSink sink;
#endif
  OwnerReaper reaper{&clock, &sink};
};

std::atomic<OwnerReaper *> g_process_reaper{nullptr};
std::once_flag g_process_reaper_once;

}  // namespace

void pin_plugin_module_once()
{
#ifdef _WIN32
  static std::once_flag once;
  std::call_once(once, [] {
      HMODULE module = nullptr;
      GetModuleHandleExW(
        GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS | GET_MODULE_HANDLE_EX_FLAG_PIN,
        reinterpret_cast<LPCWSTR>(&pin_plugin_module_once), &module);
    });
#endif
}

void start_process_owner_reaper(bool enabled)
{
  std::call_once(g_process_reaper_once, [enabled] {
      if (!enabled) {
        return;
      }
      // The thread must be able to return into this code for as long as the process lives, also
      // when RViz unloads the plugin: the module is pinned now, while nothing holds the loader
      // lock.
      pin_plugin_module_once();
      // Never freed: the thread outlives main.
      ReaperParts * const parts = new ReaperParts();
      parts->reaper.start();
      g_process_reaper.store(&parts->reaper, std::memory_order_release);
    });
}

bool process_owner_reaper_running()
{
  return g_process_reaper.load(std::memory_order_acquire) != nullptr;
}

bool hand_over_to_process_reaper(std::shared_ptr<void> && owner)
{
  if (OwnerReaper * const reaper = g_process_reaper.load(std::memory_order_acquire)) {
    return reaper->hand_over(std::move(owner));
  }
  return false;
}

std::uint64_t process_owner_reaper_pending()
{
  if (OwnerReaper * const reaper = g_process_reaper.load(std::memory_order_acquire)) {
    return reaper->pending();
  }
  return 0;
}

double process_owner_reaper_waiting_s()
{
  if (OwnerReaper * const reaper = g_process_reaper.load(std::memory_order_acquire)) {
    return static_cast<double>(reaper->waiting_ns()) / 1.0e9;
  }
  return 0.0;
}

}  // namespace qar_rviz_streaming
