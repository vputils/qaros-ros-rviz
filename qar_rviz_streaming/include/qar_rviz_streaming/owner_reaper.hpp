// Copyright 2026 QuaternAR
// SPDX-License-Identifier: MIT

#ifndef QAR_RVIZ_STREAMING__OWNER_REAPER_HPP_
#define QAR_RVIZ_STREAMING__OWNER_REAPER_HPP_

/// @file owner_reaper.hpp
/// @brief A thread of its own on which the session owner of a closed panel ends, so that the Qt
/// thread of RViz never waits for it.
///
/// ## The problem this exists for
///
/// The destructor of the session owner waits for the owner thread, which may sit inside a QAROS
/// call, for up to 3.5 s. When RViz quits, the panels are destroyed after the main window has
/// closed and nobody sees the wait. When a panel is deleted while RViz keeps running (`File > Open
/// Config`, `Panels > Delete Panel`) the wait is a freeze of the whole GUI.
///
/// ## What it does
///
///  * @ref OwnerReaper::hand_over takes the last reference to an owner (any `std::shared_ptr`
///    converts to `std::shared_ptr<void>` and keeps its deleter) and returns at once. The reaper
///    thread drops the reference, so the destructor, and its bounded wait, runs there.
///  * The thread writes two lines to the sink: when it takes an owner
///    (`[qar-panel] <time> QAROS: the session owner leaves on a thread of its own (RViz keeps
///    running)`) and when the owner is gone (`... QAROS: the session owner of the closed panel
///    ended after <ms> ms`).
///  * @ref OwnerReaper::pending and @ref OwnerReaper::waiting_ns tell the Qt thread whether a
///    previous owner is still ending, so that a new panel can wait for it without blocking.
///
/// The process-wide reaper is made before the first QAROS library is loaded, like the exit guard:
/// a thread made later could wait for a loader lock that a stuck library call holds. It is never
/// destroyed. The reaper takes no lock that the Qt thread holds while it waits for an owner.

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <memory>
#include <mutex>
#include <thread>

#include "qar_rviz_streaming/qt_stall_watchdog.hpp"

namespace qar_rviz_streaming
{

/// @brief Ends owners on a thread of its own. Clock and sink must outlive it.
class OwnerReaper
{
public:
  OwnerReaper(const StallClock * clock, StallSink * sink);
  /// Lets the thread end the owners that were handed over and joins it. A reaper that is still
  /// inside an owner's destructor delays this call as long as that destructor lasts; the
  /// process-wide reaper is never destroyed.
  ~OwnerReaper();

  OwnerReaper(const OwnerReaper &) = delete;
  OwnerReaper & operator=(const OwnerReaper &) = delete;

  /// @brief Makes the thread. A second call does nothing.
  void start();

  /// @brief True from start() until the destructor.
  bool running() const;

  /// @brief Gives @p owner to the reaper thread and returns at once. @p owner is moved only when
  /// the reaper runs; the result is false (and @p owner is left alone) when it does not, and the
  /// caller then ends the owner itself. Hand over the last reference: a reference that is still
  /// held elsewhere keeps the owner alive, and whoever drops the last one waits.
  bool hand_over(std::shared_ptr<void> && owner);

  /// @brief The owners that were handed over and are not gone yet (the one that is ending
  /// included). Any thread.
  std::uint64_t pending() const { return pending_.load(std::memory_order_relaxed); }

  /// @brief The owners that are gone. Any thread.
  std::uint64_t completed() const { return completed_.load(std::memory_order_relaxed); }

  /// @brief For how long the oldest owner that is not gone yet has been handed over, in
  /// nanoseconds; 0 when none is pending. Any thread.
  std::int64_t waiting_ns() const;

private:
  void run();

  struct Item
  {
    std::shared_ptr<void> owner;
    std::int64_t handed_ns = 0;
  };

  const StallClock * clock_;
  StallSink * sink_;
  std::mutex mutex_;
  std::condition_variable wake_;
  std::deque<Item> queue_;
  bool stop_ = false;
  bool started_ = false;
  std::atomic<std::uint64_t> pending_{0};
  std::atomic<std::uint64_t> completed_{0};
  std::atomic<std::int64_t> oldest_ns_{0};
  std::atomic<bool> running_{false};
  std::thread thread_;
};

/// @brief Makes the process-wide reaper with the clock of this machine and the standard error
/// handle as the sink, starts its thread and pins the module that holds this code so that the
/// thread can never outlive it. Only the first call does anything. With @p enabled false nothing
/// is made and the functions below report that no reaper runs.
void start_process_owner_reaper(bool enabled);

/// @brief True when the process-wide reaper runs.
bool process_owner_reaper_running();

/// @brief OwnerReaper::hand_over on the process-wide reaper; false when there is none.
bool hand_over_to_process_reaper(std::shared_ptr<void> && owner);

/// @brief OwnerReaper::pending of the process-wide reaper; 0 when there is none.
std::uint64_t process_owner_reaper_pending();

/// @brief OwnerReaper::waiting_ns of the process-wide reaper in seconds; 0 when there is none.
double process_owner_reaper_waiting_s();

/// @brief Pins the module that holds this code, once, so that a thread that is left behind
/// still finds its code when RViz unloads the plugin. Call it while nothing can hold the loader
/// lock (before the first QAROS call, or when an object is made). A no-op off Windows.
void pin_plugin_module_once();

}  // namespace qar_rviz_streaming

#endif  // QAR_RVIZ_STREAMING__OWNER_REAPER_HPP_
