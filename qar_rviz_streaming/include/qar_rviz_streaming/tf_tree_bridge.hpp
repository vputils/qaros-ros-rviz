// Copyright 2026 QuaternAR
// SPDX-License-Identifier: MIT

#ifndef QAR_RVIZ_STREAMING__TF_TREE_BRIDGE_HPP_
#define QAR_RVIZ_STREAMING__TF_TREE_BRIDGE_HPP_

/// @file tf_tree_bridge.hpp
/// @brief Everything published on `/tf` and `/tf_static` as a tree and as numbers, read on a
/// thread of its own. Needs rclcpp and tf2 (the pure parts are tf_tree_model.hpp and
/// tf_readout.hpp).
///
/// ## Threads
///
/// RViz spins its node on the GUI thread, between redraws; TF traffic (dozens of frames, some at
/// 100 Hz or more) must not land there. The bridge makes its two subscriptions in a callback
/// group that is NOT added to RViz's executor (`automatically_add_to_executor_with_node` is
/// false), adds that group to a SingleThreadedExecutor of its own and spins it on one
/// std::thread. The callbacks write into a @ref TfTreeModel and a `tf2::BufferCore` under their
/// own locks; @ref snapshot and @ref lookup take those locks for the time of a copy or a
/// lookup and never wait for ROS, so they are safe on the GUI thread.
///
/// ## QoS
///
/// As tf2_ros on the same distribution: `/tf` with a depth of 100, reliable and volatile;
/// `/tf_static` with a depth of 100, reliable and transient local.
///
/// ## Numbers
///
/// @ref lookup is `tf2::BufferCore::lookupTransform(target, source, tf2::TimePointZero)`: the
/// newest time the whole chain has in common, with no timeout and no wait. It is the answer of
/// `ros2 run tf2_ros tf2_echo <target> <source>`.
///
/// ## Lifetime
///
/// The destructor cancels the executor and waits for the thread, for at most
/// @ref TfBridgeOptions::release_limit (one second): the GUI thread never waits for a callback that
/// does not return. A thread that has not left by then is left running, with everything it uses
/// (the executor, the subscriptions, the buffer and the model), which stays allocated for the rest
/// of the process, and one line says so. A shutdown of the node's context ends the thread by
/// itself.

#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include <rclcpp/rclcpp.hpp>
#include <tf2_msgs/msg/tf_message.hpp>

#include "qar_rviz_streaming/tf_readout.hpp"
#include "qar_rviz_streaming/tf_tree_model.hpp"

namespace tf2
{
class BufferCore;
}

namespace qar_rviz_streaming
{

/// The counters of one line of the log, every ten seconds while the tab is shown.
struct TfBridgeStats
{
  std::size_t frames = 0;
  std::size_t static_frames = 0;
  std::uint64_t transforms = 0;       ///< received since the bridge started
  double transforms_per_s = 0.0;      ///< since the previous call of TfTreeBridge::stats
  std::uint64_t lookups = 0;
  double lookup_us = 0.0;             ///< mean time of a lookup since the previous call
  std::uint64_t time_jumps = 0;       ///< times the history was dropped for a clock that went back

  /// "TF: 23 frames, 118 transforms/s, 4 static, lookup 9 us"
  std::string describe() const;
};

/// The limits and hooks of a bridge.
struct TfBridgeOptions
{
  /// The longest wait of the destructor for the spin thread.
  std::chrono::milliseconds release_limit{1000};
  /// Called on the spin thread for every message, before the message is handled; empty by
  /// default.
  std::function<void()> message_hook;
};

class TfTreeBridge
{
public:
  /// Subscribes and starts the thread. Never throws: on a failure nothing runs and
  /// @ref error says why. A null node is a failure.
  explicit TfTreeBridge(
    const rclcpp::Node::SharedPtr & node, const TfBridgeOptions & options = TfBridgeOptions());
  ~TfTreeBridge();

  TfTreeBridge(const TfTreeBridge &) = delete;
  TfTreeBridge & operator=(const TfTreeBridge &) = delete;

  /// Why the start failed, or empty.
  const std::string & error() const { return error_; }

  /// A copy of the model with at most @p max_frames frames (parents first, see
  /// TfTreeModel::limited). Takes the lock of the model for the time of the copy.
  TfSnapshot snapshot(std::size_t max_frames) const;

  /// The pose of @p source in @p target at the newest common time. Never waits. A failed lookup
  /// has `ok == false` and a short reason ("frame not found", "not connected", "no common
  /// time").
  TfLookupResult lookup(const std::string & target, const std::string & source) const;

  /// The counters; the rates are those since the previous call.
  TfBridgeStats stats();

private:
  /// Everything the spin thread and the callbacks use. Held by the bridge and by the thread, so
  /// that it outlives a bridge whose thread did not leave.
  struct Core;

  void release() noexcept;

  std::string error_;
  std::chrono::milliseconds release_limit_;
  std::shared_ptr<Core> core_;
};

}  // namespace qar_rviz_streaming

#endif  // QAR_RVIZ_STREAMING__TF_TREE_BRIDGE_HPP_
