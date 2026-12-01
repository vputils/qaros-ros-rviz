// Copyright 2026 QuaternAR
// SPDX-License-Identifier: MIT

#include "qar_rviz_streaming/tf_tree_bridge.hpp"

#include <algorithm>
#include <cstdio>
#include <exception>
#include <utility>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2/buffer_core.hpp>
#include <tf2/exceptions.hpp>
#include <tf2/time.hpp>

#include "qar_rviz_streaming/owner_reaper.hpp"

namespace qar_rviz_streaming
{
namespace
{

/// How much of the past a TF buffer keeps, as tf2_ros does.
constexpr double kCacheSeconds = 10.0;
/// A dynamic transform that is older than the newest one of its frame by more than the cache
/// time means the clock went back (a looped recording, a reset simulation).
constexpr std::int64_t kJumpBackNs = 10'000'000'000;

double steady_seconds()
{
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch())
         .count();
}

std::int64_t stamp_ns_of(const builtin_interfaces::msg::Time & stamp)
{
  return static_cast<std::int64_t>(stamp.sec) * 1000000000 +
         static_cast<std::int64_t>(stamp.nanosec);
}

}  // namespace

std::string TfBridgeStats::describe() const
{
  char text[160];
  std::snprintf(
    text, sizeof(text), "TF: %zu frames, %.0f transforms/s, %zu static, lookup %.0f us", frames,
    transforms_per_s, static_frames, lookup_us);
  return text;
}

// Everything the spin thread and the callbacks touch. The thread holds a reference, and a bridge
// whose thread did not leave in time keeps one that is never dropped, so that nothing the thread
// runs on is freed under it.
struct TfTreeBridge::Core
{
  Core() { last_stats_time = std::chrono::steady_clock::now(); }

  void start(const rclcpp::Node::SharedPtr & node_in, std::function<void()> hook);
  void spin();
  /// Cancels the executor and waits for the thread for at most @p limit. @return false when the
  /// thread is still running (it is detached then and nothing is released).
  bool release(std::chrono::milliseconds limit);
  void on_message(const tf2_msgs::msg::TFMessage & message, bool is_static);
  TfSnapshot snapshot(std::size_t max_frames) const;
  TfLookupResult lookup(const std::string & target, const std::string & source) const;
  TfBridgeStats stats();

  rclcpp::Node::SharedPtr node;
  rclcpp::CallbackGroup::SharedPtr group;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor;
  rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr dynamic_subscription;
  rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr static_subscription;
  std::unique_ptr<tf2::BufferCore> buffer;
  std::atomic<bool> spin_exited{false};
  std::thread thread;
  std::function<void()> message_hook;

  mutable std::mutex mutex;  ///< guards model and the counters below it
  TfTreeModel model;
  std::uint64_t transforms = 0;
  std::uint64_t time_jumps = 0;
  mutable std::atomic<std::uint64_t> lookups{0};
  mutable std::atomic<std::int64_t> lookup_ns{0};
  std::uint64_t last_stats_transforms = 0;
  std::uint64_t last_stats_lookups = 0;
  std::int64_t last_stats_lookup_ns = 0;
  std::chrono::steady_clock::time_point last_stats_time;
};

void TfTreeBridge::Core::start(const rclcpp::Node::SharedPtr & node_in, std::function<void()> hook)
{
  node = node_in;
  message_hook = std::move(hook);
  buffer = std::make_unique<tf2::BufferCore>(tf2::durationFromSec(kCacheSeconds));
  group = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
  rclcpp::ExecutorOptions executor_options;
  executor_options.context = node->get_node_base_interface()->get_context();
  executor = std::make_unique<rclcpp::executors::SingleThreadedExecutor>(executor_options);
  executor->add_callback_group(group, node->get_node_base_interface());

  rclcpp::SubscriptionOptions options;
  options.callback_group = group;
  dynamic_subscription = node->create_subscription<tf2_msgs::msg::TFMessage>(
    "/tf", rclcpp::QoS(100),
    [this](const tf2_msgs::msg::TFMessage & message) {on_message(message, false);}, options);
  static_subscription = node->create_subscription<tf2_msgs::msg::TFMessage>(
    "/tf_static", rclcpp::QoS(100).transient_local(),
    [this](const tf2_msgs::msg::TFMessage & message) {on_message(message, true);}, options);
}

void TfTreeBridge::Core::spin()
{
  try {
    executor->spin();
  } catch (...) {
    // A shut-down context can end spin() with an exception; an exception that leaves a thread
    // ends the process, and there is nothing left to do here.
  }
  spin_exited.store(true);
}

bool TfTreeBridge::Core::release(std::chrono::milliseconds limit)
{
  if (thread.joinable()) {
    // cancel() until the thread has left spin(): rclcpp's spin() starts by setting its own
    // flag, which erases a cancel() that came in before, so one cancel() and a join() could
    // wait for ever on a bridge that is destroyed at once.
    const auto deadline = std::chrono::steady_clock::now() + limit;
    while (!spin_exited.load()) {
      try {
        executor->cancel();
      } catch (...) {
        // The context is shut down; that ends spin() by itself.
      }
      if (std::chrono::steady_clock::now() >= deadline) {
        break;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    if (!spin_exited.load()) {
      thread.detach();
      return false;
    }
    thread.join();
  }
  dynamic_subscription.reset();
  static_subscription.reset();
  if (executor && group) {
    try {
      executor->remove_callback_group(group);
    } catch (...) {
      // The group or the node is already gone.
    }
  }
  executor.reset();
  group.reset();
  node.reset();
  return true;
}

TfTreeBridge::TfTreeBridge(const rclcpp::Node::SharedPtr & node, const TfBridgeOptions & options)
: release_limit_(options.release_limit), core_(std::make_shared<Core>())
{
  if (!node) {
    error_ = "no node";
    return;
  }
  // While nothing can hold the loader lock: a thread that is left behind may then return into
  // this module after RViz unloaded the plugin.
  pin_plugin_module_once();
  try {
    core_->start(node, options.message_hook);
    const std::shared_ptr<Core> core = core_;
    core_->thread = std::thread([core] {core->spin();});
  } catch (const std::exception & e) {
    error_ = e.what();
    if (error_.empty()) {
      error_ = "unknown error";
    }
    release();
  } catch (...) {
    error_ = "unknown error";
    release();
  }
}

TfTreeBridge::~TfTreeBridge()
{
  release();
}

void TfTreeBridge::release() noexcept
{
  if (!core_) {
    return;
  }
  if (!core_->release(release_limit_)) {
    std::fputs(
      "TF: the TF thread did not leave within the limit; it is left running and its state is "
      "kept\n", stderr);
    std::fflush(stderr);
    // The thread still runs on the state: never freed.
    static_cast<void>(new std::shared_ptr<Core>(core_));
  }
  core_.reset();
}

void TfTreeBridge::Core::on_message(const tf2_msgs::msg::TFMessage & message, bool is_static)
{
  if (message_hook) {
    message_hook();
  }
  const double received_s = steady_seconds();
  for (const geometry_msgs::msg::TransformStamped & t : message.transforms) {
    TfTransformRecord record;
    record.parent = t.header.frame_id;
    record.child = t.child_frame_id;
    record.tx = t.transform.translation.x;
    record.ty = t.transform.translation.y;
    record.tz = t.transform.translation.z;
    record.qx = t.transform.rotation.x;
    record.qy = t.transform.rotation.y;
    record.qz = t.transform.rotation.z;
    record.qw = t.transform.rotation.w;
    record.stamp_ns = stamp_ns_of(t.header.stamp);
    record.is_static = is_static;
    record.received_s = received_s;
    {
      std::lock_guard<std::mutex> lock(mutex);
      ++transforms;
      if (!is_static) {
        const TfFrameInfo * known = model.find(record.child);
        if (known != nullptr && known->ever_dynamic &&
          record.stamp_ns + kJumpBackNs < known->last_stamp_ns)
        {
          buffer->clear();
          ++time_jumps;
        }
      }
    }
    if (buffer->setTransform(t, "qar_tf_tree", is_static)) {
      std::lock_guard<std::mutex> lock(mutex);
      model.apply(record);
    }
  }
}

TfSnapshot TfTreeBridge::Core::snapshot(std::size_t max_frames) const
{
  TfSnapshot out;
  std::lock_guard<std::mutex> lock(mutex);
  out.model = model.limited(max_frames);
  out.total_frames = model.frame_count();
  out.now_s = steady_seconds();
  out.transforms = transforms;
  return out;
}

TfLookupResult TfTreeBridge::Core::lookup(
  const std::string & target, const std::string & source) const
{
  TfLookupResult result;
  const auto started = std::chrono::steady_clock::now();
  if (!buffer) {
    result.reason = "TF is not running";
    return result;
  }
  try {
    const geometry_msgs::msg::TransformStamped t =
      buffer->lookupTransform(target, source, tf2::TimePointZero);
    result.ok = true;
    result.pose.tx = t.transform.translation.x;
    result.pose.ty = t.transform.translation.y;
    result.pose.tz = t.transform.translation.z;
    result.pose.qx = t.transform.rotation.x;
    result.pose.qy = t.transform.rotation.y;
    result.pose.qz = t.transform.rotation.z;
    result.pose.qw = t.transform.rotation.w;
    result.stamp_ns = stamp_ns_of(t.header.stamp);
    result.is_static = result.stamp_ns == 0;
    if (!result.is_static && node) {
      const std::int64_t now_ns = node->get_clock()->now().nanoseconds();
      result.age_s = std::max(0.0, static_cast<double>(now_ns - result.stamp_ns) * 1e-9);
    }
  } catch (const tf2::ConnectivityException &) {
    result.reason = "not connected";
  } catch (const tf2::LookupException &) {
    result.reason = "frame not found";
  } catch (const tf2::ExtrapolationException &) {
    result.reason = "no common time";
  } catch (const std::exception & e) {
    result.reason = e.what();
  }
  lookups.fetch_add(1);
  lookup_ns.fetch_add(std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::steady_clock::now() - started).count());
  return result;
}

TfBridgeStats TfTreeBridge::Core::stats()
{
  TfBridgeStats out;
  const auto now = std::chrono::steady_clock::now();
  std::lock_guard<std::mutex> lock(mutex);
  out.frames = model.frame_count();
  for (const std::string & name : model.names()) {
    const TfFrameInfo * info = model.find(name);
    if (info != nullptr && info->is_static) {
      ++out.static_frames;
    }
  }
  out.transforms = transforms;
  out.time_jumps = time_jumps;
  out.lookups = lookups.load();
  const double seconds = std::chrono::duration<double>(now - last_stats_time).count();
  if (seconds > 0.0) {
    out.transforms_per_s = static_cast<double>(transforms - last_stats_transforms) / seconds;
  }
  const std::uint64_t new_lookups = out.lookups - last_stats_lookups;
  const std::int64_t new_ns = lookup_ns.load() - last_stats_lookup_ns;
  if (new_lookups > 0) {
    out.lookup_us = static_cast<double>(new_ns) / 1000.0 / static_cast<double>(new_lookups);
  }
  last_stats_time = now;
  last_stats_transforms = transforms;
  last_stats_lookups = out.lookups;
  last_stats_lookup_ns = lookup_ns.load();
  return out;
}

TfSnapshot TfTreeBridge::snapshot(std::size_t max_frames) const
{
  return core_ ? core_->snapshot(max_frames) : TfSnapshot();
}

TfLookupResult TfTreeBridge::lookup(const std::string & target, const std::string & source) const
{
  if (!core_) {
    TfLookupResult result;
    result.reason = "TF is not running";
    return result;
  }
  return core_->lookup(target, source);
}

TfBridgeStats TfTreeBridge::stats()
{
  return core_ ? core_->stats() : TfBridgeStats();
}

}  // namespace qar_rviz_streaming
