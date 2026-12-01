// Copyright 2026 QuaternAR
// SPDX-License-Identifier: MIT
//
// The TF bridge against in-process publishers: the numbers of a lookup against hand-computed
// transforms, the static and the dynamic frames, a tree that is not connected, the cut to 256
// frames, a clock that goes back, the pure RPY against tf2's own, a destructor that joins and a
// destructor that gives up on a callback that does not return after its limit.
//
// One rclcpp context for the suite, on DDS domain 87. Every frame of a test carries a prefix
// made from the process id, so traffic of another process on the domain cannot be mistaken for
// ours, and every wait is bounded.

#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdio>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#ifdef _WIN32
#include <process.h>
#else
#include <unistd.h>
#endif

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2/LinearMath/Matrix3x3.hpp>
#include <tf2/LinearMath/Quaternion.hpp>
#include <tf2_msgs/msg/tf_message.hpp>

#include "qar_rviz_streaming/tf_readout.hpp"
#include "qar_rviz_streaming/tf_tree_bridge.hpp"

namespace
{

using qar_rviz_streaming::TfBridgeStats;
using qar_rviz_streaming::TfLookupResult;
using qar_rviz_streaming::TfTreeBridge;
using tf2_msgs::msg::TFMessage;

constexpr double kHalf = 0.70710678118654752440;  // sin(45 deg) = cos(45 deg)
constexpr double kPi = 3.14159265358979323846;

int process_id()
{
#ifdef _WIN32
  return _getpid();
#else
  return static_cast<int>(getpid());
#endif
}

std::string prefix()
{
  return "t" + std::to_string(process_id()) + "_";
}

geometry_msgs::msg::TransformStamped make_transform(
  const std::string & parent, const std::string & child, double x, double y, double z,
  double qx, double qy, double qz, double qw, std::int64_t stamp_ns = 0)
{
  geometry_msgs::msg::TransformStamped t;
  t.header.frame_id = parent;
  t.child_frame_id = child;
  t.header.stamp.sec = static_cast<std::int32_t>(stamp_ns / 1000000000);
  t.header.stamp.nanosec = static_cast<std::uint32_t>(stamp_ns % 1000000000);
  t.transform.translation.x = x;
  t.transform.translation.y = y;
  t.transform.translation.z = z;
  t.transform.rotation.x = qx;
  t.transform.rotation.y = qy;
  t.transform.rotation.z = qz;
  t.transform.rotation.w = qw;
  return t;
}

bool wait_until(const std::function<bool()> & done, std::chrono::milliseconds limit)
{
  const auto end = std::chrono::steady_clock::now() + limit;
  while (std::chrono::steady_clock::now() < end) {
    if (done()) {
      return true;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  return done();
}

class TfBridgeTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    static int counter = 0;
    const std::string name = "qar_tf_bridge_test_" + std::to_string(process_id()) + "_" +
      std::to_string(counter++);
    node_ = std::make_shared<rclcpp::Node>(name);
    publisher_node_ = std::make_shared<rclcpp::Node>(name + "_pub");
    dynamic_pub_ = publisher_node_->create_publisher<TFMessage>("/tf", rclcpp::QoS(100));
    static_pub_ = publisher_node_->create_publisher<TFMessage>(
      "/tf_static", rclcpp::QoS(100).transient_local());
  }

  void publish_static(const std::vector<geometry_msgs::msg::TransformStamped> & transforms)
  {
    TFMessage message;
    message.transforms = transforms;
    static_pub_->publish(message);
  }

  /// Publishes @p transforms on /tf every 40 ms until @p seen holds (the subscription of a
  /// volatile topic may be matched after the first message).
  bool publish_dynamic_until(
    const std::vector<geometry_msgs::msg::TransformStamped> & transforms,
    const std::function<bool()> & seen)
  {
    const auto end = std::chrono::steady_clock::now() + std::chrono::seconds(10);
    while (std::chrono::steady_clock::now() < end) {
      TFMessage message;
      message.transforms = transforms;
      dynamic_pub_->publish(message);
      if (wait_until(seen, std::chrono::milliseconds(40))) {
        return true;
      }
    }
    return seen();
  }

  rclcpp::Node::SharedPtr node_;
  rclcpp::Node::SharedPtr publisher_node_;
  rclcpp::Publisher<TFMessage>::SharedPtr dynamic_pub_;
  rclcpp::Publisher<TFMessage>::SharedPtr static_pub_;
};

}  // namespace

TEST_F(TfBridgeTest, LookupsAreTheHandComputedTransformsOfParentRootAndRelativePairs)
{
  const std::string p = prefix();
  TfTreeBridge bridge(node_);
  ASSERT_TRUE(bridge.error().empty()) << bridge.error();
  // The lidar stands 1 m above the base, turned 90 degrees about Z, and the base 1 m ahead of the
  // map; the camera stands 1 m to the left of the base and 0.5 m above it, not turned.
  publish_static({
    make_transform(p + "map", p + "base", 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0),
    make_transform(p + "base", p + "lidar", 0.0, 0.0, 1.0, 0.0, 0.0, kHalf, kHalf),
    make_transform(p + "base", p + "camera", 0.0, 1.0, 0.5, 0.0, 0.0, 0.0, 1.0)});
  ASSERT_TRUE(wait_until(
      [&] {return bridge.snapshot(256).model.contains(p + "camera");},
      std::chrono::seconds(10)));
  ASSERT_TRUE(wait_until(
      [&] {return bridge.lookup(p + "map", p + "camera").ok;}, std::chrono::seconds(5)));

  // To parent: tf2_echo base lidar.
  const TfLookupResult parent = bridge.lookup(p + "base", p + "lidar");
  ASSERT_TRUE(parent.ok) << parent.reason;
  EXPECT_NEAR(parent.pose.tx, 0.0, 1e-9);
  EXPECT_NEAR(parent.pose.ty, 0.0, 1e-9);
  EXPECT_NEAR(parent.pose.tz, 1.0, 1e-9);
  EXPECT_NEAR(parent.pose.qz, kHalf, 1e-9);
  EXPECT_NEAR(parent.pose.qw, kHalf, 1e-9);
  EXPECT_TRUE(parent.is_static);
  EXPECT_EQ(parent.stamp_ns, 0);
  EXPECT_EQ(qar_rviz_streaming::tf_format_pose(parent.pose, qar_rviz_streaming::TfRotation::Rpy),
    "x 0.000  y 0.000  z 1.000 m    R 0.0  P 0.0  Y 90.0 deg");

  // To root: tf2_echo map lidar = (1, 0, 1), turned 90 degrees.
  const TfLookupResult root = bridge.lookup(p + "map", p + "lidar");
  ASSERT_TRUE(root.ok) << root.reason;
  EXPECT_NEAR(root.pose.tx, 1.0, 1e-9);
  EXPECT_NEAR(root.pose.ty, 0.0, 1e-9);
  EXPECT_NEAR(root.pose.tz, 1.0, 1e-9);
  EXPECT_NEAR(root.pose.qz, kHalf, 1e-9);

  // B seen from A: camera in lidar. Rz(-90) * (0, 1, 0.5 - 1) = (1, 0, -0.5), turned -90.
  const TfLookupResult relative = bridge.lookup(p + "lidar", p + "camera");
  ASSERT_TRUE(relative.ok) << relative.reason;
  EXPECT_NEAR(relative.pose.tx, 1.0, 1e-9);
  EXPECT_NEAR(relative.pose.ty, 0.0, 1e-9);
  EXPECT_NEAR(relative.pose.tz, -0.5, 1e-9);
  EXPECT_NEAR(relative.pose.qz, -kHalf, 1e-9);
  EXPECT_NEAR(relative.pose.qw, kHalf, 1e-9);
  EXPECT_NEAR(qar_rviz_streaming::tf_distance(relative.pose), std::sqrt(1.25), 1e-9);
  // The other way round is the inverse: -Rz(90) * (1, 0, -0.5) = (0, -1, 0.5), turned +90.
  const TfLookupResult back = bridge.lookup(p + "camera", p + "lidar");
  ASSERT_TRUE(back.ok);
  EXPECT_NEAR(back.pose.tx, 0.0, 1e-9);
  EXPECT_NEAR(back.pose.ty, -1.0, 1e-9);
  EXPECT_NEAR(back.pose.tz, 0.5, 1e-9);
}

TEST_F(TfBridgeTest, StaticAndDynamicFramesAreToldApartAndTheCommonTimeHasAnAge)
{
  const std::string p = prefix();
  TfTreeBridge bridge(node_);
  ASSERT_TRUE(bridge.error().empty()) << bridge.error();
  publish_static({make_transform(p + "map", p + "odom", 0.0, 2.0, 0.0, 0.0, 0.0, 0.0, 1.0)});
  const auto stamp = [&] {return node_->get_clock()->now().nanoseconds();};
  ASSERT_TRUE(publish_dynamic_until(
      {make_transform(p + "odom", p + "base", 3.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, stamp())},
      [&] {return bridge.snapshot(256).model.contains(p + "base");}));
  const auto snapshot = bridge.snapshot(256);
  const auto * odom = snapshot.model.find(p + "odom");
  const auto * base = snapshot.model.find(p + "base");
  ASSERT_NE(odom, nullptr);
  ASSERT_NE(base, nullptr);
  EXPECT_TRUE(odom->is_static);
  EXPECT_FALSE(odom->ever_dynamic);
  EXPECT_FALSE(base->is_static);
  EXPECT_TRUE(base->ever_dynamic);
  EXPECT_GE(base->count, 1u);
  EXPECT_EQ(snapshot.model.root_of(p + "base"), p + "map");

  TfLookupResult result;
  ASSERT_TRUE(wait_until(
      [&] {result = bridge.lookup(p + "map", p + "base"); return result.ok;},
      std::chrono::seconds(5)));
  EXPECT_FALSE(result.is_static);
  EXPECT_GT(result.stamp_ns, 0);
  EXPECT_GE(result.age_s, 0.0);
  EXPECT_LT(result.age_s, 10.0);
  EXPECT_NEAR(result.pose.tx, 3.0, 1e-9);
  EXPECT_NEAR(result.pose.ty, 2.0, 1e-9);
  EXPECT_NE(
    qar_rviz_streaming::tf_format_common_time(result).find("newest common time"),
    std::string::npos);
  // The static link on its own is static.
  const TfLookupResult fixed = bridge.lookup(p + "map", p + "odom");
  ASSERT_TRUE(fixed.ok);
  EXPECT_TRUE(fixed.is_static);
  EXPECT_EQ(qar_rviz_streaming::tf_format_common_time(fixed), "static");
}

TEST_F(TfBridgeTest, ATreeThatIsNotConnectedAndAnUnknownFrameGiveAReason)
{
  const std::string p = prefix();
  TfTreeBridge bridge(node_);
  ASSERT_TRUE(bridge.error().empty()) << bridge.error();
  publish_static({
    make_transform(p + "a", p + "a1", 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0),
    make_transform(p + "b", p + "b1", 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0)});
  ASSERT_TRUE(wait_until(
      [&] {
        const auto s = bridge.snapshot(256);
        return s.model.contains(p + "a1") && s.model.contains(p + "b1");
      },
      std::chrono::seconds(10)));
  ASSERT_TRUE(wait_until(
      [&] {return bridge.lookup(p + "a", p + "a1").ok;}, std::chrono::seconds(5)));
  const TfLookupResult apart = bridge.lookup(p + "a1", p + "b1");
  EXPECT_FALSE(apart.ok);
  EXPECT_EQ(apart.reason, "not connected");
  const TfLookupResult unknown = bridge.lookup(p + "a1", p + "nothing");
  EXPECT_FALSE(unknown.ok);
  EXPECT_EQ(unknown.reason, "frame not found");
  const auto snapshot = bridge.snapshot(256);
  EXPECT_NE(snapshot.model.root_of(p + "a1"), snapshot.model.root_of(p + "b1"));
}

TEST_F(TfBridgeTest, ThreeHundredFramesAreCutToTwoHundredFiftySixAndTheTotalIsKept)
{
  const std::string p = prefix();
  TfTreeBridge bridge(node_);
  ASSERT_TRUE(bridge.error().empty()) << bridge.error();
  std::vector<geometry_msgs::msg::TransformStamped> many;
  for (int i = 0; i < 300; ++i) {
    char name[24];
    std::snprintf(name, sizeof(name), "f%03d", i);
    many.push_back(make_transform(p + "root", p + name, 0.1 * i, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0));
  }
  publish_static(many);
  ASSERT_TRUE(wait_until(
      [&] {return bridge.snapshot(256).total_frames >= 301;}, std::chrono::seconds(10)));
  const auto snapshot = bridge.snapshot(256);
  EXPECT_GE(snapshot.total_frames, 301u);
  EXPECT_EQ(snapshot.model.frame_count(), 256u);
  EXPECT_TRUE(snapshot.model.contains(p + "root"));
}

TEST_F(TfBridgeTest, AClockThatGoesBackDropsTheHistoryAndKeepsTheStaticLinks)
{
  const std::string p = prefix();
  TfTreeBridge bridge(node_);
  ASSERT_TRUE(bridge.error().empty()) << bridge.error();
  publish_static({make_transform(p + "map", p + "odom", 0.0, 2.0, 0.0, 0.0, 0.0, 0.0, 1.0)});
  const std::int64_t late = 1000LL * 1000000000LL;
  ASSERT_TRUE(publish_dynamic_until(
      {make_transform(p + "odom", p + "base", 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, late)},
      [&] {return bridge.lookup(p + "map", p + "base").ok;}));
  EXPECT_EQ(bridge.lookup(p + "map", p + "base").stamp_ns, late);
  const std::int64_t early = 100LL * 1000000000LL;
  ASSERT_TRUE(publish_dynamic_until(
      {make_transform(p + "odom", p + "base", 5.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, early)},
      [&] {
        const TfLookupResult r = bridge.lookup(p + "map", p + "base");
        return r.ok && r.stamp_ns == early;
      }));
  const TfLookupResult after = bridge.lookup(p + "map", p + "base");
  ASSERT_TRUE(after.ok);
  EXPECT_NEAR(after.pose.tx, 5.0, 1e-9);
  EXPECT_NEAR(after.pose.ty, 2.0, 1e-9);  // the static link survived
  EXPECT_GE(bridge.stats().time_jumps, 1u);
}

TEST_F(TfBridgeTest, TheStatsLineHasTheFourCounters)
{
  const std::string p = prefix();
  TfTreeBridge bridge(node_);
  ASSERT_TRUE(bridge.error().empty()) << bridge.error();
  publish_static({make_transform(p + "map", p + "odom", 0.0, 2.0, 0.0, 0.0, 0.0, 0.0, 1.0)});
  ASSERT_TRUE(wait_until(
      [&] {return bridge.lookup(p + "map", p + "odom").ok;}, std::chrono::seconds(10)));
  bridge.stats();
  EXPECT_TRUE(bridge.lookup(p + "map", p + "odom").ok);
  const TfBridgeStats stats = bridge.stats();
  EXPECT_GE(stats.frames, 2u);
  EXPECT_GE(stats.static_frames, 1u);
  EXPECT_GE(stats.transforms, 1u);
  EXPECT_GE(stats.lookups, 1u);
  const std::string line = stats.describe();
  EXPECT_EQ(line.find("TF: "), 0u) << line;
  EXPECT_NE(line.find(" frames, "), std::string::npos) << line;
  EXPECT_NE(line.find(" transforms/s, "), std::string::npos) << line;
  EXPECT_NE(line.find(" static, lookup "), std::string::npos) << line;
  EXPECT_NE(line.find(" us"), std::string::npos) << line;
}

TEST_F(TfBridgeTest, TheDestructorJoinsWithinOneSecondEvenWhenItRunsRightAfterTheStart)
{
  for (int i = 0; i < 20; ++i) {
    const auto start = std::chrono::steady_clock::now();
    {
      TfTreeBridge bridge(node_);
      ASSERT_TRUE(bridge.error().empty()) << bridge.error();
      if (i % 2 == 0) {
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
      }
    }
    const auto took = std::chrono::steady_clock::now() - start;
    EXPECT_LT(took, std::chrono::seconds(1)) << "run " << i;
  }
}

// A callback that does not return holds the spin thread: the destructor waits for the limit, not
// for the callback, says so once, and leaves the thread and its state alone. When the callback
// returns later, the thread ends on its own.
TEST_F(TfBridgeTest, TheDestructorWaitsAtMostTheLimitForACallbackThatDoesNotReturn)
{
  struct Block
  {
    std::mutex mutex;
    std::condition_variable cv;
    bool open = false;
    std::atomic<bool> entered{false};
    std::atomic<int> calls{0};
  };
  const auto block = std::make_shared<Block>();
  qar_rviz_streaming::TfBridgeOptions options;
  options.release_limit = std::chrono::milliseconds(300);
  options.message_hook = [block] {
      block->calls.fetch_add(1);
      block->entered.store(true);
      std::unique_lock<std::mutex> lock(block->mutex);
      block->cv.wait_for(lock, std::chrono::seconds(30), [&block] {return block->open;});
    };

  const std::string p = prefix();
  testing::internal::CaptureStderr();
  auto bridge = std::make_unique<TfTreeBridge>(node_, options);
  ASSERT_TRUE(bridge->error().empty()) << bridge->error();
  ASSERT_TRUE(publish_dynamic_until(
      {make_transform(p + "odom", p + "base", 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 1000)},
      [&] {return block->entered.load();}));
  const auto begin = std::chrono::steady_clock::now();
  bridge.reset();
  const auto took = std::chrono::steady_clock::now() - begin;
  const std::string err = testing::internal::GetCapturedStderr();

  EXPECT_GE(took, std::chrono::milliseconds(290)) << "the limit is waited for";
  EXPECT_LT(took, std::chrono::milliseconds(2000)) << "and not the callback";
  EXPECT_EQ(err.find("TF: the TF thread did not leave within the limit"), 0u) << err;

  // The callback returns: the thread leaves, using the state that was kept for it.
  {
    std::lock_guard<std::mutex> lock(block->mutex);
    block->open = true;
  }
  block->cv.notify_all();
  std::this_thread::sleep_for(std::chrono::milliseconds(300));
  SUCCEED();
}

TEST(TfBridge, ANullNodeIsAFailureAndNothingRuns)
{
  TfTreeBridge bridge(nullptr);
  EXPECT_FALSE(bridge.error().empty());
  EXPECT_EQ(bridge.snapshot(256).model.frame_count(), 0u);
  EXPECT_FALSE(bridge.lookup("a", "b").ok);
}

TEST(TfRpy, ThePureFormulaEqualsTheRpyOfTf2OffTheGimbalLock)
{
  const double angles[] = {
    -170.0, -120.0, -90.0, -45.0, -10.0, 0.0, 10.0, 30.0, 90.0, 135.0, 179.0};
  const double pitches[] = {-85.0, -60.0, -30.0, 0.0, 20.0, 45.0, 80.0};
  int compared = 0;
  for (const double roll : angles) {
    for (const double pitch : pitches) {
      for (const double yaw : angles) {
        tf2::Quaternion q;
        q.setRPY(roll * kPi / 180.0, pitch * kPi / 180.0, yaw * kPi / 180.0);
        double r = 0.0, pp = 0.0, y = 0.0;
        tf2::Matrix3x3(q).getRPY(r, pp, y);
        const auto mine = qar_rviz_streaming::tf_quaternion_to_rpy(q.x(), q.y(), q.z(), q.w());
        EXPECT_NEAR(mine.roll, r, 1e-9) << roll << " " << pitch << " " << yaw;
        EXPECT_NEAR(mine.pitch, pp, 1e-9) << roll << " " << pitch << " " << yaw;
        EXPECT_NEAR(mine.yaw, y, 1e-9) << roll << " " << pitch << " " << yaw;
        ++compared;
      }
    }
  }
  EXPECT_EQ(compared, 11 * 7 * 11);
}

TEST(TfRpy, AtThePolesTheAnglesBuildTheSameRotationAsTf2Does)
{
  for (const double sign : {1.0, -1.0}) {
    for (const double roll : {0.0, 30.0, -120.0}) {
      for (const double yaw : {0.0, 40.0}) {
        // A pitch of +-90 degrees, set up so that the matrix entry is exactly +-1.
        tf2::Quaternion q;
        q.setRPY(roll * kPi / 180.0, sign * kPi / 2.0, yaw * kPi / 180.0);
        const auto mine = qar_rviz_streaming::tf_quaternion_to_rpy(q.x(), q.y(), q.z(), q.w());
        double r = 0.0, pp = 0.0, y = 0.0;
        tf2::Matrix3x3(q).getRPY(r, pp, y);
        EXPECT_NEAR(mine.pitch, sign * kPi / 2.0, 1e-6);
        EXPECT_NEAR(pp, sign * kPi / 2.0, 1e-6);
        // Both sets of angles are the rotation of the quaternion.
        tf2::Matrix3x3 original(q);
        tf2::Matrix3x3 from_mine;
        from_mine.setRPY(mine.roll, mine.pitch, mine.yaw);
        for (int row = 0; row < 3; ++row) {
          for (int col = 0; col < 3; ++col) {
            EXPECT_NEAR(from_mine[row][col], original[row][col], 1e-6)
              << sign << " " << roll << " " << yaw << " (" << row << "," << col << ")";
          }
        }
      }
    }
  }
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::InitOptions options;
  options.set_domain_id(87);
  rclcpp::init(argc, argv, options, rclcpp::SignalHandlerOptions::None);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
