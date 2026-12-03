#include "robot_actions/message_cache.hpp"

#include <gtest/gtest.h>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>

#include <chrono>
#include <thread>

using namespace std::chrono_literals;

TEST(MessageCache, KeepsOneSubscriptionAndReturnsNewAndFreshMessages)
{
  rclcpp::init(0, nullptr);
  auto node = std::make_shared<rclcpp::Node>("message_cache_test");
  auto publisher = node->create_publisher<nav_msgs::msg::Odometry>(
    "/message_cache_test_odom", rclcpp::SystemDefaultsQoS());
  // Like the BT executor node, the node is spun by another executor meanwhile.
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  std::thread spinner([&executor]() {executor.spin();});

  robot_actions::MessageCache<nav_msgs::msg::Odometry> cache;
  cache.ensure_subscribed(node, "/message_cache_test_odom", rclcpp::SystemDefaultsQoS());
  cache.ensure_subscribed(node, "/message_cache_test_odom", rclcpp::SystemDefaultsQoS());
  for (int i = 0; i < 200 && publisher->get_subscription_count() == 0; ++i) {
    std::this_thread::sleep_for(10ms);
  }
  EXPECT_EQ(publisher->get_subscription_count(), 1u);

  auto publish = [&publisher](double x) {
      nav_msgs::msg::Odometry message;
      message.pose.pose.position.x = x;
      publisher->publish(message);
    };

  EXPECT_EQ(cache.next(50ms), nullptr);
  publish(1.0);
  auto received = cache.next(2s);
  ASSERT_NE(received, nullptr);
  EXPECT_DOUBLE_EQ(received->pose.pose.position.x, 1.0);
  EXPECT_EQ(cache.next(50ms), nullptr);  // nothing new since the last call

  auto fresh = cache.fresh(0ms, 2s);
  ASSERT_NE(fresh, nullptr);
  EXPECT_DOUBLE_EQ(fresh->pose.pose.position.x, 1.0);
  std::this_thread::sleep_for(200ms);
  EXPECT_EQ(cache.fresh(50ms, 100ms), nullptr);  // cached sample is too old

  publish(2.0);
  publish(3.0);
  std::this_thread::sleep_for(100ms);
  received = cache.next(2s);
  ASSERT_NE(received, nullptr);
  EXPECT_DOUBLE_EQ(received->pose.pose.position.x, 3.0);  // newest of the queued samples

  executor.cancel();
  spinner.join();
  rclcpp::shutdown();
}
