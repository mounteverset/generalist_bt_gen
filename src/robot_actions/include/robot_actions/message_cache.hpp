#pragma once

#include <rclcpp/rclcpp.hpp>

#include <chrono>
#include <cstdint>
#include <memory>
#include <string>

namespace robot_actions
{

/// Keeps one subscription per BT node instance instead of creating a node and
/// subscription on every tick. The subscription lives in its own callback group,
/// which is not added to the node's executor, and is spun only from tick(), so
/// callbacks run on the BT thread and need no locking.
template<typename MsgT>
class MessageCache
{
public:
  using ConstPtr = typename MsgT::ConstSharedPtr;

  /// Subscribe to `topic`, or re-subscribe if it differs from the current topic.
  void ensure_subscribed(
    const rclcpp::Node::SharedPtr & node, const std::string & topic, const rclcpp::QoS & qos)
  {
    if (subscription_ && topic == topic_) {
      return;
    }
    subscription_.reset();
    executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
    group_ = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
    rclcpp::SubscriptionOptions options;
    options.callback_group = group_;
    subscription_ = node->create_subscription<MsgT>(
      topic, qos,
      [this](ConstPtr message, const rclcpp::MessageInfo & info) {
        latest_ = message;
        received_ns_ = info.get_rmw_message_info().received_timestamp;
        if (received_ns_ <= 0) {
          received_ns_ = now_ns();
        }
        ++sequence_;
      },
      options);
    executor_->add_callback_group(group_, node->get_node_base_interface());
    topic_ = topic;
    latest_.reset();
    sequence_ = 0;
    consumed_sequence_ = 0;
  }

  /// Newest message received at most `max_age` ago, waiting up to `timeout` for one.
  ConstPtr fresh(std::chrono::milliseconds timeout, std::chrono::milliseconds max_age)
  {
    return wait_until(timeout, [this, max_age]() {
               return latest_ && now_ns() - received_ns_ <= to_ns(max_age);
             });
  }

  /// Newest message that arrived since the previous call, waiting up to `timeout`.
  ConstPtr next(std::chrono::milliseconds timeout)
  {
    auto message = wait_until(timeout, [this]() {return sequence_ > consumed_sequence_;});
    consumed_sequence_ = sequence_;
    return message;
  }

private:
  template<typename Ready>
  ConstPtr wait_until(std::chrono::milliseconds timeout, Ready ready)
  {
    if (!executor_) {
      return nullptr;
    }
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    executor_->spin_some();
    while (!ready()) {
      const auto now = std::chrono::steady_clock::now();
      if (now >= deadline) {
        return nullptr;
      }
      executor_->spin_once(deadline - now);
    }
    return latest_;
  }

  static std::int64_t now_ns()
  {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::system_clock::now().time_since_epoch()).count();
  }

  static std::int64_t to_ns(std::chrono::milliseconds duration)
  {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(duration).count();
  }

  std::string topic_;
  rclcpp::CallbackGroup::SharedPtr group_;
  std::shared_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
  typename rclcpp::Subscription<MsgT>::SharedPtr subscription_;
  ConstPtr latest_;
  std::int64_t received_ns_{0};
  std::uint64_t sequence_{0};
  std::uint64_t consumed_sequence_{0};
};

}  // namespace robot_actions
