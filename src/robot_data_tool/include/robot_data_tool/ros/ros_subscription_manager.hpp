#pragma once

#include <functional>
#include <memory>
#include <string>
#include <vector>

#include <rclcpp/generic_subscription.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/int32.hpp>
#include <std_msgs/msg/int64.hpp>

#include "robot_data_tool/models/data_point.hpp"
#include "robot_data_tool/models/topic_field_selection.hpp"
#include "robot_data_tool/ros/message_field_introspector.hpp"

namespace robot_data_tool {

class RosSubscriptionManager {
public:
  explicit RosSubscriptionManager(const rclcpp::Node::SharedPtr &node);

  bool start(const TopicFieldSelection &selection,
             const std::function<void(const DataPoint &)> &on_point,
             std::string &error);
  bool start(const std::vector<TopicFieldSelection> &selections,
             const std::function<void(const DataPoint &)> &on_point,
             std::string &error);
  void stop();
  bool running() const;

private:
  bool startFloat32(const TopicFieldSelection &selection,
                    const std::function<void(const DataPoint &)> &on_point);
  bool startFloat64(const TopicFieldSelection &selection,
                    const std::function<void(const DataPoint &)> &on_point);
  bool startInt32(const TopicFieldSelection &selection,
                  const std::function<void(const DataPoint &)> &on_point);
  bool startInt64(const TopicFieldSelection &selection,
                  const std::function<void(const DataPoint &)> &on_point);
  bool startGeneric(const TopicFieldSelection &selection,
                    const std::function<void(const DataPoint &)> &on_point,
                    std::string &error);

  rclcpp::Node::SharedPtr node_;
  bool running_{false};

  std::vector<rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr>
      sub_f32_;
  std::vector<rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr>
      sub_f64_;
  std::vector<rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr> sub_i32_;
  std::vector<rclcpp::Subscription<std_msgs::msg::Int64>::SharedPtr> sub_i64_;
  std::vector<rclcpp::GenericSubscription::SharedPtr> generic_sub_;
  std::vector<std::shared_ptr<DynamicMessageReader>> generic_reader_;
};

} // namespace robot_data_tool
