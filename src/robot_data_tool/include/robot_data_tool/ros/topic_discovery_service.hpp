#pragma once

#include <memory>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include "robot_data_tool/models/topic_info.hpp"

namespace robot_data_tool {

class TopicDiscoveryService {
public:
  explicit TopicDiscoveryService(const rclcpp::Node::SharedPtr &node);

  std::vector<TopicInfo> listTopics() const;

private:
  rclcpp::Node::SharedPtr node_;
};

} // namespace robot_data_tool
