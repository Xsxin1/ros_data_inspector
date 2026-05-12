#include "robot_data_tool/ros/topic_discovery_service.hpp"

#include <sstream>

namespace robot_data_tool {

TopicDiscoveryService::TopicDiscoveryService(
    const rclcpp::Node::SharedPtr &node)
    : node_(node) {}

std::vector<TopicInfo> TopicDiscoveryService::listTopics() const {
  std::vector<TopicInfo> out;
  const auto topics = node_->get_topic_names_and_types();
  out.reserve(topics.size());

  RCLCPP_INFO(node_->get_logger(),
              "[topics] ROS discovery returned %zu raw topic(s)",
              topics.size());

  for (const auto &kv : topics) {
    if (kv.second.empty()) {
      RCLCPP_WARN(node_->get_logger(),
                  "[topics] skipping topic '%s' because it has no type",
                  kv.first.c_str());
      continue;
    }

    std::ostringstream types;
    for (std::size_t i = 0; i < kv.second.size(); ++i) {
      if (i > 0) {
        types << ", ";
      }
      types << kv.second[i];
    }

    RCLCPP_INFO(node_->get_logger(), "[topics] raw topic '%s' type(s): %s",
                kv.first.c_str(), types.str().c_str());

    TopicInfo info;
    info.name = kv.first;
    info.type = kv.second.front();
    out.push_back(info);
  }

  RCLCPP_INFO(node_->get_logger(),
              "[topics] returning %zu topic(s) with at least one type",
              out.size());

  return out;
}

} // namespace robot_data_tool
