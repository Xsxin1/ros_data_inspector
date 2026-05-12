#include "robot_data_tool/ros/ros_subscription_manager.hpp"

namespace robot_data_tool {

RosSubscriptionManager::RosSubscriptionManager(
    const rclcpp::Node::SharedPtr &node)
    : node_(node) {}

bool RosSubscriptionManager::start(
    const TopicFieldSelection &selection,
    const std::function<void(const DataPoint &)> &on_point,
    std::string &error) {
  return start(std::vector<TopicFieldSelection>{selection}, on_point, error);
}

bool RosSubscriptionManager::start(
    const std::vector<TopicFieldSelection> &selections,
    const std::function<void(const DataPoint &)> &on_point,
    std::string &error) {
  stop();
  error.clear();

  if (selections.empty()) {
    error = "请至少选择一个采集项";
    return false;
  }

  for (const auto &selection : selections) {
    bool ok = false;
    try {
      if (selection.field_path == "data" &&
          selection.message_type == "std_msgs/msg/Float32") {
        ok = startFloat32(selection, on_point);
      } else if (selection.field_path == "data" &&
                 selection.message_type == "std_msgs/msg/Float64") {
        ok = startFloat64(selection, on_point);
      } else if (selection.field_path == "data" &&
                 selection.message_type == "std_msgs/msg/Int32") {
        ok = startInt32(selection, on_point);
      } else if (selection.field_path == "data" &&
                 selection.message_type == "std_msgs/msg/Int64") {
        ok = startInt64(selection, on_point);
      } else {
        ok = startGeneric(selection, on_point, error);
      }
    } catch (const std::exception &e) {
      error = "创建订阅失败: " + selection.topic_name + " " +
              selection.field_path + ": " + e.what();
      stop();
      return false;
    }

    if (!ok) {
      if (error.empty()) {
        error = "订阅创建失败: " + selection.topic_name + " " +
                selection.field_path;
      }
      stop();
      return false;
    }
  }

  running_ = true;
  return true;
}

void RosSubscriptionManager::stop() {
  sub_f32_.clear();
  sub_f64_.clear();
  sub_i32_.clear();
  sub_i64_.clear();
  generic_sub_.clear();
  generic_reader_.clear();
  running_ = false;
}

bool RosSubscriptionManager::running() const { return running_; }

bool RosSubscriptionManager::startFloat32(
    const TopicFieldSelection &selection,
    const std::function<void(const DataPoint &)> &on_point) {
  auto cb = [selection, on_point](std_msgs::msg::Float32::ConstSharedPtr msg) {
    DataPoint p;
    p.timestamp_ns = rclcpp::Clock().now().nanoseconds();
    p.topic_name = selection.topic_name;
    p.field_path = selection.field_path;
    p.value = static_cast<double>(msg->data);
    on_point(p);
  };
  sub_f32_.push_back(node_->create_subscription<std_msgs::msg::Float32>(
      selection.topic_name, 10, cb));
  return true;
}

bool RosSubscriptionManager::startFloat64(
    const TopicFieldSelection &selection,
    const std::function<void(const DataPoint &)> &on_point) {
  auto cb = [selection, on_point](std_msgs::msg::Float64::ConstSharedPtr msg) {
    DataPoint p;
    p.timestamp_ns = rclcpp::Clock().now().nanoseconds();
    p.topic_name = selection.topic_name;
    p.field_path = selection.field_path;
    p.value = msg->data;
    on_point(p);
  };
  sub_f64_.push_back(node_->create_subscription<std_msgs::msg::Float64>(
      selection.topic_name, 10, cb));
  return true;
}

bool RosSubscriptionManager::startInt32(
    const TopicFieldSelection &selection,
    const std::function<void(const DataPoint &)> &on_point) {
  auto cb = [selection, on_point](std_msgs::msg::Int32::ConstSharedPtr msg) {
    DataPoint p;
    p.timestamp_ns = rclcpp::Clock().now().nanoseconds();
    p.topic_name = selection.topic_name;
    p.field_path = selection.field_path;
    p.value = static_cast<double>(msg->data);
    on_point(p);
  };
  sub_i32_.push_back(node_->create_subscription<std_msgs::msg::Int32>(
      selection.topic_name, 10, cb));
  return true;
}

bool RosSubscriptionManager::startInt64(
    const TopicFieldSelection &selection,
    const std::function<void(const DataPoint &)> &on_point) {
  auto cb = [selection, on_point](std_msgs::msg::Int64::ConstSharedPtr msg) {
    DataPoint p;
    p.timestamp_ns = rclcpp::Clock().now().nanoseconds();
    p.topic_name = selection.topic_name;
    p.field_path = selection.field_path;
    p.value = static_cast<double>(msg->data);
    on_point(p);
  };
  sub_i64_.push_back(node_->create_subscription<std_msgs::msg::Int64>(
      selection.topic_name, 10, cb));
  return true;
}

bool RosSubscriptionManager::startGeneric(
    const TopicFieldSelection &selection,
    const std::function<void(const DataPoint &)> &on_point,
    std::string &error) {
  auto reader = std::make_shared<DynamicMessageReader>();
  if (!reader->configure(selection.message_type, selection.field_path, error)) {
    return false;
  }

  auto cb = [selection, on_point, reader,
             node = node_](std::shared_ptr<rclcpp::SerializedMessage> msg) {
    double value = 0.0;
    std::string read_error;
    if (!reader->read(*msg, value, read_error)) {
      RCLCPP_WARN_THROTTLE(node->get_logger(), *node->get_clock(), 5000,
                           "Failed to read field '%s' from topic '%s': %s",
                           selection.field_path.c_str(),
                           selection.topic_name.c_str(), read_error.c_str());
      return;
    }

    DataPoint p;
    p.timestamp_ns = rclcpp::Clock().now().nanoseconds();
    p.topic_name = selection.topic_name;
    p.field_path = selection.field_path;
    p.value = value;
    on_point(p);
  };

  try {
    generic_sub_.push_back(node_->create_generic_subscription(
        selection.topic_name, selection.message_type, rclcpp::QoS(10), cb));
  } catch (const std::exception &e) {
    error = "创建动态订阅失败: " + std::string(e.what());
    return false;
  }

  generic_reader_.push_back(std::move(reader));
  return true;
}

} // namespace robot_data_tool
