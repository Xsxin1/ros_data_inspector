#include <algorithm>
#include <chrono>
#include <string>
#include <thread>
#include <vector>

#include <gtest/gtest.h>
#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/executors/single_threaded_executor.hpp>
#include <rclcpp/serialization.hpp>
#include <rclcpp/serialized_message.hpp>
#include <std_msgs/msg/float64.hpp>

#include "robot_data_tool/models/topic_field_selection.hpp"
#include "robot_data_tool/ros/message_field_introspector.hpp"
#include "robot_data_tool/ros/ros_subscription_manager.hpp"

namespace {

std::vector<std::string> fieldPaths(
    const std::vector<robot_data_tool::NumericFieldInfo> &fields) {
  std::vector<std::string> out;
  out.reserve(fields.size());
  for (const auto &field : fields) {
    out.push_back(field.path);
  }
  return out;
}

bool containsPath(const std::vector<std::string> &paths,
                  const std::string &path) {
  return std::find(paths.begin(), paths.end(), path) != paths.end();
}

} // namespace

TEST(MessageFieldIntrospector, ListsScalarDataField) {
  robot_data_tool::MessageFieldIntrospector introspector;

  std::string error;
  const auto fields =
      introspector.listNumericFields("std_msgs/msg/Float64", error);

  EXPECT_TRUE(error.empty()) << error;
  ASSERT_EQ(fields.size(), 1u);
  EXPECT_EQ(fields.front().path, "data");
  EXPECT_EQ(fields.front().type, "float64");
}

TEST(MessageFieldIntrospector, ListsNestedNumericFields) {
  robot_data_tool::MessageFieldIntrospector introspector;

  std::string error;
  const auto fields =
      introspector.listNumericFields("geometry_msgs/msg/Twist", error);
  const auto paths = fieldPaths(fields);

  EXPECT_TRUE(error.empty()) << error;
  EXPECT_TRUE(containsPath(paths, "linear.x"));
  EXPECT_TRUE(containsPath(paths, "linear.y"));
  EXPECT_TRUE(containsPath(paths, "linear.z"));
  EXPECT_TRUE(containsPath(paths, "angular.x"));
  EXPECT_TRUE(containsPath(paths, "angular.y"));
  EXPECT_TRUE(containsPath(paths, "angular.z"));
}

TEST(DynamicMessageReader, ReadsScalarDataField) {
  std_msgs::msg::Float64 msg;
  msg.data = 42.5;

  rclcpp::SerializedMessage serialized;
  rclcpp::Serialization<std_msgs::msg::Float64> serializer;
  serializer.serialize_message(&msg, &serialized);

  robot_data_tool::DynamicMessageReader reader;
  std::string error;
  ASSERT_TRUE(reader.configure("std_msgs/msg/Float64", "data", error))
      << error;

  double value = 0.0;
  ASSERT_TRUE(reader.read(serialized, value, error)) << error;
  EXPECT_DOUBLE_EQ(value, 42.5);
}

TEST(DynamicMessageReader, ReadsNestedNumericField) {
  geometry_msgs::msg::Twist msg;
  msg.linear.x = 1.25;
  msg.angular.z = -3.5;

  rclcpp::SerializedMessage serialized;
  rclcpp::Serialization<geometry_msgs::msg::Twist> serializer;
  serializer.serialize_message(&msg, &serialized);

  robot_data_tool::DynamicMessageReader reader;
  std::string error;
  ASSERT_TRUE(reader.configure("geometry_msgs/msg/Twist", "linear.x", error))
      << error;

  double value = 0.0;
  ASSERT_TRUE(reader.read(serialized, value, error)) << error;
  EXPECT_DOUBLE_EQ(value, 1.25);
}

TEST(RosSubscriptionManager, GenericSubscriptionReadsNestedField) {
  if (!rclcpp::ok()) {
    int argc = 0;
    char **argv = nullptr;
    rclcpp::init(argc, argv);
  }

  auto node = std::make_shared<rclcpp::Node>(
      "robot_data_tool_generic_subscription_test");
  robot_data_tool::RosSubscriptionManager manager(node);

  robot_data_tool::TopicFieldSelection selection;
  selection.topic_name = "/robot_data_tool_test_twist";
  selection.message_type = "geometry_msgs/msg/Twist";
  selection.field_path = "linear.x";

  std::vector<robot_data_tool::DataPoint> points;
  std::string error;
  ASSERT_TRUE(manager.start(
      selection,
      [&points](const robot_data_tool::DataPoint &point) {
        points.push_back(point);
      },
      error))
      << error;

  auto publisher =
      node->create_publisher<geometry_msgs::msg::Twist>(selection.topic_name, 10);
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);

  geometry_msgs::msg::Twist msg;
  msg.linear.x = 7.5;
  for (int i = 0; i < 50 && points.empty(); ++i) {
    publisher->publish(msg);
    executor.spin_some();
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }

  manager.stop();
  executor.remove_node(node);
  rclcpp::shutdown();

  ASSERT_FALSE(points.empty());
  EXPECT_EQ(points.back().topic_name, selection.topic_name);
  EXPECT_EQ(points.back().field_path, selection.field_path);
  EXPECT_DOUBLE_EQ(points.back().value, 7.5);
}

TEST(RosSubscriptionManager, StartsMultipleTypedSubscriptions) {
  if (!rclcpp::ok()) {
    int argc = 0;
    char **argv = nullptr;
    rclcpp::init(argc, argv);
  }

  auto node = std::make_shared<rclcpp::Node>(
      "robot_data_tool_multi_subscription_test");
  robot_data_tool::RosSubscriptionManager manager(node);

  robot_data_tool::TopicFieldSelection first;
  first.topic_name = "/robot_data_tool_multi_first";
  first.message_type = "std_msgs/msg/Float64";
  first.field_path = "data";

  robot_data_tool::TopicFieldSelection second;
  second.topic_name = "/robot_data_tool_multi_second";
  second.message_type = "std_msgs/msg/Float64";
  second.field_path = "data";

  std::vector<robot_data_tool::DataPoint> points;
  std::string error;
  ASSERT_TRUE(manager.start(
      std::vector<robot_data_tool::TopicFieldSelection>{first, second},
      [&points](const robot_data_tool::DataPoint &point) {
        points.push_back(point);
      },
      error))
      << error;

  auto first_publisher =
      node->create_publisher<std_msgs::msg::Float64>(first.topic_name, 10);
  auto second_publisher =
      node->create_publisher<std_msgs::msg::Float64>(second.topic_name, 10);
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);

  std_msgs::msg::Float64 first_msg;
  first_msg.data = 10.5;
  std_msgs::msg::Float64 second_msg;
  second_msg.data = -2.25;
  auto has_first = [&points, &first]() {
    return std::find_if(points.begin(), points.end(),
                        [&first](const robot_data_tool::DataPoint &point) {
                          return point.topic_name == first.topic_name &&
                                 point.field_path == first.field_path &&
                                 point.value == 10.5;
                        }) != points.end();
  };
  auto has_second = [&points, &second]() {
    return std::find_if(points.begin(), points.end(),
                        [&second](const robot_data_tool::DataPoint &point) {
                          return point.topic_name == second.topic_name &&
                                 point.field_path == second.field_path &&
                                 point.value == -2.25;
                        }) != points.end();
  };
  for (int i = 0; i < 50 && (!has_first() || !has_second()); ++i) {
    first_publisher->publish(first_msg);
    second_publisher->publish(second_msg);
    executor.spin_some();
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }

  manager.stop();
  executor.remove_node(node);
  rclcpp::shutdown();

  EXPECT_TRUE(has_first());
  EXPECT_TRUE(has_second());
}

TEST(RosSubscriptionManager, StartsMultipleGenericFieldSubscriptions) {
  if (!rclcpp::ok()) {
    int argc = 0;
    char **argv = nullptr;
    rclcpp::init(argc, argv);
  }

  auto node = std::make_shared<rclcpp::Node>(
      "robot_data_tool_multi_generic_subscription_test");
  robot_data_tool::RosSubscriptionManager manager(node);

  robot_data_tool::TopicFieldSelection linear_x;
  linear_x.topic_name = "/robot_data_tool_multi_twist";
  linear_x.message_type = "geometry_msgs/msg/Twist";
  linear_x.field_path = "linear.x";

  robot_data_tool::TopicFieldSelection angular_z;
  angular_z.topic_name = "/robot_data_tool_multi_twist";
  angular_z.message_type = "geometry_msgs/msg/Twist";
  angular_z.field_path = "angular.z";

  std::vector<robot_data_tool::DataPoint> points;
  std::string error;
  ASSERT_TRUE(manager.start(
      std::vector<robot_data_tool::TopicFieldSelection>{linear_x, angular_z},
      [&points](const robot_data_tool::DataPoint &point) {
        points.push_back(point);
      },
      error))
      << error;

  auto publisher =
      node->create_publisher<geometry_msgs::msg::Twist>(linear_x.topic_name, 10);
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);

  geometry_msgs::msg::Twist msg;
  msg.linear.x = 4.0;
  msg.angular.z = -8.0;
  auto has_linear_x = [&points, &linear_x]() {
    return std::find_if(points.begin(), points.end(),
                        [&linear_x](const robot_data_tool::DataPoint &point) {
                          return point.topic_name == linear_x.topic_name &&
                                 point.field_path == linear_x.field_path &&
                                 point.value == 4.0;
                        }) != points.end();
  };
  auto has_angular_z = [&points, &angular_z]() {
    return std::find_if(points.begin(), points.end(),
                        [&angular_z](const robot_data_tool::DataPoint &point) {
                          return point.topic_name == angular_z.topic_name &&
                                 point.field_path == angular_z.field_path &&
                                 point.value == -8.0;
                        }) != points.end();
  };
  for (int i = 0; i < 50 && (!has_linear_x() || !has_angular_z()); ++i) {
    publisher->publish(msg);
    executor.spin_some();
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }

  manager.stop();
  executor.remove_node(node);
  rclcpp::shutdown();

  EXPECT_TRUE(has_linear_x());
  EXPECT_TRUE(has_angular_z());
}
