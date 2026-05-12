#include <memory>
#include <thread>

#include <QApplication>

#include <rclcpp/rclcpp.hpp>

#include "robot_data_tool/app/main_controller.hpp"
#include "robot_data_tool/gui/main_window.hpp"

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  QApplication app(argc, argv);

  auto node = std::make_shared<rclcpp::Node>("robot_data_tool_node");
  auto controller = std::make_shared<robot_data_tool::MainController>(node);
  robot_data_tool::MainWindow window(controller);
  window.show();

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);

  std::thread ros_thread([&executor]() { executor.spin(); });

  const int ret = app.exec();

  executor.cancel();
  if (ros_thread.joinable()) {
    ros_thread.join();
  }
  rclcpp::shutdown();
  return ret;
}
