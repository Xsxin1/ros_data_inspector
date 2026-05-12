#include <filesystem>
#include <fstream>

#include <gtest/gtest.h>
#include <rclcpp/rclcpp.hpp>

#include "robot_data_tool/app/main_controller.hpp"

namespace {

std::filesystem::path writeControllerSeriesCsv() {
  const auto path =
      std::filesystem::temp_directory_path() /
      "robot_data_tool_controller_series_test.csv";
  std::ofstream out(path);
  out << "timestamp_ns,topic_name,field_path,value\n";
  out << "0,/series_a,x,1\n";
  out << "10,/series_b,x,100\n";
  out << "20,/series_a,x,3\n";
  out << "30,/series_b,x,300\n";
  return path;
}

} // namespace

TEST(MainController, AnalyzesOnlyRequestedSeries) {
  if (!rclcpp::ok()) {
    int argc = 0;
    char **argv = nullptr;
    rclcpp::init(argc, argv);
  }

  auto node = std::make_shared<rclcpp::Node>(
      "robot_data_tool_controller_series_test");
  robot_data_tool::MainController controller(node);
  std::string error;
  ASSERT_TRUE(controller.loadCsv(writeControllerSeriesCsv().string(), error))
      << error;

  const auto saved_path =
      std::filesystem::temp_directory_path() /
      "robot_data_tool_controller_series_saved.csv";
  std::size_t saved_count = 0;
  ASSERT_TRUE(controller.saveCsv(saved_path.string(), error, &saved_count))
      << error;
  EXPECT_EQ(saved_count, 4u);

  const auto series = controller.availableSeries();
  ASSERT_EQ(series.size(), 2u);
  EXPECT_EQ(series[0].topic_name, "/series_a");
  EXPECT_EQ(series[0].field_path, "x");
  EXPECT_EQ(series[1].topic_name, "/series_b");
  EXPECT_EQ(series[1].field_path, "x");

  robot_data_tool::DataSeriesKey key;
  key.topic_name = "/series_a";
  key.field_path = "x";
  const auto points = controller.snapshot(key);
  ASSERT_EQ(points.size(), 2u);
  EXPECT_EQ(points[0].value, 1.0);
  EXPECT_EQ(points[1].value, 3.0);

  const auto stats = controller.statistics(key, 0, 20);
  EXPECT_EQ(stats.count, 2u);
  EXPECT_DOUBLE_EQ(stats.mean, 2.0);
  EXPECT_DOUBLE_EQ(stats.min, 1.0);
  EXPECT_DOUBLE_EQ(stats.max, 3.0);

  const auto noise = controller.noiseDistribution(key, 0, 20, 16);
  ASSERT_TRUE(noise.has_value());
  EXPECT_EQ(noise->histogram.bin_count, 16u);

  rclcpp::shutdown();
}
