#include <gtest/gtest.h>

#include "robot_data_tool/gui/realtime_chart_series.hpp"

namespace {

robot_data_tool::DataPoint point(std::string topic, std::string field,
                                 int64_t timestamp_ns, double value) {
  robot_data_tool::DataPoint p;
  p.topic_name = std::move(topic);
  p.field_path = std::move(field);
  p.timestamp_ns = timestamp_ns;
  p.value = value;
  return p;
}

} // namespace

TEST(RealtimeChartSeries, SplitsInterleavedPointsBySeries) {
  const std::vector<robot_data_tool::DataPoint> points = {
      point("/a", "x", 0, 1.0), point("/b", "x", 1, 10.0),
      point("/a", "x", 2, 3.0), point("/b", "x", 3, 30.0)};

  const auto chart =
      robot_data_tool::buildRealtimeChartSeries(points, false, 2000);

  ASSERT_EQ(chart.series.size(), 2u);
  ASSERT_EQ(chart.series[0].values.size(), 2u);
  EXPECT_EQ(chart.series[0].key.topic_name, "/a");
  EXPECT_EQ(chart.series[0].values[0], 1.0);
  EXPECT_EQ(chart.series[0].values[1], 3.0);
  ASSERT_EQ(chart.series[1].values.size(), 2u);
  EXPECT_EQ(chart.series[1].key.topic_name, "/b");
  EXPECT_EQ(chart.series[1].values[0], 10.0);
  EXPECT_EQ(chart.series[1].values[1], 30.0);
  EXPECT_TRUE(chart.has_values);
  EXPECT_EQ(chart.max_visible_count, 2u);
  EXPECT_EQ(chart.min_value, 1.0);
  EXPECT_EQ(chart.max_value, 30.0);
}

TEST(RealtimeChartSeries, AppliesSlidingWindowPerSeries) {
  const std::vector<robot_data_tool::DataPoint> points = {
      point("/a", "x", 0, 1.0),  point("/b", "x", 1, 10.0),
      point("/a", "x", 2, 2.0),  point("/b", "x", 3, 20.0),
      point("/a", "x", 4, 3.0),  point("/b", "x", 5, 30.0)};

  const auto chart = robot_data_tool::buildRealtimeChartSeries(points, true, 2);

  ASSERT_EQ(chart.series.size(), 2u);
  ASSERT_EQ(chart.series[0].values.size(), 2u);
  EXPECT_EQ(chart.series[0].start_index, 1u);
  EXPECT_EQ(chart.series[0].values[0], 2.0);
  EXPECT_EQ(chart.series[0].values[1], 3.0);
  ASSERT_EQ(chart.series[1].values.size(), 2u);
  EXPECT_EQ(chart.series[1].start_index, 1u);
  EXPECT_EQ(chart.series[1].values[0], 20.0);
  EXPECT_EQ(chart.series[1].values[1], 30.0);
  EXPECT_EQ(chart.max_visible_count, 2u);
}
