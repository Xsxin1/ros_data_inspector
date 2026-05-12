#include <gtest/gtest.h>

#include "robot_data_tool/gui/histogram_chart_points.hpp"

TEST(HistogramChartPoints, ConvertsBinsToStepLinePoints) {
  robot_data_tool::NoiseHistogram histogram;
  histogram.bins = {{-1.0, 0.0, -0.5, 2}, {0.0, 1.0, 0.5, 3}};
  histogram.bin_count = histogram.bins.size();
  histogram.sample_count = 5;

  const auto points = robot_data_tool::buildHistogramStepPoints(histogram);

  ASSERT_EQ(points.size(), 7u);
  EXPECT_DOUBLE_EQ(points[0].x, -1.0);
  EXPECT_DOUBLE_EQ(points[0].y, 0.0);
  EXPECT_DOUBLE_EQ(points[1].x, -1.0);
  EXPECT_DOUBLE_EQ(points[1].y, 2.0);
  EXPECT_DOUBLE_EQ(points[2].x, 0.0);
  EXPECT_DOUBLE_EQ(points[2].y, 2.0);
  EXPECT_DOUBLE_EQ(points[3].x, 0.0);
  EXPECT_DOUBLE_EQ(points[3].y, 3.0);
  EXPECT_DOUBLE_EQ(points[4].x, 1.0);
  EXPECT_DOUBLE_EQ(points[4].y, 3.0);
  EXPECT_DOUBLE_EQ(points[5].x, 1.0);
  EXPECT_DOUBLE_EQ(points[5].y, 0.0);
  EXPECT_DOUBLE_EQ(points[6].x, -1.0);
  EXPECT_DOUBLE_EQ(points[6].y, 0.0);
}

TEST(HistogramChartPoints, FindsMaxCountForAutoscaling) {
  robot_data_tool::NoiseHistogram histogram;
  histogram.bins = {{-2.0, -1.0, -1.5, 1}, {-1.0, 0.0, -0.5, 7},
                    {0.0, 1.0, 0.5, 4}};

  EXPECT_DOUBLE_EQ(robot_data_tool::maxHistogramCount(histogram), 7.0);
}

TEST(HistogramChartPoints, HandlesEmptyHistogram) {
  const robot_data_tool::NoiseHistogram histogram;

  EXPECT_TRUE(robot_data_tool::buildHistogramStepPoints(histogram).empty());
  EXPECT_DOUBLE_EQ(robot_data_tool::maxHistogramCount(histogram), 0.0);
}
