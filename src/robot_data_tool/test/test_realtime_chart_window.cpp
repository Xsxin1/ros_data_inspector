#include <gtest/gtest.h>

#include "robot_data_tool/gui/realtime_chart_window.hpp"

TEST(RealtimeChartWindow, UsesAllPointsWhenSlidingWindowDisabled) {
  const auto window =
      robot_data_tool::computeRealtimeChartWindow(5000, false, 2000);

  EXPECT_EQ(window.start_index, 0u);
  EXPECT_EQ(window.count, 5000u);
}

TEST(RealtimeChartWindow, KeepsRecentPointsWhenSlidingWindowEnabled) {
  const auto window =
      robot_data_tool::computeRealtimeChartWindow(5000, true, 2000);

  EXPECT_EQ(window.start_index, 3000u);
  EXPECT_EQ(window.count, 2000u);
}

TEST(RealtimeChartWindow, UsesAllPointsWhenWindowIsLargerThanData) {
  const auto window =
      robot_data_tool::computeRealtimeChartWindow(120, true, 2000);

  EXPECT_EQ(window.start_index, 0u);
  EXPECT_EQ(window.count, 120u);
}

TEST(RealtimeChartWindow, TreatsZeroWindowAsAllPoints) {
  const auto window =
      robot_data_tool::computeRealtimeChartWindow(120, true, 0);

  EXPECT_EQ(window.start_index, 0u);
  EXPECT_EQ(window.count, 120u);
}
