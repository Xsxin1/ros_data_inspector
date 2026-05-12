#include <gtest/gtest.h>

#include "robot_data_tool/analysis/sample_rate_estimator.hpp"

namespace {

robot_data_tool::DataPoint pointAt(int64_t timestamp_ns) {
  robot_data_tool::DataPoint point;
  point.timestamp_ns = timestamp_ns;
  return point;
}

} // namespace

TEST(SampleRateEstimator, EstimatesRateFromMedianTimestampDelta) {
  const std::vector<robot_data_tool::DataPoint> points = {
      pointAt(0), pointAt(10'000'000), pointAt(20'000'000),
      pointAt(30'000'000)};

  robot_data_tool::SampleRateEstimator estimator;
  const auto estimate = estimator.estimate(points);

  ASSERT_TRUE(estimate.has_value());
  EXPECT_DOUBLE_EQ(estimate->sample_rate_hz, 100.0);
  EXPECT_DOUBLE_EQ(estimate->median_delta_ns, 10'000'000.0);
  EXPECT_EQ(estimate->interval_count, 3u);
}

TEST(SampleRateEstimator, UsesMedianToIgnoreOneLargeSchedulingGap) {
  const std::vector<robot_data_tool::DataPoint> points = {
      pointAt(0), pointAt(10'000'000), pointAt(20'000'000),
      pointAt(520'000'000), pointAt(530'000'000)};

  robot_data_tool::SampleRateEstimator estimator;
  const auto estimate = estimator.estimate(points);

  ASSERT_TRUE(estimate.has_value());
  EXPECT_DOUBLE_EQ(estimate->sample_rate_hz, 100.0);
  EXPECT_DOUBLE_EQ(estimate->median_delta_ns, 10'000'000.0);
  EXPECT_EQ(estimate->interval_count, 4u);
}

TEST(SampleRateEstimator, IgnoresNonIncreasingTimestamps) {
  const std::vector<robot_data_tool::DataPoint> points = {
      pointAt(10), pointAt(10), pointAt(5), pointAt(20), pointAt(30)};

  robot_data_tool::SampleRateEstimator estimator;
  const auto estimate = estimator.estimate(points);

  ASSERT_TRUE(estimate.has_value());
  EXPECT_DOUBLE_EQ(estimate->median_delta_ns, 10.0);
  EXPECT_DOUBLE_EQ(estimate->sample_rate_hz, 100'000'000.0);
  EXPECT_EQ(estimate->interval_count, 2u);
}

TEST(SampleRateEstimator, ReturnsEmptyWhenThereAreNoPositiveIntervals) {
  const std::vector<robot_data_tool::DataPoint> points = {
      pointAt(10), pointAt(10), pointAt(5)};

  robot_data_tool::SampleRateEstimator estimator;

  EXPECT_FALSE(estimator.estimate(points).has_value());
}
