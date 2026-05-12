#include <gtest/gtest.h>

#include "robot_data_tool/core/time_series_buffer.hpp"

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

TEST(TimeSeriesBuffer, ListsSeriesInFirstSeenOrder) {
  robot_data_tool::TimeSeriesBuffer buffer;
  buffer.append(point("/a", "x", 10, 1.0));
  buffer.append(point("/b", "x", 20, 2.0));
  buffer.append(point("/a", "x", 30, 3.0));
  buffer.append(point("/a", "y", 40, 4.0));

  const auto series = buffer.seriesKeys();

  ASSERT_EQ(series.size(), 3u);
  EXPECT_EQ(series[0].topic_name, "/a");
  EXPECT_EQ(series[0].field_path, "x");
  EXPECT_EQ(series[1].topic_name, "/b");
  EXPECT_EQ(series[1].field_path, "x");
  EXPECT_EQ(series[2].topic_name, "/a");
  EXPECT_EQ(series[2].field_path, "y");
}

TEST(TimeSeriesBuffer, SizeReflectsTrimmedData) {
  robot_data_tool::TimeSeriesBuffer buffer(2);
  EXPECT_EQ(buffer.size(), 0u);

  buffer.append(point("/a", "x", 10, 1.0));
  buffer.append(point("/a", "x", 20, 2.0));
  buffer.append(point("/a", "x", 30, 3.0));

  EXPECT_EQ(buffer.size(), 2u);
}

TEST(TimeSeriesBuffer, SnapshotsOnlyTheRequestedSeries) {
  robot_data_tool::TimeSeriesBuffer buffer;
  buffer.append(point("/a", "x", 10, 1.0));
  buffer.append(point("/b", "x", 20, 2.0));
  buffer.append(point("/a", "x", 30, 3.0));

  robot_data_tool::DataSeriesKey key;
  key.topic_name = "/a";
  key.field_path = "x";
  const auto points = buffer.snapshot(key);

  ASSERT_EQ(points.size(), 2u);
  EXPECT_EQ(points[0].value, 1.0);
  EXPECT_EQ(points[1].value, 3.0);
}

TEST(TimeSeriesBuffer, RangeQueryFiltersByWindowAndSeries) {
  robot_data_tool::TimeSeriesBuffer buffer;
  buffer.append(point("/a", "x", 10, 1.0));
  buffer.append(point("/b", "x", 20, 2.0));
  buffer.append(point("/a", "x", 30, 3.0));
  buffer.append(point("/a", "x", 50, 5.0));

  robot_data_tool::AnalysisWindow window;
  window.start_time_ns = 15;
  window.end_time_ns = 40;
  robot_data_tool::DataSeriesKey key;
  key.topic_name = "/a";
  key.field_path = "x";

  const auto points = buffer.rangeQuery(window, key);

  ASSERT_EQ(points.size(), 1u);
  EXPECT_EQ(points[0].timestamp_ns, 30);
  EXPECT_EQ(points[0].value, 3.0);
}
