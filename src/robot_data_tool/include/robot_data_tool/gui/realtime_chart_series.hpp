#pragma once

#include <cstddef>
#include <vector>

#include "robot_data_tool/models/data_point.hpp"

namespace robot_data_tool {

struct RealtimeChartSeries {
  DataSeriesKey key;
  std::size_t start_index{0};
  std::vector<double> values;
};

struct RealtimeChartSeriesResult {
  std::vector<RealtimeChartSeries> series;
  bool has_values{false};
  std::size_t max_visible_count{0};
  double min_value{0.0};
  double max_value{0.0};
};

RealtimeChartSeriesResult
buildRealtimeChartSeries(const std::vector<DataPoint> &points,
                         bool sliding_window_enabled,
                         std::size_t window_points);

} // namespace robot_data_tool
