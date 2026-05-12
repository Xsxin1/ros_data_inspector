#include "robot_data_tool/gui/realtime_chart_series.hpp"

#include "robot_data_tool/gui/realtime_chart_window.hpp"

#include <algorithm>

namespace robot_data_tool {

RealtimeChartSeriesResult
buildRealtimeChartSeries(const std::vector<DataPoint> &points,
                         bool sliding_window_enabled,
                         std::size_t window_points) {
  RealtimeChartSeriesResult result;

  for (const auto &point : points) {
    const auto key = seriesKeyFor(point);
    auto series_it = std::find_if(
        result.series.begin(), result.series.end(),
        [&key](const RealtimeChartSeries &series) {
          return series.key == key;
        });
    if (series_it == result.series.end()) {
      RealtimeChartSeries series;
      series.key = key;
      result.series.push_back(std::move(series));
      series_it = result.series.end() - 1;
    }
    series_it->values.push_back(point.value);
  }

  for (auto &series : result.series) {
    const auto window = computeRealtimeChartWindow(
        series.values.size(), sliding_window_enabled, window_points);
    series.start_index = window.start_index;

    if (window.count == 0) {
      series.values.clear();
      continue;
    }

    const auto begin = series.values.begin() +
                       static_cast<std::ptrdiff_t>(window.start_index);
    const auto end =
        begin + static_cast<std::ptrdiff_t>(window.count);
    series.values = std::vector<double>(begin, end);
    result.max_visible_count =
        std::max(result.max_visible_count, series.values.size());

    for (const double value : series.values) {
      if (!result.has_values) {
        result.min_value = value;
        result.max_value = value;
        result.has_values = true;
      } else {
        result.min_value = std::min(result.min_value, value);
        result.max_value = std::max(result.max_value, value);
      }
    }
  }

  return result;
}

} // namespace robot_data_tool
