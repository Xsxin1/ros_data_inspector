#include "robot_data_tool/gui/histogram_chart_points.hpp"

#include <algorithm>

namespace robot_data_tool {

std::vector<HistogramChartPoint>
buildHistogramStepPoints(const NoiseHistogram &histogram) {
  if (histogram.bins.empty()) {
    return {};
  }

  std::vector<HistogramChartPoint> points;
  points.reserve(histogram.bins.size() * 3 + 2);
  points.push_back({histogram.bins.front().lower_bound, 0.0});

  for (const auto &bin : histogram.bins) {
    const double count = static_cast<double>(bin.count);
    if (points.back().x != bin.lower_bound || points.back().y != count) {
      points.push_back({bin.lower_bound, count});
    }
    points.push_back({bin.upper_bound, count});
  }

  points.push_back({histogram.bins.back().upper_bound, 0.0});
  points.push_back({histogram.bins.front().lower_bound, 0.0});
  return points;
}

double maxHistogramCount(const NoiseHistogram &histogram) {
  const auto max_it = std::max_element(
      histogram.bins.begin(), histogram.bins.end(),
      [](const NoiseHistogramBin &lhs, const NoiseHistogramBin &rhs) {
        return lhs.count < rhs.count;
      });
  if (max_it == histogram.bins.end()) {
    return 0.0;
  }
  return static_cast<double>(max_it->count);
}

} // namespace robot_data_tool
