#include "robot_data_tool/analysis/outlier_detector.hpp"

#include <cmath>

#include "robot_data_tool/analysis/statistics_analyzer.hpp"

namespace robot_data_tool {

OutlierResult OutlierDetector::detectByZScore(const std::vector<double> &values,
                                              double threshold) const {
  OutlierResult out;
  if (values.empty()) {
    return out;
  }

  const StatisticsAnalyzer stats_analyzer;
  const auto stats = stats_analyzer.compute(values);
  if (stats.stddev <= 1e-12) {
    return out;
  }

  for (std::size_t i = 0; i < values.size(); ++i) {
    const double z = std::abs((values[i] - stats.mean) / stats.stddev);
    if (z >= threshold) {
      out.indices.push_back(i);
      out.values.push_back(values[i]);
    }
  }
  return out;
}

} // namespace robot_data_tool
