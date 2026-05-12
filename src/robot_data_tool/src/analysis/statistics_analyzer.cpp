#include "robot_data_tool/analysis/statistics_analyzer.hpp"

#include <algorithm>
#include <cmath>
#include <numeric>

namespace robot_data_tool {

namespace {

double percentileFromSorted(const std::vector<double> &sorted, double p) {
  if (sorted.empty()) {
    return 0.0;
  }
  const double idx = p * static_cast<double>(sorted.size() - 1);
  const auto lo = static_cast<std::size_t>(std::floor(idx));
  const auto hi = static_cast<std::size_t>(std::ceil(idx));
  if (lo == hi) {
    return sorted[lo];
  }
  const double t = idx - static_cast<double>(lo);
  return sorted[lo] * (1.0 - t) + sorted[hi] * t;
}

} // namespace

StatisticsResult
StatisticsAnalyzer::compute(const std::vector<double> &values) const {
  StatisticsResult out;
  out.count = values.size();
  if (values.empty()) {
    return out;
  }

  const double sum = std::accumulate(values.begin(), values.end(), 0.0);
  out.mean = sum / static_cast<double>(values.size());

  double sq_sum = 0.0;
  for (const double v : values) {
    const double d = v - out.mean;
    sq_sum += d * d;
  }
  out.variance = sq_sum / static_cast<double>(values.size());
  out.stddev = std::sqrt(out.variance);

  auto sorted = values;
  std::sort(sorted.begin(), sorted.end());
  out.min = sorted.front();
  out.max = sorted.back();
  out.median = percentileFromSorted(sorted, 0.5);
  out.q1 = percentileFromSorted(sorted, 0.25);
  out.q3 = percentileFromSorted(sorted, 0.75);
  return out;
}

} // namespace robot_data_tool
