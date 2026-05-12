#include "robot_data_tool/analysis/sample_rate_estimator.hpp"

#include <algorithm>

namespace robot_data_tool {

std::optional<SampleRateEstimate>
SampleRateEstimator::estimate(const std::vector<DataPoint> &points) const {
  if (points.size() < 2) {
    return std::nullopt;
  }

  std::vector<double> deltas_ns;
  deltas_ns.reserve(points.size() - 1);
  int64_t last_valid_timestamp = points.front().timestamp_ns;
  for (std::size_t i = 1; i < points.size(); ++i) {
    const int64_t delta = points[i].timestamp_ns - last_valid_timestamp;
    if (delta > 0) {
      deltas_ns.push_back(static_cast<double>(delta));
      last_valid_timestamp = points[i].timestamp_ns;
    }
  }

  if (deltas_ns.empty()) {
    return std::nullopt;
  }

  std::sort(deltas_ns.begin(), deltas_ns.end());
  const std::size_t mid = deltas_ns.size() / 2;
  double median_delta_ns = deltas_ns[mid];
  if (deltas_ns.size() % 2 == 0) {
    median_delta_ns = (deltas_ns[mid - 1] + deltas_ns[mid]) / 2.0;
  }
  if (median_delta_ns <= 0.0) {
    return std::nullopt;
  }

  SampleRateEstimate estimate;
  estimate.median_delta_ns = median_delta_ns;
  estimate.sample_rate_hz = 1'000'000'000.0 / median_delta_ns;
  estimate.interval_count = deltas_ns.size();
  return estimate;
}

} // namespace robot_data_tool
