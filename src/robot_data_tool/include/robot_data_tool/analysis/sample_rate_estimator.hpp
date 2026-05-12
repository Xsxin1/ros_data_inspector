#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

#include "robot_data_tool/models/data_point.hpp"

namespace robot_data_tool {

struct SampleRateEstimate {
  double sample_rate_hz{0.0};
  double median_delta_ns{0.0};
  std::size_t interval_count{0};
};

class SampleRateEstimator {
public:
  std::optional<SampleRateEstimate>
  estimate(const std::vector<DataPoint> &points) const;
};

} // namespace robot_data_tool
