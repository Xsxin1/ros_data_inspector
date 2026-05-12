#pragma once

#include <cstddef>

namespace robot_data_tool {

struct StatisticsResult {
  std::size_t count{0};
  double mean{0.0};
  double variance{0.0};
  double stddev{0.0};
  double min{0.0};
  double max{0.0};
  double median{0.0};
  double q1{0.0};
  double q3{0.0};
};

} // namespace robot_data_tool
