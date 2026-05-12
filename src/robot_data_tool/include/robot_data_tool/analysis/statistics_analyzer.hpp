#pragma once

#include <vector>

#include "robot_data_tool/models/statistics_result.hpp"

namespace robot_data_tool {

class StatisticsAnalyzer {
public:
  StatisticsResult compute(const std::vector<double> &values) const;
};

} // namespace robot_data_tool
