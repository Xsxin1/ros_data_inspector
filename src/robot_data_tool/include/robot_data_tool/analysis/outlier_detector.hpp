#pragma once

#include <vector>

#include "robot_data_tool/models/outlier_result.hpp"

namespace robot_data_tool {

class OutlierDetector {
public:
  OutlierResult detectByZScore(const std::vector<double> &values,
                               double threshold = 3.0) const;
};

} // namespace robot_data_tool
