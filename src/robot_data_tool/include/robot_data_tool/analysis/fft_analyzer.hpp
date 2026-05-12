#pragma once

#include <vector>

#include "robot_data_tool/models/spectrum_result.hpp"

namespace robot_data_tool {

class FftAnalyzer {
public:
  SpectrumResult compute(const std::vector<double> &values,
                         double sample_rate_hz) const;
};

} // namespace robot_data_tool
