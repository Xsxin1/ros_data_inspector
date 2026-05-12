#pragma once

#include <vector>

namespace robot_data_tool {

struct SpectrumResult {
  std::vector<double> frequencies;
  std::vector<double> magnitudes;
  double dominant_frequency{0.0};
};

} // namespace robot_data_tool
