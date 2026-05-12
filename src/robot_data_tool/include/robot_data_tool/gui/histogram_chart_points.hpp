#pragma once

#include <vector>

#include "robot_data_tool/analysis/noise_distribution_analyzer.hpp"

namespace robot_data_tool {

struct HistogramChartPoint {
  double x{0.0};
  double y{0.0};
};

std::vector<HistogramChartPoint>
buildHistogramStepPoints(const NoiseHistogram &histogram);

double maxHistogramCount(const NoiseHistogram &histogram);

} // namespace robot_data_tool
