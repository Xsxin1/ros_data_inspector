#pragma once

#include <cstddef>
#include <vector>

namespace robot_data_tool {

struct OutlierResult {
  std::vector<std::size_t> indices;
  std::vector<double> values;
};

} // namespace robot_data_tool
