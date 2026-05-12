#pragma once

#include <cstdint>

namespace robot_data_tool {

struct AnalysisWindow {
  int64_t start_time_ns{0};
  int64_t end_time_ns{0};
};

} // namespace robot_data_tool
