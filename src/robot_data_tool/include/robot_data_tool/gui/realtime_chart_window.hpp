#pragma once

#include <cstddef>

namespace robot_data_tool {

struct RealtimeChartWindow {
  std::size_t start_index{0};
  std::size_t count{0};
};

RealtimeChartWindow computeRealtimeChartWindow(
    std::size_t point_count, bool sliding_window_enabled,
    std::size_t window_point_count);

} // namespace robot_data_tool
