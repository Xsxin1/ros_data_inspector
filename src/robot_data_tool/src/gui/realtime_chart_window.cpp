#include "robot_data_tool/gui/realtime_chart_window.hpp"

namespace robot_data_tool {

RealtimeChartWindow computeRealtimeChartWindow(
    std::size_t point_count, bool sliding_window_enabled,
    std::size_t window_point_count) {
  if (point_count == 0) {
    return {};
  }

  if (!sliding_window_enabled || window_point_count == 0 ||
      window_point_count >= point_count) {
    return {0, point_count};
  }

  return {point_count - window_point_count, window_point_count};
}

} // namespace robot_data_tool
