#pragma once

#include <cstddef>
#include <deque>
#include <shared_mutex>
#include <vector>

#include "robot_data_tool/models/analysis_window.hpp"
#include "robot_data_tool/models/data_point.hpp"

namespace robot_data_tool {

class TimeSeriesBuffer {
public:
  explicit TimeSeriesBuffer(std::size_t max_size = 200000);

  void append(const DataPoint &point);
  void clear();
  void replaceAll(const std::vector<DataPoint> &points);

  std::size_t size() const;
  std::vector<DataSeriesKey> seriesKeys() const;
  std::vector<DataPoint> snapshot() const;
  std::vector<DataPoint> snapshot(const DataSeriesKey &key) const;
  std::vector<DataPoint> rangeQuery(const AnalysisWindow &window) const;
  std::vector<DataPoint> rangeQuery(const AnalysisWindow &window,
                                    const DataSeriesKey &key) const;

private:
  void trimIfNeeded();

  std::size_t max_size_;
  std::deque<DataPoint> data_;
  mutable std::shared_mutex mutex_;
};

} // namespace robot_data_tool
