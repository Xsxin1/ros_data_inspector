#include "robot_data_tool/core/time_series_buffer.hpp"

#include <algorithm>
#include <mutex>

namespace robot_data_tool {

TimeSeriesBuffer::TimeSeriesBuffer(std::size_t max_size)
    : max_size_(max_size) {}

void TimeSeriesBuffer::append(const DataPoint &point) {
  std::unique_lock<std::shared_mutex> lock(mutex_);
  data_.push_back(point);
  trimIfNeeded();
}

void TimeSeriesBuffer::clear() {
  std::unique_lock<std::shared_mutex> lock(mutex_);
  data_.clear();
}

void TimeSeriesBuffer::replaceAll(const std::vector<DataPoint> &points) {
  std::unique_lock<std::shared_mutex> lock(mutex_);
  data_.assign(points.begin(), points.end());
  trimIfNeeded();
}

std::size_t TimeSeriesBuffer::size() const {
  std::shared_lock<std::shared_mutex> lock(mutex_);
  return data_.size();
}

std::vector<DataSeriesKey> TimeSeriesBuffer::seriesKeys() const {
  std::shared_lock<std::shared_mutex> lock(mutex_);
  std::vector<DataSeriesKey> keys;

  for (const auto &p : data_) {
    const auto key = seriesKeyFor(p);
    const auto found = std::find(keys.begin(), keys.end(), key);
    if (found == keys.end()) {
      keys.push_back(key);
    }
  }
  return keys;
}

std::vector<DataPoint> TimeSeriesBuffer::snapshot() const {
  std::shared_lock<std::shared_mutex> lock(mutex_);
  return std::vector<DataPoint>(data_.begin(), data_.end());
}

std::vector<DataPoint>
TimeSeriesBuffer::snapshot(const DataSeriesKey &key) const {
  std::shared_lock<std::shared_mutex> lock(mutex_);
  std::vector<DataPoint> out;

  for (const auto &p : data_) {
    if (seriesKeyFor(p) == key) {
      out.push_back(p);
    }
  }
  return out;
}

std::vector<DataPoint>
TimeSeriesBuffer::rangeQuery(const AnalysisWindow &window) const {
  std::shared_lock<std::shared_mutex> lock(mutex_);
  std::vector<DataPoint> out;
  out.reserve(data_.size());

  for (const auto &p : data_) {
    if (p.timestamp_ns >= window.start_time_ns &&
        p.timestamp_ns <= window.end_time_ns) {
      out.push_back(p);
    }
  }
  return out;
}

std::vector<DataPoint>
TimeSeriesBuffer::rangeQuery(const AnalysisWindow &window,
                             const DataSeriesKey &key) const {
  std::shared_lock<std::shared_mutex> lock(mutex_);
  std::vector<DataPoint> out;
  out.reserve(data_.size());

  for (const auto &p : data_) {
    if (seriesKeyFor(p) == key && p.timestamp_ns >= window.start_time_ns &&
        p.timestamp_ns <= window.end_time_ns) {
      out.push_back(p);
    }
  }
  return out;
}

void TimeSeriesBuffer::trimIfNeeded() {
  while (data_.size() > max_size_) {
    data_.pop_front();
  }
}

} // namespace robot_data_tool
