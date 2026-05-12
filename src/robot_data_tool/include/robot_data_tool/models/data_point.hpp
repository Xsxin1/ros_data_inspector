#pragma once

#include <cstdint>
#include <string>

namespace robot_data_tool {

struct DataPoint {
  int64_t timestamp_ns{0};
  std::string topic_name;
  std::string field_path;
  double value{0.0};
};

struct DataSeriesKey {
  std::string topic_name;
  std::string field_path;
};

inline bool operator==(const DataSeriesKey &lhs,
                       const DataSeriesKey &rhs) {
  return lhs.topic_name == rhs.topic_name && lhs.field_path == rhs.field_path;
}

inline bool operator!=(const DataSeriesKey &lhs,
                       const DataSeriesKey &rhs) {
  return !(lhs == rhs);
}

inline DataSeriesKey seriesKeyFor(const DataPoint &point) {
  DataSeriesKey key;
  key.topic_name = point.topic_name;
  key.field_path = point.field_path;
  return key;
}

} // namespace robot_data_tool
