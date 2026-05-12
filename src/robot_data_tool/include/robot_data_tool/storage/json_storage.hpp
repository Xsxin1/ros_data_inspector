#pragma once

#include <string>
#include <vector>

#include "robot_data_tool/models/data_point.hpp"

namespace robot_data_tool {

class JsonStorage {
public:
  bool save(const std::string &file_path, const std::vector<DataPoint> &points,
            std::string &error) const;
  bool load(const std::string &file_path, std::vector<DataPoint> &points,
            std::string &error) const;
};

} // namespace robot_data_tool
