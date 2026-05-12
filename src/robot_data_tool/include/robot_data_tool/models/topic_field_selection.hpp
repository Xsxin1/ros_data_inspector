#pragma once

#include <string>

namespace robot_data_tool {

struct TopicFieldSelection {
  std::string topic_name;
  std::string message_type;
  std::string field_path;
};

} // namespace robot_data_tool
