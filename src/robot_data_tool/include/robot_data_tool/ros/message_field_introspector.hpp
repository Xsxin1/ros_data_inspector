#pragma once

#include <memory>
#include <string>
#include <vector>

namespace rclcpp {
class SerializedMessage;
} // namespace rclcpp

namespace robot_data_tool {

struct NumericFieldInfo {
  std::string path;
  std::string type;
};

class MessageFieldIntrospector {
public:
  std::vector<NumericFieldInfo> listNumericFields(
      const std::string &message_type, std::string &error) const;
};

class DynamicMessageReader {
public:
  DynamicMessageReader();
  ~DynamicMessageReader();

  DynamicMessageReader(DynamicMessageReader &&) noexcept;
  DynamicMessageReader &operator=(DynamicMessageReader &&) noexcept;

  DynamicMessageReader(const DynamicMessageReader &) = delete;
  DynamicMessageReader &operator=(const DynamicMessageReader &) = delete;

  bool configure(const std::string &message_type,
                 const std::string &field_path, std::string &error);
  bool read(const rclcpp::SerializedMessage &serialized_message, double &value,
            std::string &error) const;

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

} // namespace robot_data_tool
