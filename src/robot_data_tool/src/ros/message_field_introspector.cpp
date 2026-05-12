#include "robot_data_tool/ros/message_field_introspector.hpp"

#include <cstdint>
#include <exception>
#include <sstream>

#include <rclcpp/serialization.hpp>
#include <rclcpp/serialized_message.hpp>
#include <rclcpp/typesupport_helpers.hpp>
#include <rcpputils/shared_library.hpp>
#include <rosidl_runtime_cpp/message_initialization.hpp>
#include <rosidl_typesupport_introspection_cpp/field_types.hpp>
#include <rosidl_typesupport_introspection_cpp/identifier.hpp>
#include <rosidl_typesupport_introspection_cpp/message_introspection.hpp>

namespace robot_data_tool {

namespace {

namespace introspection = rosidl_typesupport_introspection_cpp;

const introspection::MessageMembers *messageMembersFromHandle(
    const rosidl_message_type_support_t *type_support) {
  if (type_support == nullptr || type_support->data == nullptr) {
    return nullptr;
  }
  if (std::string(type_support->typesupport_identifier) !=
      introspection::typesupport_identifier) {
    return nullptr;
  }
  return static_cast<const introspection::MessageMembers *>(type_support->data);
}

bool isNumericType(uint8_t type_id) {
  switch (type_id) {
  case introspection::ROS_TYPE_FLOAT:
  case introspection::ROS_TYPE_DOUBLE:
  case introspection::ROS_TYPE_INT8:
  case introspection::ROS_TYPE_UINT8:
  case introspection::ROS_TYPE_INT16:
  case introspection::ROS_TYPE_UINT16:
  case introspection::ROS_TYPE_INT32:
  case introspection::ROS_TYPE_UINT32:
  case introspection::ROS_TYPE_INT64:
  case introspection::ROS_TYPE_UINT64:
    return true;
  default:
    return false;
  }
}

std::string numericTypeName(uint8_t type_id) {
  switch (type_id) {
  case introspection::ROS_TYPE_FLOAT:
    return "float32";
  case introspection::ROS_TYPE_DOUBLE:
    return "float64";
  case introspection::ROS_TYPE_INT8:
    return "int8";
  case introspection::ROS_TYPE_UINT8:
    return "uint8";
  case introspection::ROS_TYPE_INT16:
    return "int16";
  case introspection::ROS_TYPE_UINT16:
    return "uint16";
  case introspection::ROS_TYPE_INT32:
    return "int32";
  case introspection::ROS_TYPE_UINT32:
    return "uint32";
  case introspection::ROS_TYPE_INT64:
    return "int64";
  case introspection::ROS_TYPE_UINT64:
    return "uint64";
  default:
    return "unknown";
  }
}

std::string joinPath(const std::string &prefix, const char *name) {
  if (prefix.empty()) {
    return name == nullptr ? "" : std::string(name);
  }
  return prefix + "." + (name == nullptr ? "" : std::string(name));
}

std::vector<std::string> splitPath(const std::string &field_path) {
  std::vector<std::string> parts;
  std::stringstream ss(field_path);
  std::string part;
  while (std::getline(ss, part, '.')) {
    if (!part.empty()) {
      parts.push_back(part);
    }
  }
  return parts;
}

const introspection::MessageMember *findMember(
    const introspection::MessageMembers &members, const std::string &name) {
  for (uint32_t i = 0; i < members.member_count_; ++i) {
    const auto &member = members.members_[i];
    if (member.name_ != nullptr && name == member.name_) {
      return &member;
    }
  }
  return nullptr;
}

void collectNumericFields(const introspection::MessageMembers &members,
                          const std::string &prefix,
                          std::vector<NumericFieldInfo> &out) {
  for (uint32_t i = 0; i < members.member_count_; ++i) {
    const auto &member = members.members_[i];
    const std::string path = joinPath(prefix, member.name_);

    if (member.is_array_) {
      continue;
    }

    if (isNumericType(member.type_id_)) {
      out.push_back({path, numericTypeName(member.type_id_)});
      continue;
    }

    if (member.type_id_ == introspection::ROS_TYPE_MESSAGE &&
        member.members_ != nullptr) {
      const auto *nested_members = messageMembersFromHandle(member.members_);
      if (nested_members != nullptr) {
        collectNumericFields(*nested_members, path, out);
      }
    }
  }
}

bool resolveNumericFieldPath(
    const introspection::MessageMembers &root_members,
    const std::string &field_path,
    std::vector<const introspection::MessageMember *> &accessor,
    std::string &error) {
  accessor.clear();
  const auto parts = splitPath(field_path);
  if (parts.empty()) {
    error = "字段路径为空";
    return false;
  }

  const auto *members = &root_members;
  for (std::size_t i = 0; i < parts.size(); ++i) {
    const bool is_last = i + 1 == parts.size();
    const auto *member = findMember(*members, parts[i]);
    if (member == nullptr) {
      error = "字段不存在: " + field_path;
      return false;
    }
    if (member->is_array_) {
      error = "暂不支持数组字段: " + field_path;
      return false;
    }

    accessor.push_back(member);
    if (is_last) {
      if (!isNumericType(member->type_id_)) {
        error = "字段不是标量数值类型: " + field_path;
        return false;
      }
      return true;
    }

    if (member->type_id_ != introspection::ROS_TYPE_MESSAGE ||
        member->members_ == nullptr) {
      error = "字段路径中间节点不是消息类型: " + field_path;
      return false;
    }
    members = messageMembersFromHandle(member->members_);
    if (members == nullptr) {
      error = "无法读取嵌套字段 introspection 信息: " + field_path;
      return false;
    }
  }

  error = "字段路径解析失败: " + field_path;
  return false;
}

double readNumericValue(const void *field_memory, uint8_t type_id) {
  switch (type_id) {
  case introspection::ROS_TYPE_FLOAT:
    return static_cast<double>(*static_cast<const float *>(field_memory));
  case introspection::ROS_TYPE_DOUBLE:
    return *static_cast<const double *>(field_memory);
  case introspection::ROS_TYPE_INT8:
    return static_cast<double>(*static_cast<const int8_t *>(field_memory));
  case introspection::ROS_TYPE_UINT8:
    return static_cast<double>(*static_cast<const uint8_t *>(field_memory));
  case introspection::ROS_TYPE_INT16:
    return static_cast<double>(*static_cast<const int16_t *>(field_memory));
  case introspection::ROS_TYPE_UINT16:
    return static_cast<double>(*static_cast<const uint16_t *>(field_memory));
  case introspection::ROS_TYPE_INT32:
    return static_cast<double>(*static_cast<const int32_t *>(field_memory));
  case introspection::ROS_TYPE_UINT32:
    return static_cast<double>(*static_cast<const uint32_t *>(field_memory));
  case introspection::ROS_TYPE_INT64:
    return static_cast<double>(*static_cast<const int64_t *>(field_memory));
  case introspection::ROS_TYPE_UINT64:
    return static_cast<double>(*static_cast<const uint64_t *>(field_memory));
  default:
    return 0.0;
  }
}

double readAccessor(
    const void *message_memory,
    const std::vector<const introspection::MessageMember *> &accessor) {
  const auto *cursor = static_cast<const uint8_t *>(message_memory);
  for (std::size_t i = 0; i < accessor.size(); ++i) {
    const auto *member = accessor[i];
    const void *field_memory = cursor + member->offset_;
    if (i + 1 == accessor.size()) {
      return readNumericValue(field_memory, member->type_id_);
    }
    cursor = static_cast<const uint8_t *>(field_memory);
  }
  return 0.0;
}

class DynamicMessageInstance {
public:
  explicit DynamicMessageInstance(const introspection::MessageMembers &members)
      : members_(members), storage_(members.size_of_) {
    members_.init_function(storage_.data(),
                           rosidl_runtime_cpp::MessageInitialization::ALL);
  }

  ~DynamicMessageInstance() { members_.fini_function(storage_.data()); }

  void *data() { return storage_.data(); }

private:
  const introspection::MessageMembers &members_;
  std::vector<uint8_t> storage_;
};

} // namespace

struct DynamicMessageReader::Impl {
  std::shared_ptr<rcpputils::SharedLibrary> cpp_library;
  std::shared_ptr<rcpputils::SharedLibrary> introspection_library;
  const rosidl_message_type_support_t *cpp_type_support{nullptr};
  const introspection::MessageMembers *root_members{nullptr};
  std::unique_ptr<rclcpp::SerializationBase> serializer;
  std::vector<const introspection::MessageMember *> accessor;
};

std::vector<NumericFieldInfo> MessageFieldIntrospector::listNumericFields(
    const std::string &message_type, std::string &error) const {
  error.clear();

  try {
    auto library = rclcpp::get_typesupport_library(
        message_type, "rosidl_typesupport_introspection_cpp");
    const auto *type_support = rclcpp::get_typesupport_handle(
        message_type, "rosidl_typesupport_introspection_cpp", *library);
    const auto *members = messageMembersFromHandle(type_support);
    if (members == nullptr) {
      error = "无法读取消息 introspection 信息: " + message_type;
      return {};
    }

    std::vector<NumericFieldInfo> fields;
    collectNumericFields(*members, "", fields);
    return fields;
  } catch (const std::exception &e) {
    error = "加载消息类型失败: " + message_type + ": " + e.what();
    return {};
  }
}

DynamicMessageReader::DynamicMessageReader()
    : impl_(std::make_unique<Impl>()) {}

DynamicMessageReader::~DynamicMessageReader() = default;

DynamicMessageReader::DynamicMessageReader(DynamicMessageReader &&) noexcept =
    default;

DynamicMessageReader &
DynamicMessageReader::operator=(DynamicMessageReader &&) noexcept = default;

bool DynamicMessageReader::configure(const std::string &message_type,
                                     const std::string &field_path,
                                     std::string &error) {
  error.clear();

  auto next = std::make_unique<Impl>();
  try {
    next->cpp_library =
        rclcpp::get_typesupport_library(message_type, "rosidl_typesupport_cpp");
    next->cpp_type_support = rclcpp::get_typesupport_handle(
        message_type, "rosidl_typesupport_cpp", *next->cpp_library);

    next->introspection_library = rclcpp::get_typesupport_library(
        message_type, "rosidl_typesupport_introspection_cpp");
    const auto *introspection_type_support = rclcpp::get_typesupport_handle(
        message_type, "rosidl_typesupport_introspection_cpp",
        *next->introspection_library);
    next->root_members = messageMembersFromHandle(introspection_type_support);
    if (next->root_members == nullptr) {
      error = "无法读取消息 introspection 信息: " + message_type;
      return false;
    }
    if (!resolveNumericFieldPath(*next->root_members, field_path,
                                 next->accessor, error)) {
      return false;
    }

    next->serializer =
        std::make_unique<rclcpp::SerializationBase>(next->cpp_type_support);
  } catch (const std::exception &e) {
    error = "配置动态消息读取失败: " + message_type + ": " + e.what();
    return false;
  }

  impl_ = std::move(next);
  return true;
}

bool DynamicMessageReader::read(
    const rclcpp::SerializedMessage &serialized_message, double &value,
    std::string &error) const {
  error.clear();
  if (impl_->root_members == nullptr || impl_->serializer == nullptr ||
      impl_->accessor.empty()) {
    error = "动态消息读取器尚未配置";
    return false;
  }

  try {
    DynamicMessageInstance message(*impl_->root_members);
    impl_->serializer->deserialize_message(&serialized_message, message.data());
    value = readAccessor(message.data(), impl_->accessor);
    return true;
  } catch (const std::exception &e) {
    error = std::string("动态消息反序列化失败: ") + e.what();
    return false;
  }
}

} // namespace robot_data_tool
