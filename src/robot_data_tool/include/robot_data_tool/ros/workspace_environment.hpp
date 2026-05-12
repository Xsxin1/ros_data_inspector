#pragma once

#include <string>
#include <unordered_set>
#include <vector>

namespace robot_data_tool {

class WorkspaceEnvironment {
public:
  ~WorkspaceEnvironment();

  bool sourceSetupScript(const std::string &setup_script, std::string &error);

private:
  std::vector<void *> preloaded_library_handles_;
  std::unordered_set<std::string> preloaded_library_paths_;
};

} // namespace robot_data_tool
