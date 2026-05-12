#include "robot_data_tool/ros/workspace_environment.hpp"

#include <array>
#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <string>
#include <unordered_set>
#include <utility>
#include <vector>

#include <dlfcn.h>
#include <sys/wait.h>

namespace robot_data_tool {

namespace {

std::string shellQuote(const std::string &value) {
  std::string quoted = "'";
  for (const char c : value) {
    if (c == '\'') {
      quoted += "'\\''";
    } else {
      quoted.push_back(c);
    }
  }
  quoted += "'";
  return quoted;
}

std::string readCommandOutput(const std::string &command, int &status) {
  std::string output;
  std::array<char, 4096> buffer{};

  FILE *pipe = popen(command.c_str(), "r");
  if (pipe == nullptr) {
    status = -1;
    return output;
  }

  while (true) {
    const std::size_t n = std::fread(buffer.data(), 1, buffer.size(), pipe);
    if (n > 0) {
      output.append(buffer.data(), n);
    }
    if (n < buffer.size()) {
      if (std::feof(pipe) != 0) {
        break;
      }
      if (std::ferror(pipe) != 0) {
        break;
      }
    }
  }

  status = pclose(pipe);
  return output;
}

bool commandSucceeded(int status, std::string &detail) {
  if (status == -1) {
    detail = "无法启动 bash";
    return false;
  }
  if (WIFEXITED(status) && WEXITSTATUS(status) == 0) {
    return true;
  }
  if (WIFEXITED(status)) {
    detail = "bash 退出码: " + std::to_string(WEXITSTATUS(status));
    return false;
  }
  if (WIFSIGNALED(status)) {
    detail = "bash 被信号中断: " + std::to_string(WTERMSIG(status));
    return false;
  }
  detail = "bash 执行状态未知";
  return false;
}

const std::unordered_set<std::string> &importedVariables() {
  static const std::unordered_set<std::string> names = {
      "AMENT_PREFIX_PATH",
      "COLCON_PREFIX_PATH",
      "CMAKE_PREFIX_PATH",
      "LD_LIBRARY_PATH",
      "LIBRARY_PATH",
      "PATH",
      "PKG_CONFIG_PATH",
      "PYTHONPATH",
      "ROS_DISTRO",
      "ROS_LOCALHOST_ONLY",
      "ROS_PACKAGE_PATH",
      "ROS_PYTHON_VERSION",
      "ROS_VERSION",
      "RMW_IMPLEMENTATION",
  };
  return names;
}

std::vector<std::pair<std::string, std::string>>
parseEnvironmentBlock(const std::string &block) {
  std::vector<std::pair<std::string, std::string>> entries;

  std::size_t start = 0;
  while (start < block.size()) {
    const std::size_t end = block.find('\0', start);
    const std::size_t entry_end = end == std::string::npos ? block.size() : end;
    const std::string entry = block.substr(start, entry_end - start);
    const std::size_t sep = entry.find('=');
    if (sep != std::string::npos && sep > 0) {
      entries.emplace_back(entry.substr(0, sep), entry.substr(sep + 1));
    }
    if (end == std::string::npos) {
      break;
    }
    start = end + 1;
  }

  return entries;
}

std::vector<std::string> splitPathList(const std::string &path_list) {
  std::vector<std::string> paths;

  std::size_t start = 0;
  while (start <= path_list.size()) {
    const std::size_t end = path_list.find(':', start);
    const std::size_t entry_end =
        end == std::string::npos ? path_list.size() : end;
    if (entry_end > start) {
      paths.push_back(path_list.substr(start, entry_end - start));
    }
    if (end == std::string::npos) {
      break;
    }
    start = end + 1;
  }

  return paths;
}

std::vector<std::string> newPathEntries(const std::string &before,
                                        const std::string &after) {
  const auto before_entries = splitPathList(before);
  const auto after_entries = splitPathList(after);
  std::unordered_set<std::string> seen_before(before_entries.begin(),
                                              before_entries.end());
  std::unordered_set<std::string> seen_after;
  std::vector<std::string> added;

  for (const auto &entry : after_entries) {
    if (seen_before.find(entry) != seen_before.end()) {
      continue;
    }
    if (!seen_after.insert(entry).second) {
      continue;
    }
    added.push_back(entry);
  }

  return added;
}

bool isRosTypesupportLibrary(const std::filesystem::path &path) {
  const std::string filename = path.filename().string();
  return filename.rfind("lib", 0) == 0 &&
         filename.find("__rosidl_typesupport_") != std::string::npos &&
         filename.find(".so") != std::string::npos;
}

std::vector<std::filesystem::path> findRosTypesupportLibraries(
    const std::vector<std::string> &library_dirs) {
  std::vector<std::filesystem::path> libraries;

  for (const auto &dir : library_dirs) {
    std::error_code ec;
    if (!std::filesystem::is_directory(dir, ec)) {
      continue;
    }

    for (const auto &entry : std::filesystem::directory_iterator(dir, ec)) {
      if (ec) {
        break;
      }
      if (!entry.is_regular_file(ec) || ec) {
        ec.clear();
        continue;
      }
      if (isRosTypesupportLibrary(entry.path())) {
        libraries.push_back(entry.path());
      }
    }
  }

  std::sort(libraries.begin(), libraries.end());
  return libraries;
}

std::string currentEnvValue(const char *name) {
  const char *value = std::getenv(name);
  return value == nullptr ? std::string() : std::string(value);
}

} // namespace

WorkspaceEnvironment::~WorkspaceEnvironment() {
  for (auto it = preloaded_library_handles_.rbegin();
       it != preloaded_library_handles_.rend(); ++it) {
    dlclose(*it);
  }
}

bool WorkspaceEnvironment::sourceSetupScript(const std::string &setup_script,
                                             std::string &error) {
  error.clear();
  const std::string previous_library_path = currentEnvValue("LD_LIBRARY_PATH");

  const std::filesystem::path script_path(setup_script);
  if (setup_script.empty()) {
    error = "setup 脚本路径为空";
    return false;
  }
  if (!std::filesystem::exists(script_path)) {
    error = "setup 脚本不存在: " + setup_script;
    return false;
  }
  if (!std::filesystem::is_regular_file(script_path)) {
    error = "setup 路径不是文件: " + setup_script;
    return false;
  }

  const std::string command =
      "/usr/bin/env bash -c 'source \"$1\" >/dev/null && env -0' "
      "robot_data_tool_source " +
      shellQuote(script_path.string());

  int status = 0;
  const std::string env_block = readCommandOutput(command, status);

  std::string status_detail;
  if (!commandSucceeded(status, status_detail)) {
    error = "source setup 脚本失败: " + setup_script + " (" + status_detail + ")";
    return false;
  }

  const auto &allowlist = importedVariables();
  std::string sourced_library_path;
  bool imported_any = false;
  const auto env_entries = parseEnvironmentBlock(env_block);
  for (const auto &[name, value] : env_entries) {
    if (allowlist.find(name) == allowlist.end()) {
      continue;
    }
    setenv(name.c_str(), value.c_str(), 1);
    if (name == "LD_LIBRARY_PATH") {
      sourced_library_path = value;
    }
    imported_any = true;
  }

  if (!imported_any) {
    error = "setup 脚本未导出可识别的 ROS 环境变量: " + setup_script;
    return false;
  }

  const auto added_library_dirs =
      newPathEntries(previous_library_path, sourced_library_path);
  const auto typesupport_libraries =
      findRosTypesupportLibraries(added_library_dirs);

  std::vector<std::filesystem::path> pending;
  pending.reserve(typesupport_libraries.size());
  for (const auto &library : typesupport_libraries) {
    if (preloaded_library_paths_.find(library.string()) ==
        preloaded_library_paths_.end()) {
      pending.push_back(library);
    }
  }

  while (!pending.empty()) {
    std::vector<std::filesystem::path> failed;
    std::size_t loaded_this_pass = 0;

    for (const auto &library : pending) {
      dlerror();
      void *handle = dlopen(library.string().c_str(), RTLD_LAZY | RTLD_GLOBAL);
      if (handle == nullptr) {
        failed.push_back(library);
        continue;
      }
      preloaded_library_handles_.push_back(handle);
      preloaded_library_paths_.insert(library.string());
      ++loaded_this_pass;
    }

    if (loaded_this_pass == 0) {
      break;
    }
    pending = std::move(failed);
  }

  return true;
}

} // namespace robot_data_tool
