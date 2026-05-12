#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <string>
#include <utility>

#include <dlfcn.h>
#include <gtest/gtest.h>

#include "robot_data_tool/ros/workspace_environment.hpp"

namespace {

class ScopedEnvVar {
public:
  explicit ScopedEnvVar(std::string name) : name_(std::move(name)) {
    const char *value = std::getenv(name_.c_str());
    if (value != nullptr) {
      had_value_ = true;
      value_ = value;
    }
  }

  ~ScopedEnvVar() {
    if (had_value_) {
      setenv(name_.c_str(), value_.c_str(), 1);
    } else {
      unsetenv(name_.c_str());
    }
  }

private:
  std::string name_;
  bool had_value_{false};
  std::string value_;
};

} // namespace

TEST(WorkspaceEnvironment, SourcesSetupScriptIntoCurrentProcess) {
  ScopedEnvVar restore_ament("AMENT_PREFIX_PATH");
  ScopedEnvVar restore_ld("LD_LIBRARY_PATH");

  setenv("AMENT_PREFIX_PATH", "/base_ws/install", 1);
  setenv("LD_LIBRARY_PATH", "/base_ws/install/lib", 1);

  const auto temp_dir =
      std::filesystem::temp_directory_path() /
      "robot_data_tool_workspace_environment_test";
  std::filesystem::create_directories(temp_dir);
  const auto setup_script = temp_dir / "setup.bash";

  {
    std::ofstream script(setup_script);
    script << "export AMENT_PREFIX_PATH=\"/custom_ws/install:${AMENT_PREFIX_PATH}\"\n";
    script << "export LD_LIBRARY_PATH=\"/custom_ws/install/lib:${LD_LIBRARY_PATH}\"\n";
    script << "export ROBOT_DATA_TOOL_TEST_IGNORED=\"not-imported\"\n";
  }

  robot_data_tool::WorkspaceEnvironment environment;
  std::string error;
  ASSERT_TRUE(environment.sourceSetupScript(setup_script.string(), error))
      << error;

  ASSERT_NE(std::getenv("AMENT_PREFIX_PATH"), nullptr);
  ASSERT_NE(std::getenv("LD_LIBRARY_PATH"), nullptr);
  EXPECT_STREQ(std::getenv("AMENT_PREFIX_PATH"),
               "/custom_ws/install:/base_ws/install");
  EXPECT_STREQ(std::getenv("LD_LIBRARY_PATH"),
               "/custom_ws/install/lib:/base_ws/install/lib");
  EXPECT_EQ(std::getenv("ROBOT_DATA_TOOL_TEST_IGNORED"), nullptr);

  std::filesystem::remove(setup_script);
  std::filesystem::remove(temp_dir);
}

TEST(WorkspaceEnvironment, RejectsMissingSetupScript) {
  robot_data_tool::WorkspaceEnvironment environment;
  std::string error;

  EXPECT_FALSE(environment.sourceSetupScript(
      "/tmp/robot_data_tool_missing_setup.bash", error));
  EXPECT_NE(error.find("不存在"), std::string::npos) << error;
}

TEST(WorkspaceEnvironment, PreloadsRuntimeTypesupportLibrariesByAbsolutePath) {
  ScopedEnvVar restore_ld("LD_LIBRARY_PATH");
  unsetenv("LD_LIBRARY_PATH");

  const auto temp_dir =
      std::filesystem::temp_directory_path() /
      "robot_data_tool_workspace_environment_preload_test";
  const auto lib_dir = temp_dir / "lib";
  std::filesystem::create_directories(lib_dir);

  const std::string lib_name =
      "librobot_data_tool_preload_test__rosidl_typesupport_fastrtps_cpp.so";
  const auto source_file = temp_dir / "preload_test.c";
  const auto library_file = lib_dir / lib_name;
  const auto setup_script = temp_dir / "setup.bash";

  {
    std::ofstream source(source_file);
    source << "int robot_data_tool_preload_test_symbol(void) { return 7; }\n";
  }
  const std::string compile_command =
      "cc -shared -fPIC -Wl,-soname," + lib_name + " -o " +
      library_file.string() + " " + source_file.string();
  ASSERT_EQ(std::system(compile_command.c_str()), 0);

  void *before = dlopen(lib_name.c_str(), RTLD_NOW | RTLD_GLOBAL);
  ASSERT_EQ(before, nullptr) << "test library unexpectedly visible by name";

  {
    std::ofstream script(setup_script);
    script << "export LD_LIBRARY_PATH=\"" << lib_dir.string()
           << ":${LD_LIBRARY_PATH}\"\n";
  }

  robot_data_tool::WorkspaceEnvironment environment;
  std::string error;
  ASSERT_TRUE(environment.sourceSetupScript(setup_script.string(), error))
      << error;

  void *after = dlopen(lib_name.c_str(), RTLD_NOW | RTLD_GLOBAL);
  ASSERT_NE(after, nullptr) << dlerror();
  dlclose(after);

  std::filesystem::remove(library_file);
  std::filesystem::remove(source_file);
  std::filesystem::remove(setup_script);
  std::filesystem::remove(lib_dir);
  std::filesystem::remove(temp_dir);
}
