#pragma once

#include <cstddef>
#include <functional>
#include <string>

#include <QString>

namespace robot_data_tool {

enum class SaveFlowOutcome {
  Canceled,
  Empty,
  Ready,
  Saved,
  Failed,
};

struct SaveFlowResult {
  SaveFlowOutcome outcome{SaveFlowOutcome::Canceled};
  QString file_path;
  QString message;
  std::size_t point_count{0};
};

QString formatSaveNoDataMessage(const QString &format_name);
QString formatSaveSuccessMessage(const QString &format_name,
                                 const QString &file_path,
                                 std::size_t point_count);
QString formatSaveFailureMessage(const QString &format_name,
                                 const QString &error);
SaveFlowResult prepareSaveDataFlow(
    const QString &format_name, const std::function<QString()> &choose_path,
    const std::function<std::size_t()> &point_count);
SaveFlowResult finishSaveDataFlow(const QString &format_name,
                                  const QString &file_path,
                                  std::size_t point_count, bool saved,
                                  const QString &error);
SaveFlowResult runSaveDataFlow(
    const QString &format_name, const std::function<QString()> &choose_path,
    const std::function<std::size_t()> &point_count,
    const std::function<bool(const QString &, std::string &)> &save);

} // namespace robot_data_tool
