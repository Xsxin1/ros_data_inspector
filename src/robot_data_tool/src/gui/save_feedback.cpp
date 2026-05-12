#include "robot_data_tool/gui/save_feedback.hpp"

namespace robot_data_tool {

QString formatSaveNoDataMessage(const QString &format_name) {
  return QString("当前没有数据可保存，%1 未保存").arg(format_name);
}

QString formatSaveSuccessMessage(const QString &format_name,
                                 const QString &file_path,
                                 std::size_t point_count) {
  return QString("已保存 %1: %2，共 %3 条数据")
      .arg(format_name, file_path)
      .arg(static_cast<qulonglong>(point_count));
}

QString formatSaveFailureMessage(const QString &format_name,
                                 const QString &error) {
  return QString("保存 %1 失败: %2").arg(format_name, error);
}

SaveFlowResult prepareSaveDataFlow(
    const QString &format_name, const std::function<QString()> &choose_path,
    const std::function<std::size_t()> &point_count) {
  const QString path = choose_path();
  if (path.isEmpty()) {
    return {};
  }

  const std::size_t count = point_count();
  if (count == 0) {
    SaveFlowResult result;
    result.outcome = SaveFlowOutcome::Empty;
    result.file_path = path;
    result.message = formatSaveNoDataMessage(format_name);
    return result;
  }

  SaveFlowResult result;
  result.outcome = SaveFlowOutcome::Ready;
  result.file_path = path;
  result.point_count = count;
  return result;
}

SaveFlowResult finishSaveDataFlow(const QString &format_name,
                                  const QString &file_path,
                                  std::size_t point_count, bool saved,
                                  const QString &error) {
  SaveFlowResult result;
  result.outcome = saved ? SaveFlowOutcome::Saved : SaveFlowOutcome::Failed;
  result.file_path = file_path;
  result.point_count = point_count;
  result.message =
      saved ? formatSaveSuccessMessage(format_name, file_path, point_count)
            : formatSaveFailureMessage(format_name, error);
  return result;
}

SaveFlowResult runSaveDataFlow(
    const QString &format_name, const std::function<QString()> &choose_path,
    const std::function<std::size_t()> &point_count,
    const std::function<bool(const QString &, std::string &)> &save) {
  const auto request =
      prepareSaveDataFlow(format_name, choose_path, point_count);
  if (request.outcome != SaveFlowOutcome::Ready) {
    return request;
  }

  std::string error;
  const bool saved = save(request.file_path, error);
  return finishSaveDataFlow(format_name, request.file_path,
                            request.point_count, saved,
                            QString::fromStdString(error));
}

} // namespace robot_data_tool
