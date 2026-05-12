#include "robot_data_tool/app/main_controller.hpp"

#include <algorithm>

namespace robot_data_tool {

MainController::MainController(const rclcpp::Node::SharedPtr &node,
                               QObject *parent)
    : QObject(parent), node_(node), buffer_(200000), topic_discovery_(node),
      subscription_manager_(node) {}

std::vector<TopicInfo> MainController::refreshTopics() {
  return topic_discovery_.listTopics();
}

std::vector<NumericFieldInfo> MainController::numericFieldsForType(
    const std::string &message_type, std::string &error) const {
  return message_field_introspector_.listNumericFields(message_type, error);
}

bool MainController::sourceWorkspace(const std::string &setup_script,
                                     std::string &error) {
  return workspace_environment_.sourceSetupScript(setup_script, error);
}

bool MainController::startAcquisition(const TopicFieldSelection &selection,
                                      std::string &error) {
  return startAcquisition(std::vector<TopicFieldSelection>{selection}, error);
}

bool MainController::startAcquisition(
    const std::vector<TopicFieldSelection> &selections, std::string &error) {
  if (selections.empty()) {
    error = "请至少添加一个采集项";
    return false;
  }

  for (const auto &selection : selections) {
    std::string fields_error;
    const auto fields =
        numericFieldsForType(selection.message_type, fields_error);
    if (fields.empty()) {
      error = fields_error.empty()
                  ? "该消息类型没有可采集的标量数值字段: " +
                        selection.message_type
                  : fields_error;
      error += " (" + selection.topic_name + ")";
      return false;
    }

    const auto selected_field =
        std::find_if(fields.begin(), fields.end(),
                     [&selection](const NumericFieldInfo &field) {
                       return field.path == selection.field_path;
                     });
    if (selected_field == fields.end()) {
      error = "该消息类型中找不到字段: " + selection.field_path + " (" +
              selection.topic_name + ")";
      return false;
    }
  }

  const bool ok = subscription_manager_.start(
      selections, [this](const DataPoint &p) { buffer_.append(p); }, error);
  if (!ok && error.empty()) {
    error = "订阅创建失败";
  }
  return ok;
}

void MainController::stopAcquisition() { subscription_manager_.stop(); }

bool MainController::running() const { return subscription_manager_.running(); }

void MainController::clearData() { buffer_.clear(); }

std::size_t MainController::dataPointCount() const { return buffer_.size(); }

std::vector<DataSeriesKey> MainController::availableSeries() const {
  return buffer_.seriesKeys();
}

std::vector<DataPoint> MainController::snapshot() const {
  return buffer_.snapshot();
}

std::vector<DataPoint> MainController::snapshot(const DataSeriesKey &key) const {
  return buffer_.snapshot(key);
}

bool MainController::saveCsv(const std::string &file_path,
                             std::string &error,
                             std::size_t *saved_count) const {
  const auto points = buffer_.snapshot();
  const bool ok = csv_storage_.save(file_path, points, error);
  if (ok && saved_count != nullptr) {
    *saved_count = points.size();
  }
  return ok;
}

bool MainController::loadCsv(const std::string &file_path, std::string &error) {
  std::vector<DataPoint> points;
  if (!csv_storage_.load(file_path, points, error)) {
    return false;
  }
  buffer_.replaceAll(points);
  return true;
}

bool MainController::saveJson(const std::string &file_path,
                              std::string &error,
                              std::size_t *saved_count) const {
  const auto points = buffer_.snapshot();
  const bool ok = json_storage_.save(file_path, points, error);
  if (ok && saved_count != nullptr) {
    *saved_count = points.size();
  }
  return ok;
}

bool MainController::loadJson(const std::string &file_path,
                              std::string &error) {
  std::vector<DataPoint> points;
  if (!json_storage_.load(file_path, points, error)) {
    return false;
  }
  buffer_.replaceAll(points);
  return true;
}

std::vector<double> MainController::extractValues(int64_t start_ns,
                                                  int64_t end_ns) const {
  AnalysisWindow window;
  window.start_time_ns = start_ns;
  window.end_time_ns = end_ns;
  const auto points = buffer_.rangeQuery(window);

  std::vector<double> values;
  values.reserve(points.size());
  for (const auto &p : points) {
    values.push_back(p.value);
  }
  return values;
}

std::vector<double> MainController::extractValues(const DataSeriesKey &key,
                                                  int64_t start_ns,
                                                  int64_t end_ns) const {
  AnalysisWindow window;
  window.start_time_ns = start_ns;
  window.end_time_ns = end_ns;
  const auto points = buffer_.rangeQuery(window, key);

  std::vector<double> values;
  values.reserve(points.size());
  for (const auto &p : points) {
    values.push_back(p.value);
  }
  return values;
}

StatisticsResult MainController::statistics(int64_t start_ns,
                                            int64_t end_ns) const {
  return statistics_analyzer_.compute(extractValues(start_ns, end_ns));
}

StatisticsResult MainController::statistics(const DataSeriesKey &key,
                                            int64_t start_ns,
                                            int64_t end_ns) const {
  return statistics_analyzer_.compute(extractValues(key, start_ns, end_ns));
}

SpectrumResult MainController::spectrum(int64_t start_ns, int64_t end_ns,
                                        double sample_rate_hz) const {
  return fft_analyzer_.compute(extractValues(start_ns, end_ns), sample_rate_hz);
}

SpectrumResult MainController::spectrum(const DataSeriesKey &key,
                                        int64_t start_ns, int64_t end_ns,
                                        double sample_rate_hz) const {
  return fft_analyzer_.compute(extractValues(key, start_ns, end_ns),
                               sample_rate_hz);
}

OutlierResult MainController::outliers(int64_t start_ns, int64_t end_ns,
                                       double z_threshold) const {
  return outlier_detector_.detectByZScore(extractValues(start_ns, end_ns),
                                          z_threshold);
}

OutlierResult MainController::outliers(const DataSeriesKey &key,
                                       int64_t start_ns, int64_t end_ns,
                                       double z_threshold) const {
  return outlier_detector_.detectByZScore(
      extractValues(key, start_ns, end_ns), z_threshold);
}

std::optional<NoiseDistributionResult>
MainController::noiseDistribution(
    int64_t start_ns, int64_t end_ns,
    std::size_t histogram_bin_count) const {
  return noise_distribution_analyzer_.analyze(extractValues(start_ns, end_ns),
                                              histogram_bin_count);
}

std::optional<NoiseDistributionResult>
MainController::noiseDistribution(const DataSeriesKey &key, int64_t start_ns,
                                  int64_t end_ns,
                                  std::size_t histogram_bin_count) const {
  return noise_distribution_analyzer_.analyze(
      extractValues(key, start_ns, end_ns), histogram_bin_count);
}

} // namespace robot_data_tool
