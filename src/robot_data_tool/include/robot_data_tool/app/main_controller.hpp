#pragma once

#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <QObject>
#include <rclcpp/rclcpp.hpp>

#include "robot_data_tool/analysis/fft_analyzer.hpp"
#include "robot_data_tool/analysis/noise_distribution_analyzer.hpp"
#include "robot_data_tool/analysis/outlier_detector.hpp"
#include "robot_data_tool/analysis/statistics_analyzer.hpp"
#include "robot_data_tool/core/time_series_buffer.hpp"
#include "robot_data_tool/models/outlier_result.hpp"
#include "robot_data_tool/models/spectrum_result.hpp"
#include "robot_data_tool/models/statistics_result.hpp"
#include "robot_data_tool/models/topic_field_selection.hpp"
#include "robot_data_tool/models/topic_info.hpp"
#include "robot_data_tool/ros/message_field_introspector.hpp"
#include "robot_data_tool/ros/ros_subscription_manager.hpp"
#include "robot_data_tool/ros/topic_discovery_service.hpp"
#include "robot_data_tool/ros/workspace_environment.hpp"
#include "robot_data_tool/storage/csv_storage.hpp"
#include "robot_data_tool/storage/json_storage.hpp"

namespace robot_data_tool {

class MainController : public QObject {
public:
  explicit MainController(const rclcpp::Node::SharedPtr &node,
                          QObject *parent = nullptr);

  std::vector<TopicInfo> refreshTopics();
  std::vector<NumericFieldInfo> numericFieldsForType(
      const std::string &message_type, std::string &error) const;
  bool sourceWorkspace(const std::string &setup_script, std::string &error);

  bool startAcquisition(const TopicFieldSelection &selection,
                        std::string &error);
  bool startAcquisition(const std::vector<TopicFieldSelection> &selections,
                        std::string &error);
  void stopAcquisition();
  bool running() const;

  void clearData();
  std::size_t dataPointCount() const;
  std::vector<DataSeriesKey> availableSeries() const;
  std::vector<DataPoint> snapshot() const;
  std::vector<DataPoint> snapshot(const DataSeriesKey &key) const;

  bool saveCsv(const std::string &file_path, std::string &error,
               std::size_t *saved_count = nullptr) const;
  bool loadCsv(const std::string &file_path, std::string &error);
  bool saveJson(const std::string &file_path, std::string &error,
                std::size_t *saved_count = nullptr) const;
  bool loadJson(const std::string &file_path, std::string &error);

  StatisticsResult statistics(int64_t start_ns, int64_t end_ns) const;
  StatisticsResult statistics(const DataSeriesKey &key, int64_t start_ns,
                              int64_t end_ns) const;
  SpectrumResult spectrum(int64_t start_ns, int64_t end_ns,
                          double sample_rate_hz) const;
  SpectrumResult spectrum(const DataSeriesKey &key, int64_t start_ns,
                          int64_t end_ns, double sample_rate_hz) const;
  OutlierResult outliers(int64_t start_ns, int64_t end_ns,
                         double z_threshold) const;
  OutlierResult outliers(const DataSeriesKey &key, int64_t start_ns,
                         int64_t end_ns, double z_threshold) const;
  std::optional<NoiseDistributionResult>
  noiseDistribution(int64_t start_ns, int64_t end_ns,
                    std::size_t histogram_bin_count = 0) const;
  std::optional<NoiseDistributionResult>
  noiseDistribution(const DataSeriesKey &key, int64_t start_ns,
                    int64_t end_ns,
                    std::size_t histogram_bin_count = 0) const;

private:
  std::vector<double> extractValues(int64_t start_ns, int64_t end_ns) const;
  std::vector<double> extractValues(const DataSeriesKey &key, int64_t start_ns,
                                    int64_t end_ns) const;

  rclcpp::Node::SharedPtr node_;
  TimeSeriesBuffer buffer_;
  TopicDiscoveryService topic_discovery_;
  MessageFieldIntrospector message_field_introspector_;
  WorkspaceEnvironment workspace_environment_;
  RosSubscriptionManager subscription_manager_;
  CsvStorage csv_storage_;
  JsonStorage json_storage_;
  StatisticsAnalyzer statistics_analyzer_;
  NoiseDistributionAnalyzer noise_distribution_analyzer_;
  FftAnalyzer fft_analyzer_;
  OutlierDetector outlier_detector_;
};

} // namespace robot_data_tool
