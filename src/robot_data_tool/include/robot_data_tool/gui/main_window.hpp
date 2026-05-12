#pragma once

#include <memory>
#include <vector>

#include <QMainWindow>
#include <QWidget>

#include "robot_data_tool/app/main_controller.hpp"
#include "robot_data_tool/models/topic_info.hpp"

QT_BEGIN_NAMESPACE
class QListWidget;
class QLabel;
class QCheckBox;
class QComboBox;
class QPushButton;
class QTextEdit;
class QDoubleSpinBox;
class QSpinBox;
class QTimer;
QT_END_NAMESPACE

#ifdef ROBOT_DATA_TOOL_HAS_QTCHARTS
namespace QtCharts {
class QChartView;
class QLineSeries;
class QValueAxis;
} // namespace QtCharts
#endif

namespace robot_data_tool {

class InteractiveChartView;

class MainWindow : public QMainWindow {
public:
  explicit MainWindow(const std::shared_ptr<MainController> &controller,
                      QWidget *parent = nullptr);

private:
  void setupUi();
  void connectSignals();
  void refreshTopics();
  void updateRealtimeChart();
  void runStatistics();
  void runSpectrum();
  void runOutlier();
  void runNoiseDistribution();
  TopicInfo currentTopic() const;
  TopicFieldSelection currentSelection() const;
  DataSeriesKey currentAnalysisSeries() const;
  std::vector<DataPoint> selectedAnalysisPoints() const;
  void refreshPendingSelections();
  void refreshAnalysisSeriesChoices();
  void updateSelectionControls();
  bool hasPendingSelection(const TopicFieldSelection &selection) const;

  std::shared_ptr<MainController> controller_;
  std::vector<TopicInfo> topics_;
  std::vector<TopicFieldSelection> pending_selections_;
  std::vector<DataSeriesKey> analysis_series_;

  QListWidget *topic_list_{nullptr};
  QLabel *type_label_{nullptr};
  QComboBox *field_combo_{nullptr};
  QPushButton *add_selection_btn_{nullptr};
  QPushButton *remove_selection_btn_{nullptr};
  QListWidget *selection_list_{nullptr};
  QPushButton *refresh_btn_{nullptr};
  QPushButton *source_workspace_btn_{nullptr};
  QPushButton *start_btn_{nullptr};
  QPushButton *stop_btn_{nullptr};
  QPushButton *clear_btn_{nullptr};
  QPushButton *save_csv_btn_{nullptr};
  QPushButton *load_csv_btn_{nullptr};
  QPushButton *save_json_btn_{nullptr};
  QPushButton *load_json_btn_{nullptr};
  QPushButton *stats_btn_{nullptr};
  QPushButton *fft_btn_{nullptr};
  QPushButton *outlier_btn_{nullptr};
  QPushButton *noise_distribution_btn_{nullptr};
  QLabel *source_env_label_{nullptr};
  QCheckBox *sliding_window_check_{nullptr};
  QSpinBox *window_points_spin_{nullptr};
  QCheckBox *auto_sample_rate_check_{nullptr};
  QDoubleSpinBox *sample_rate_spin_{nullptr};
  QSpinBox *histogram_bins_spin_{nullptr};
  QComboBox *analysis_series_combo_{nullptr};
  QTextEdit *result_view_{nullptr};
  QWidget *time_chart_view_{nullptr};
  QWidget *spectrum_chart_view_{nullptr};
  QWidget *qq_chart_view_{nullptr};
#ifdef ROBOT_DATA_TOOL_HAS_QTCHARTS
  void clearTimeSeries();
  QtCharts::QLineSeries *createTimeSeries(const DataSeriesKey &key);
  void prepareSpectrumChart();
  void prepareNoiseHistogramChart();
  void showNoiseHistogramChart(const NoiseHistogram &histogram);
  void clearNoiseHistogramChart();
  void prepareNoiseQqChart();
  void showNoiseQqChart(const NoiseQqPlot &plot);
  void clearNoiseQqChart();

  std::vector<QtCharts::QLineSeries *> time_series_;
  QtCharts::QLineSeries *spectrum_series_{nullptr};
  QtCharts::QLineSeries *qq_series_{nullptr};
  QtCharts::QLineSeries *qq_reference_series_{nullptr};
  QtCharts::QValueAxis *time_axis_x_{nullptr};
  QtCharts::QValueAxis *time_axis_y_{nullptr};
  QtCharts::QValueAxis *spectrum_axis_x_{nullptr};
  QtCharts::QValueAxis *spectrum_axis_y_{nullptr};
  QtCharts::QValueAxis *qq_axis_x_{nullptr};
  QtCharts::QValueAxis *qq_axis_y_{nullptr};
  InteractiveChartView *interactive_time_chart_view_{nullptr};
  InteractiveChartView *interactive_spectrum_chart_view_{nullptr};
  InteractiveChartView *interactive_qq_chart_view_{nullptr};
#endif
  QTimer *refresh_timer_{nullptr};
};

} // namespace robot_data_tool
