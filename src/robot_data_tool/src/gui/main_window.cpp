#include "robot_data_tool/gui/main_window.hpp"

#include "robot_data_tool/analysis/sample_rate_estimator.hpp"
#include "robot_data_tool/gui/save_feedback.hpp"

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <utility>

#include <QCheckBox>
#include <QComboBox>
#include <QDateTime>
#include <QDebug>
#include <QDoubleSpinBox>
#include <QFileDialog>
#include <QFileInfo>
#include <QFutureWatcher>
#include <QHBoxLayout>
#include <QLabel>
#include <QListWidget>
#include <QMessageBox>
#include <QPushButton>
#include <QSpinBox>
#include <QStringList>
#include <QTextEdit>
#include <QTimer>
#include <QVBoxLayout>
#include <QWidget>
#include <QtConcurrent/QtConcurrent>

#ifdef ROBOT_DATA_TOOL_HAS_QTCHARTS
#include "robot_data_tool/gui/histogram_chart_points.hpp"
#include "robot_data_tool/gui/interactive_chart_view.hpp"
#include "robot_data_tool/gui/realtime_chart_series.hpp"
#include "robot_data_tool/gui/realtime_chart_window.hpp"

#include <QtCharts/QChart>
#include <QtCharts/QLineSeries>
#include <QtCharts/QValueAxis>
#endif

namespace robot_data_tool {

namespace {

QString topicStatusText(const std::vector<NumericFieldInfo> &fields,
                        const std::string &error) {
  if (!fields.empty()) {
    return "可采集";
  }
  if (!error.empty()) {
    return "类型未加载";
  }
  return "无数值字段";
}

QString topicDisplayText(const TopicInfo &topic, const QString &status) {
  return QString("%1 [%2]").arg(QString::fromStdString(topic.name), status);
}

QString selectionDisplayText(const TopicFieldSelection &selection) {
  return QString("%1  |  %2")
      .arg(QString::fromStdString(selection.topic_name),
           QString::fromStdString(selection.field_path));
}

QString selectionDisplayText(const DataSeriesKey &key) {
  return QString("%1  |  %2")
      .arg(QString::fromStdString(key.topic_name),
           QString::fromStdString(key.field_path));
}

#ifdef ROBOT_DATA_TOOL_HAS_QTCHARTS
std::pair<qreal, qreal> paddedRange(double min_value, double max_value) {
  if (!std::isfinite(min_value) || !std::isfinite(max_value)) {
    return {-1.0, 1.0};
  }

  if (min_value == max_value) {
    const qreal padding = std::max<qreal>(std::abs(min_value) * 0.1, 1.0);
    return {static_cast<qreal>(min_value) - padding,
            static_cast<qreal>(max_value) + padding};
  }

  const qreal span = static_cast<qreal>(max_value - min_value);
  const qreal padding = std::max<qreal>(span * 0.1, 1e-6);
  return {static_cast<qreal>(min_value) - padding,
          static_cast<qreal>(max_value) + padding};
}
#endif

QString
formatNoiseDistributionParameters(const NoiseDistributionCandidate &candidate) {
  QStringList parts;
  for (const auto &parameter : candidate.parameters) {
    parts << QString("%1=%2")
                 .arg(QString::fromStdString(parameter.name))
                 .arg(parameter.value, 0, 'g', 8);
  }
  return parts.join(", ");
}

QString fitMarker(std::size_t index, std::size_t best_sse_index,
                  std::size_t best_chi_square_index) {
  if (index == best_sse_index && index == best_chi_square_index) {
    return "*+";
  }
  if (index == best_sse_index) {
    return "* ";
  }
  if (index == best_chi_square_index) {
    return "+ ";
  }
  return "  ";
}

QString formatNoiseDistributionResult(const NoiseDistributionResult &result) {
  QString text;
  text += "噪声分布分析\n";
  text += "流程: 去均值残差 -> 直方图 -> 噪声分布评分\n";
  text += QString("signal_mean=%1\nresidual_mean=%2  stddev=%3  rms=%4\n")
              .arg(result.signal_mean, 0, 'g', 8)
              .arg(result.residual_mean, 0, 'g', 8)
              .arg(result.residual_stddev, 0, 'g', 8)
              .arg(result.residual_rms, 0, 'g', 8);
  text += QString("residual_range=[%1, %2]\n")
              .arg(result.residual_min, 0, 'g', 8)
              .arg(result.residual_max, 0, 'g', 8);

  const auto &histogram = result.histogram;
  const auto peak_count = histogram.peak_bin_index < histogram.bins.size()
                              ? histogram.bins[histogram.peak_bin_index].count
                              : 0u;
  text += QString("直方图: samples=%1  bins=%2  bin_width=%3\n")
              .arg(static_cast<qulonglong>(histogram.sample_count))
              .arg(static_cast<qulonglong>(histogram.bin_count))
              .arg(histogram.bin_width, 0, 'g', 8);
  text += QString("peak_bin=%1  peak_center=%2  peak_count=%3\n")
              .arg(static_cast<qulonglong>(histogram.peak_bin_index))
              .arg(histogram.peak_center, 0, 'g', 8)
              .arg(static_cast<qulonglong>(peak_count));

  if (result.best_sse_index != kNoNoiseDistributionFit &&
      result.best_sse_index < result.candidates.size()) {
    text += QString("SSE 最优: %1 (SSE=%2, chi2=%3)\n")
                .arg(QString::fromStdString(
                    result.candidates[result.best_sse_index].name))
                .arg(result.candidates[result.best_sse_index].histogram_sse, 0,
                     'f', 3)
                .arg(result.candidates[result.best_sse_index].chi_square, 0,
                     'f', 3);
  }
  if (result.best_chi_square_index != kNoNoiseDistributionFit &&
      result.best_chi_square_index < result.candidates.size()) {
    text +=
        QString("chi2 最优: %1 (SSE=%2, chi2=%3)\n")
            .arg(QString::fromStdString(
                result.candidates[result.best_chi_square_index].name))
            .arg(result.candidates[result.best_chi_square_index].histogram_sse,
                 0, 'f', 3)
            .arg(result.candidates[result.best_chi_square_index].chi_square, 0,
                 'f', 3);
  }
  if (result.best_sse_index != result.best_chi_square_index) {
    text += "提示: SSE 和 chi2 判断不一致，请结合直方图形状判断。\n";
  }
  if (!result.qq_plot.points.empty()) {
    text += QString("QQ 图: %1  points=%2\n")
                .arg(QString::fromStdString(result.qq_plot.distribution_name))
                .arg(static_cast<qulonglong>(result.qq_plot.points.size()));
  }

  text += "--------------------------------\n";
  text += "* SSE 最优，+ chi2 最优\n";
  for (std::size_t i = 0; i < result.candidates.size(); ++i) {
    const auto &candidate = result.candidates[i];
    text += QString("%1 %2\n  SSE=%3  chi2=%4\n  %5\n")
                .arg(fitMarker(i, result.best_sse_index,
                               result.best_chi_square_index),
                     QString::fromStdString(candidate.name))
                .arg(candidate.histogram_sse, 0, 'f', 3)
                .arg(candidate.chi_square, 0, 'f', 3)
                .arg(formatNoiseDistributionParameters(candidate));
  }

  text += "--------------------------------\n";
  text += "直方图 bins:\n";
  for (std::size_t i = 0; i < histogram.bins.size(); ++i) {
    const auto &bin = histogram.bins[i];
    text += QString("  %1 [%2, %3]%4 count=%5\n")
                .arg(static_cast<qulonglong>(i))
                .arg(bin.lower_bound, 0, 'g', 8)
                .arg(bin.upper_bound, 0, 'g', 8)
                .arg(i + 1 == histogram.bins.size() ? " (last inclusive)" : "")
                .arg(static_cast<qulonglong>(bin.count));
  }

  return text;
}

} // namespace

MainWindow::MainWindow(const std::shared_ptr<MainController> &controller,
                       QWidget *parent)
    : QMainWindow(parent), controller_(controller) {
  setupUi();
  connectSignals();
  refreshTopics();
}

void MainWindow::setupUi() {
  auto *central = new QWidget(this);
  auto *root = new QHBoxLayout(central);

  auto *left_layout = new QVBoxLayout();
  refresh_btn_ = new QPushButton("刷新 Topics", this);
  source_workspace_btn_ = new QPushButton("Source 工作空间", this);
  source_env_label_ = new QLabel("环境: 当前进程", this);
  source_env_label_->setWordWrap(true);
  topic_list_ = new QListWidget(this);
  type_label_ = new QLabel("类型: -", this);
  field_combo_ = new QComboBox(this);
  field_combo_->addItem("data");
  add_selection_btn_ = new QPushButton("添加采集项", this);
  remove_selection_btn_ = new QPushButton("移除采集项", this);
  selection_list_ = new QListWidget(this);
  selection_list_->setMinimumHeight(120);

  left_layout->addWidget(refresh_btn_);
  left_layout->addWidget(source_workspace_btn_);
  left_layout->addWidget(source_env_label_);
  left_layout->addWidget(topic_list_);
  left_layout->addWidget(type_label_);
  left_layout->addWidget(field_combo_);
  left_layout->addWidget(add_selection_btn_);
  left_layout->addWidget(new QLabel("待采集项:", this));
  left_layout->addWidget(selection_list_);
  left_layout->addWidget(remove_selection_btn_);

  auto *center_layout = new QVBoxLayout();

#ifdef ROBOT_DATA_TOOL_HAS_QTCHARTS
  using namespace QtCharts;
  spectrum_series_ = new QLineSeries(this);

  auto *time_chart = new QChart();
  time_chart->setTitle("实时曲线");
  time_axis_x_ = new QValueAxis();
  time_axis_y_ = new QValueAxis();
  time_axis_x_->setTitleText("samples");
  time_axis_y_->setTitleText("value");
  time_axis_x_->setRange(0, 10);
  time_axis_y_->setRange(-1, 1);
  time_chart->addAxis(time_axis_x_, Qt::AlignBottom);
  time_chart->addAxis(time_axis_y_, Qt::AlignLeft);
  interactive_time_chart_view_ = new InteractiveChartView(time_chart, this);
  interactive_time_chart_view_->setAxes(time_axis_x_, time_axis_y_);
  interactive_time_chart_view_->setValueLabels("sample", "value");
  time_chart_view_ = interactive_time_chart_view_;

  auto *spectrum_chart = new QChart();
  spectrum_chart->setTitle("频谱图");
  spectrum_chart->addSeries(spectrum_series_);
  spectrum_axis_x_ = new QValueAxis();
  spectrum_axis_y_ = new QValueAxis();
  spectrum_axis_x_->setTitleText("frequency (Hz)");
  spectrum_axis_y_->setTitleText("magnitude");
  spectrum_axis_x_->setRange(0, 1);
  spectrum_axis_y_->setRange(-1, 1);
  spectrum_chart->addAxis(spectrum_axis_x_, Qt::AlignBottom);
  spectrum_chart->addAxis(spectrum_axis_y_, Qt::AlignLeft);
  spectrum_series_->attachAxis(spectrum_axis_x_);
  spectrum_series_->attachAxis(spectrum_axis_y_);
  interactive_spectrum_chart_view_ =
      new InteractiveChartView(spectrum_chart, this);
  interactive_spectrum_chart_view_->setAxes(spectrum_axis_x_, spectrum_axis_y_);
  interactive_spectrum_chart_view_->setValueLabels("frequency", "magnitude");
  interactive_spectrum_chart_view_->setValueSuffixes(" Hz", "");
  spectrum_chart_view_ = interactive_spectrum_chart_view_;

  qq_series_ = new QLineSeries(this);
  qq_reference_series_ = new QLineSeries(this);
  qq_series_->setName("sample quantiles");
  qq_reference_series_->setName("y = x");

  auto *qq_chart = new QChart();
  qq_chart->setTitle("QQ 图");
  qq_chart->addSeries(qq_series_);
  qq_chart->addSeries(qq_reference_series_);
  qq_axis_x_ = new QValueAxis();
  qq_axis_y_ = new QValueAxis();
  qq_axis_x_->setTitleText("theoretical quantile");
  qq_axis_y_->setTitleText("observed residual");
  qq_axis_x_->setRange(-1, 1);
  qq_axis_y_->setRange(-1, 1);
  qq_chart->addAxis(qq_axis_x_, Qt::AlignBottom);
  qq_chart->addAxis(qq_axis_y_, Qt::AlignLeft);
  qq_series_->attachAxis(qq_axis_x_);
  qq_series_->attachAxis(qq_axis_y_);
  qq_reference_series_->attachAxis(qq_axis_x_);
  qq_reference_series_->attachAxis(qq_axis_y_);
  interactive_qq_chart_view_ = new InteractiveChartView(qq_chart, this);
  interactive_qq_chart_view_->setAxes(qq_axis_x_, qq_axis_y_);
  interactive_qq_chart_view_->setValueLabels("theoretical", "observed");
  interactive_qq_chart_view_->setValueSuffixes("", "");
  qq_chart_view_ = interactive_qq_chart_view_;
  qq_chart_view_->hide();
#else
  time_chart_view_ = new QLabel("QtCharts 未安装，无法显示实时曲线图", this);
  spectrum_chart_view_ = new QLabel("QtCharts 未安装，无法显示频谱图", this);
  qq_chart_view_ = new QLabel("QtCharts 未安装，无法显示 QQ 图", this);
  qq_chart_view_->hide();
#endif

  center_layout->addWidget(time_chart_view_, 1);
  auto *lower_chart_layout = new QHBoxLayout();
  lower_chart_layout->addWidget(spectrum_chart_view_, 1);
  lower_chart_layout->addWidget(qq_chart_view_, 1);
  center_layout->addLayout(lower_chart_layout, 1);

  auto *right_layout = new QVBoxLayout();
  start_btn_ = new QPushButton("开始采集", this);
  stop_btn_ = new QPushButton("停止采集", this);
  clear_btn_ = new QPushButton("清空数据", this);
  start_btn_->setEnabled(false);
  add_selection_btn_->setEnabled(false);
  remove_selection_btn_->setEnabled(false);

  save_csv_btn_ = new QPushButton("保存 CSV", this);
  load_csv_btn_ = new QPushButton("导入 CSV", this);
  save_json_btn_ = new QPushButton("保存 JSON", this);
  load_json_btn_ = new QPushButton("导入 JSON", this);

  stats_btn_ = new QPushButton("统计分析", this);
  fft_btn_ = new QPushButton("频域分析", this);
  outlier_btn_ = new QPushButton("异常值检测", this);
  noise_distribution_btn_ = new QPushButton("噪声分布", this);

  sliding_window_check_ = new QCheckBox("滑动窗口", this);
  sliding_window_check_->setChecked(true);
  window_points_spin_ = new QSpinBox(this);
  window_points_spin_->setRange(1, 200000);
  window_points_spin_->setValue(2000);
  window_points_spin_->setSuffix(" 点");

  auto_sample_rate_check_ = new QCheckBox("自动采样率", this);
  auto_sample_rate_check_->setChecked(true);

  sample_rate_spin_ = new QDoubleSpinBox(this);
  sample_rate_spin_->setRange(0.1, 1000000.0);
  sample_rate_spin_->setValue(100.0);
  sample_rate_spin_->setSuffix(" Hz");
  sample_rate_spin_->setEnabled(false);

  histogram_bins_spin_ = new QSpinBox(this);
  histogram_bins_spin_->setRange(8, 512);
  histogram_bins_spin_->setValue(128);
  histogram_bins_spin_->setSingleStep(8);

  analysis_series_combo_ = new QComboBox(this);
  analysis_series_combo_->setEnabled(false);
  analysis_series_combo_->addItem("暂无数据");

  result_view_ = new QTextEdit(this);
  result_view_->setReadOnly(true);

  right_layout->addWidget(start_btn_);
  right_layout->addWidget(stop_btn_);
  right_layout->addWidget(clear_btn_);
  right_layout->addWidget(save_csv_btn_);
  right_layout->addWidget(load_csv_btn_);
  right_layout->addWidget(save_json_btn_);
  right_layout->addWidget(load_json_btn_);
  right_layout->addWidget(sliding_window_check_);
  right_layout->addWidget(new QLabel("窗口点数:", this));
  right_layout->addWidget(window_points_spin_);
  right_layout->addWidget(auto_sample_rate_check_);
  right_layout->addWidget(new QLabel("采样率:", this));
  right_layout->addWidget(sample_rate_spin_);
  right_layout->addWidget(new QLabel("直方图 bins:", this));
  right_layout->addWidget(histogram_bins_spin_);
  right_layout->addWidget(new QLabel("分析对象:", this));
  right_layout->addWidget(analysis_series_combo_);
  right_layout->addWidget(stats_btn_);
  right_layout->addWidget(fft_btn_);
  right_layout->addWidget(outlier_btn_);
  right_layout->addWidget(noise_distribution_btn_);
  right_layout->addWidget(result_view_, 1);

  root->addLayout(left_layout, 1);
  root->addLayout(center_layout, 2);
  root->addLayout(right_layout, 1);

  setCentralWidget(central);
  resize(1400, 800);

  refresh_timer_ = new QTimer(this);
  refresh_timer_->setInterval(100);
  refresh_timer_->start();
}

void MainWindow::connectSignals() {
  connect(refresh_btn_, &QPushButton::clicked, this,
          &MainWindow::refreshTopics);

  const auto save_data =
      [this](const QString &format_name, const QString &default_file,
             const QString &file_filter,
             std::function<bool(const QString &, std::string &, std::size_t &)>
                 save) {
        const auto request = prepareSaveDataFlow(
            format_name,
            [this, format_name, default_file, file_filter]() {
              return QFileDialog::getSaveFileName(
                  this, QString("保存 %1").arg(format_name), default_file,
                  file_filter);
            },
            [this]() { return controller_->dataPointCount(); });

        if (request.outcome == SaveFlowOutcome::Canceled) {
          return;
        }
        if (request.outcome == SaveFlowOutcome::Empty) {
          result_view_->append(request.message);
          return;
        }
        if (request.outcome != SaveFlowOutcome::Ready) {
          return;
        }

        save_csv_btn_->setEnabled(false);
        save_json_btn_->setEnabled(false);
        result_view_->append(
            QString("正在保存 %1: %2，共 %3 条数据")
                .arg(format_name, request.file_path)
                .arg(static_cast<qulonglong>(request.point_count)));

        auto *watcher = new QFutureWatcher<SaveFlowResult>(this);
        connect(watcher, &QFutureWatcher<SaveFlowResult>::finished, this,
                [this, watcher]() {
                  const auto result = watcher->result();
                  save_csv_btn_->setEnabled(true);
                  save_json_btn_->setEnabled(true);
                  result_view_->append(result.message);
                  if (result.outcome == SaveFlowOutcome::Failed) {
                    QMessageBox::critical(this, "错误", result.message);
                  }
                  watcher->deleteLater();
                });

        watcher->setFuture(
            QtConcurrent::run([format_name, path = request.file_path,
                               point_count = request.point_count, save]() {
              std::string error;
              std::size_t saved_count = point_count;
              const bool ok = save(path, error, saved_count);
              return finishSaveDataFlow(format_name, path, saved_count, ok,
                                        QString::fromStdString(error));
            }));
      };

  connect(source_workspace_btn_, &QPushButton::clicked, this, [this]() {
    const QString path = QFileDialog::getOpenFileName(
        this, "选择 ROS2 setup 脚本", "",
        "ROS2 setup scripts (setup.bash local_setup.bash *.bash *.sh);;All "
        "Files (*)");
    if (path.isEmpty()) {
      return;
    }

    qInfo().noquote()
        << QString("[robot_data_tool][environment] source requested: %1")
               .arg(path);
    result_view_->append(QString("正在 source: %1").arg(path));

    std::string error;
    if (!controller_->sourceWorkspace(path.toStdString(), error)) {
      qWarning().noquote()
          << QString("[robot_data_tool][environment] source failed: %1")
                 .arg(QString::fromStdString(error));
      result_view_->append(
          QString("source 失败: %1").arg(QString::fromStdString(error)));
      QMessageBox::critical(this, "source 失败", QString::fromStdString(error));
      return;
    }

    const QFileInfo setup_info(path);
    source_env_label_->setText(
        QString("环境: %1").arg(setup_info.absolutePath()));
    source_env_label_->setToolTip(path);
    qInfo().noquote()
        << QString("[robot_data_tool][environment] source succeeded: %1")
               .arg(path);
    result_view_->append(QString("已 source: %1").arg(path));
    refreshTopics();
  });

  connect(topic_list_, &QListWidget::currentRowChanged, this, [this](int row) {
    if (row < 0 || row >= static_cast<int>(topics_.size())) {
      type_label_->setText("类型: -");
      field_combo_->clear();
      field_combo_->setEnabled(false);
      updateSelectionControls();
      return;
    }
    const auto &topic = topics_[static_cast<std::size_t>(row)];
    std::string error;
    const auto fields = controller_->numericFieldsForType(topic.type, error);
    const QString status = topicStatusText(fields, error);

    type_label_->setText(QString("类型: %1\n状态: %2")
                             .arg(QString::fromStdString(topic.type), status));

    field_combo_->clear();
    if (fields.empty()) {
      field_combo_->addItem(error.empty() ? "无可用数值字段"
                                          : QString::fromStdString(error));
      field_combo_->setEnabled(false);
      updateSelectionControls();
      return;
    }

    for (const auto &field : fields) {
      field_combo_->addItem(
          QString("%1 (%2)").arg(QString::fromStdString(field.path),
                                 QString::fromStdString(field.type)),
          QString::fromStdString(field.path));
    }
    field_combo_->setEnabled(true);
    updateSelectionControls();
  });

  connect(field_combo_, qOverload<int>(&QComboBox::currentIndexChanged), this,
          [this](int) { updateSelectionControls(); });

  connect(add_selection_btn_, &QPushButton::clicked, this, [this]() {
    const auto selection = currentSelection();
    if (selection.topic_name.empty()) {
      result_view_->append("请先选择可采集 topic 和字段");
      QMessageBox::warning(this, "提示", "请先选择可采集 topic 和字段");
      return;
    }
    if (hasPendingSelection(selection)) {
      result_view_->append(
          QString("采集项已存在: %1").arg(selectionDisplayText(selection)));
      return;
    }

    pending_selections_.push_back(selection);
    refreshPendingSelections();
    result_view_->append(
        QString("已添加采集项: %1").arg(selectionDisplayText(selection)));
  });

  connect(remove_selection_btn_, &QPushButton::clicked, this, [this]() {
    const int row = selection_list_->currentRow();
    if (row < 0 || row >= static_cast<int>(pending_selections_.size())) {
      return;
    }

    const auto removed = pending_selections_[static_cast<std::size_t>(row)];
    pending_selections_.erase(pending_selections_.begin() + row);
    refreshPendingSelections();
    result_view_->append(
        QString("已移除采集项: %1").arg(selectionDisplayText(removed)));
  });

  connect(selection_list_, &QListWidget::currentRowChanged, this,
          [this](int) { updateSelectionControls(); });

  connect(start_btn_, &QPushButton::clicked, this, [this]() {
    if (pending_selections_.empty()) {
      result_view_->append("请先添加至少一个采集项");
      QMessageBox::warning(this, "提示", "请先添加至少一个采集项");
      return;
    }

    qInfo().noquote()
        << QString(
               "[robot_data_tool][acquisition] start requested selections=%1")
               .arg(static_cast<qulonglong>(pending_selections_.size()));
    result_view_->append(
        QString("开始采集 %1 个采集项")
            .arg(static_cast<qulonglong>(pending_selections_.size())));
    for (const auto &selection : pending_selections_) {
      qInfo().noquote()
          << QString("[robot_data_tool][acquisition] selection topic='%1' "
                     "type='%2' field='%3'")
                 .arg(QString::fromStdString(selection.topic_name),
                      QString::fromStdString(selection.message_type),
                      QString::fromStdString(selection.field_path));
      result_view_->append(
          QString("  %1").arg(selectionDisplayText(selection)));
    }

    std::string error;
    if (!controller_->startAcquisition(pending_selections_, error)) {
      qWarning().noquote()
          << QString("[robot_data_tool][acquisition] start failed: %1")
                 .arg(QString::fromStdString(error));
      result_view_->append(
          QString("采集启动失败: %1").arg(QString::fromStdString(error)));
      QMessageBox::critical(this, "错误", QString::fromStdString(error));
      return;
    }

    qInfo().noquote()
        << "[robot_data_tool][acquisition] started; waiting for data";
    result_view_->append("采集已启动，等待数据...");
  });

  connect(stop_btn_, &QPushButton::clicked, this, [this]() {
    controller_->stopAcquisition();
    qInfo().noquote() << "[robot_data_tool][acquisition] stopped";
    result_view_->append("采集已停止");
  });

  connect(clear_btn_, &QPushButton::clicked, this, [this]() {
    controller_->clearData();
#ifdef ROBOT_DATA_TOOL_HAS_QTCHARTS
    clearTimeSeries();
    spectrum_series_->clear();
    qq_series_->clear();
    qq_reference_series_->clear();
    qq_chart_view_->hide();
    interactive_time_chart_view_->restoreAutoRange();
    interactive_spectrum_chart_view_->restoreAutoRange();
    interactive_qq_chart_view_->restoreAutoRange();
#endif
    refreshAnalysisSeriesChoices();
    result_view_->clear();
  });

  connect(save_csv_btn_, &QPushButton::clicked, this, [this, save_data]() {
    const auto controller = controller_;
    save_data("CSV", "data.csv", "CSV Files (*.csv)",
              [controller](const QString &path, std::string &error,
                           std::size_t &saved_count) {
                return controller->saveCsv(path.toStdString(), error,
                                           &saved_count);
              });
  });

  connect(load_csv_btn_, &QPushButton::clicked, this, [this]() {
    const QString path =
        QFileDialog::getOpenFileName(this, "导入 CSV", "", "CSV Files (*.csv)");
    if (path.isEmpty()) {
      return;
    }
    std::string error;
    if (!controller_->loadCsv(path.toStdString(), error)) {
      QMessageBox::critical(this, "错误", QString::fromStdString(error));
      return;
    }
    refreshAnalysisSeriesChoices();
  });

  connect(save_json_btn_, &QPushButton::clicked, this, [this, save_data]() {
    const auto controller = controller_;
    save_data("JSON", "data.json", "JSON Files (*.json)",
              [controller](const QString &path, std::string &error,
                           std::size_t &saved_count) {
                return controller->saveJson(path.toStdString(), error,
                                            &saved_count);
              });
  });

  connect(load_json_btn_, &QPushButton::clicked, this, [this]() {
    const QString path = QFileDialog::getOpenFileName(this, "导入 JSON", "",
                                                      "JSON Files (*.json)");
    if (path.isEmpty()) {
      return;
    }
    std::string error;
    if (!controller_->loadJson(path.toStdString(), error)) {
      QMessageBox::critical(this, "错误", QString::fromStdString(error));
      return;
    }
    refreshAnalysisSeriesChoices();
  });

  connect(stats_btn_, &QPushButton::clicked, this, &MainWindow::runStatistics);
  connect(fft_btn_, &QPushButton::clicked, this, &MainWindow::runSpectrum);
  connect(outlier_btn_, &QPushButton::clicked, this, &MainWindow::runOutlier);
  connect(noise_distribution_btn_, &QPushButton::clicked, this,
          &MainWindow::runNoiseDistribution);

  connect(sliding_window_check_, &QCheckBox::toggled, this, [this](bool on) {
    window_points_spin_->setEnabled(on);
#ifdef ROBOT_DATA_TOOL_HAS_QTCHARTS
    interactive_time_chart_view_->restoreAutoRange();
#endif
  });

  connect(window_points_spin_, qOverload<int>(&QSpinBox::valueChanged), this,
          [this](int) {
#ifdef ROBOT_DATA_TOOL_HAS_QTCHARTS
            interactive_time_chart_view_->restoreAutoRange();
#endif
          });

  connect(auto_sample_rate_check_, &QCheckBox::toggled, sample_rate_spin_,
          &QDoubleSpinBox::setDisabled);

  connect(refresh_timer_, &QTimer::timeout, this,
          &MainWindow::updateRealtimeChart);
}

void MainWindow::refreshTopics() {
  qInfo().noquote() << "[robot_data_tool][topics] refresh requested";

  topics_ = controller_->refreshTopics();
  topic_list_->clear();
  field_combo_->clear();
  field_combo_->setEnabled(false);
  type_label_->setText("类型: -");
  updateSelectionControls();

  std::size_t shown_count = 0;
  std::size_t supported_count = 0;
  std::size_t unsupported_count = 0;
  int first_collectable_row = -1;

  qInfo().noquote()
      << QString("[robot_data_tool][topics] controller returned %1 topic(s)")
             .arg(static_cast<qulonglong>(topics_.size()));

  int row = 0;
  for (const auto &topic : topics_) {
    std::string error;
    const auto fields = controller_->numericFieldsForType(topic.type, error);
    const QString status = topicStatusText(fields, error);

    if (fields.empty()) {
      ++unsupported_count;
      qInfo().noquote() << QString(
                               "[robot_data_tool][topics] list non-collectable "
                               "topic '%1' type '%2' status '%3'")
                               .arg(QString::fromStdString(topic.name),
                                    QString::fromStdString(topic.type), status);
    } else {
      ++supported_count;
      if (first_collectable_row < 0) {
        first_collectable_row = row;
      }
      qInfo().noquote() << QString("[robot_data_tool][topics] list collectable "
                                   "topic '%1' type '%2' fields=%3")
                               .arg(QString::fromStdString(topic.name),
                                    QString::fromStdString(topic.type))
                               .arg(static_cast<qulonglong>(fields.size()));
    }

    auto *item =
        new QListWidgetItem(topicDisplayText(topic, status), topic_list_);
    item->setData(Qt::UserRole, QString::fromStdString(topic.name));
    item->setToolTip(QString("topic: %1\ntype: %2\nstatus: %3")
                         .arg(QString::fromStdString(topic.name),
                              QString::fromStdString(topic.type), status));
    ++shown_count;
    ++row;
  }

  qInfo().noquote() << QString("[robot_data_tool][topics] refresh finished: "
                               "shown=%1 supported=%2 unsupported=%3 raw=%4")
                           .arg(static_cast<qulonglong>(shown_count))
                           .arg(static_cast<qulonglong>(supported_count))
                           .arg(static_cast<qulonglong>(unsupported_count))
                           .arg(static_cast<qulonglong>(topics_.size()));

  if (shown_count == 0) {
    qWarning().noquote() << "[robot_data_tool][topics] no topics are visible "
                            "in the list; ROS discovery returned no topics";
    result_view_->append("当前没有发现 topic");
    return;
  }

  if (first_collectable_row >= 0) {
    topic_list_->setCurrentRow(first_collectable_row);
    result_view_->append(QString("已自动选择可采集 topic: %1")
                             .arg(topic_list_->item(first_collectable_row)
                                      ->data(Qt::UserRole)
                                      .toString()));
  } else {
    result_view_->append("当前没有可采集 topic，请检查消息包是否已 "
                         "source，或消息中是否包含标量数值字段。");
  }
}

void MainWindow::updateRealtimeChart() {
  const auto points = controller_->snapshot();
  if (points.empty()) {
    refreshAnalysisSeriesChoices();
    return;
  }

#ifdef ROBOT_DATA_TOOL_HAS_QTCHARTS

  const auto chart_series = buildRealtimeChartSeries(
      points, sliding_window_check_->isChecked(),
      static_cast<std::size_t>(window_points_spin_->value()));

  bool rebuild_series = time_series_.size() != chart_series.series.size();
  if (!rebuild_series) {
    for (std::size_t i = 0; i < chart_series.series.size(); ++i) {
      if (time_series_[i]->name() !=
          selectionDisplayText(chart_series.series[i].key)) {
        rebuild_series = true;
        break;
      }
    }
  }

  if (rebuild_series) {
    clearTimeSeries();
    for (const auto &series : chart_series.series) {
      time_series_.push_back(createTimeSeries(series.key));
    }
  }

  for (std::size_t i = 0; i < chart_series.series.size(); ++i) {
    time_series_[i]->clear();
    const auto &series = chart_series.series[i];
    for (std::size_t sample = 0; sample < series.values.size(); ++sample) {
      time_series_[i]->append(static_cast<qreal>(sample),
                              static_cast<qreal>(series.values[sample]));
    }
  }

  if (chart_series.has_values) {
    const auto [y_min, y_max] =
        paddedRange(chart_series.min_value, chart_series.max_value);
    const qreal x_max =
        chart_series.max_visible_count <= 1
            ? 1.0
            : static_cast<qreal>(chart_series.max_visible_count - 1);
    interactive_time_chart_view_->setAutoRange(0, x_max, y_min, y_max);
  }
#endif

  refreshAnalysisSeriesChoices();
}

void MainWindow::runStatistics() {
  const auto key = currentAnalysisSeries();
  const auto points = selectedAnalysisPoints();
  if (points.empty()) {
    result_view_->append("请先选择有数据的分析对象");
    return;
  }
  const int64_t start_ns = points.front().timestamp_ns;
  const int64_t end_ns = points.back().timestamp_ns;
  const auto stats = controller_->statistics(key, start_ns, end_ns);

  QString txt;
  txt += QString("分析对象: %1\n").arg(selectionDisplayText(key));
  txt += QString("count: %1\n").arg(static_cast<qulonglong>(stats.count));
  txt += QString("mean: %1\nvariance: %2\nstddev: %3\n")
             .arg(stats.mean)
             .arg(stats.variance)
             .arg(stats.stddev);
  txt += QString("min: %1\nmax: %2\nmedian: %3\nq1: %4\nq3: %5\n")
             .arg(stats.min)
             .arg(stats.max)
             .arg(stats.median)
             .arg(stats.q1)
             .arg(stats.q3);
  result_view_->setPlainText(txt);
}

void MainWindow::runSpectrum() {
  const auto key = currentAnalysisSeries();
  const auto points = selectedAnalysisPoints();
  if (points.size() < 2) {
    qWarning().noquote()
        << QString("[robot_data_tool][spectrum] not enough data points: %1")
               .arg(static_cast<qulonglong>(points.size()));
    result_view_->append("频域分析至少需要选中对象有 2 个数据点");
#ifdef ROBOT_DATA_TOOL_HAS_QTCHARTS
    prepareSpectrumChart();
    spectrum_series_->clear();
    interactive_spectrum_chart_view_->restoreAutoRange();
    interactive_spectrum_chart_view_->setAutoRange(0, 1, -1, 1);
#endif
    return;
  }
  const int64_t start_ns = points.front().timestamp_ns;
  const int64_t end_ns = points.back().timestamp_ns;
  double sample_rate_hz = sample_rate_spin_->value();
  if (auto_sample_rate_check_->isChecked()) {
    const SampleRateEstimator estimator;
    const auto estimate = estimator.estimate(points);
    if (estimate.has_value()) {
      sample_rate_hz = estimate->sample_rate_hz;
      sample_rate_spin_->setValue(sample_rate_hz);
      result_view_->append(QString("%1 自动估算采样率: %2 Hz")
                               .arg(selectionDisplayText(key))
                               .arg(sample_rate_hz, 0, 'f', 3));
      qInfo().noquote()
          << QString("[robot_data_tool][spectrum] series='%1' auto sample "
                     "rate=%2 Hz median_delta_ns=%3 intervals=%4")
                 .arg(selectionDisplayText(key))
                 .arg(sample_rate_hz)
                 .arg(estimate->median_delta_ns)
                 .arg(static_cast<qulonglong>(estimate->interval_count));
    } else {
      result_view_->append(QString("自动采样率估算失败，使用手动采样率: %1 Hz")
                               .arg(sample_rate_hz));
      qWarning().noquote() << "[robot_data_tool][spectrum] auto sample rate "
                              "estimation failed; using manual value";
    }
  }
  const auto sp = controller_->spectrum(key, start_ns, end_ns, sample_rate_hz);
  if (sp.frequencies.empty() || sp.magnitudes.empty()) {
    result_view_->append("频域分析无结果，请检查采样率或数据长度");
    qWarning().noquote() << "[robot_data_tool][spectrum] empty FFT result";
#ifdef ROBOT_DATA_TOOL_HAS_QTCHARTS
    prepareSpectrumChart();
    spectrum_series_->clear();
    interactive_spectrum_chart_view_->restoreAutoRange();
    interactive_spectrum_chart_view_->setAutoRange(0, 1, -1, 1);
#endif
    return;
  }

#ifdef ROBOT_DATA_TOOL_HAS_QTCHARTS
  prepareSpectrumChart();
  interactive_spectrum_chart_view_->restoreAutoRange();
  spectrum_series_->clear();
  for (std::size_t i = 0; i < sp.frequencies.size(); ++i) {
    spectrum_series_->append(static_cast<qreal>(sp.frequencies[i]),
                             static_cast<qreal>(sp.magnitudes[i]));
  }

  const auto [freq_min_it, freq_max_it] =
      std::minmax_element(sp.frequencies.begin(), sp.frequencies.end());
  const auto [mag_min_it, mag_max_it] =
      std::minmax_element(sp.magnitudes.begin(), sp.magnitudes.end());

  const qreal freq_max =
      *freq_max_it <= 0.0 ? 1.0 : static_cast<qreal>(*freq_max_it);

  const auto [mag_min, mag_max] = paddedRange(*mag_min_it, *mag_max_it);
  interactive_spectrum_chart_view_->setAutoRange(0, freq_max, mag_min, mag_max);
#endif

  qInfo().noquote()
      << QString(
             "[robot_data_tool][spectrum] series='%1' bins=%2 dominant=%3 Hz")
             .arg(selectionDisplayText(key))
             .arg(static_cast<qulonglong>(sp.frequencies.size()))
             .arg(sp.dominant_frequency);
  result_view_->append(QString("%1 频域分析完成: %2 个频点，主频: %3 Hz")
                           .arg(selectionDisplayText(key))
                           .arg(static_cast<qulonglong>(sp.frequencies.size()))
                           .arg(sp.dominant_frequency));
}

void MainWindow::runOutlier() {
  const auto key = currentAnalysisSeries();
  const auto points = selectedAnalysisPoints();
  if (points.empty()) {
    result_view_->append("请先选择有数据的分析对象");
    return;
  }
  const int64_t start_ns = points.front().timestamp_ns;
  const int64_t end_ns = points.back().timestamp_ns;
  const auto outliers = controller_->outliers(key, start_ns, end_ns, 3.0);
  result_view_->append(
      QString("%1 异常值数量: %2")
          .arg(selectionDisplayText(key))
          .arg(static_cast<qulonglong>(outliers.indices.size())));
}

void MainWindow::runNoiseDistribution() {
  const auto key = currentAnalysisSeries();
  const auto points = selectedAnalysisPoints();
  if (points.size() < 2) {
    result_view_->append("噪声分布分析至少需要选中对象有 2 个数据点");
#ifdef ROBOT_DATA_TOOL_HAS_QTCHARTS
    clearNoiseHistogramChart();
#endif
    return;
  }

  const int64_t start_ns = points.front().timestamp_ns;
  const int64_t end_ns = points.back().timestamp_ns;
  const auto result = controller_->noiseDistribution(
      key, start_ns, end_ns,
      static_cast<std::size_t>(histogram_bins_spin_->value()));
  if (!result.has_value()) {
    result_view_->append("噪声分布分析失败：数据量不足或去均值后没有残差变化");
    qWarning().noquote() << "[robot_data_tool][noise_distribution] analysis "
                            "failed: unsupported data";
#ifdef ROBOT_DATA_TOOL_HAS_QTCHARTS
    clearNoiseHistogramChart();
#endif
    return;
  }

#ifdef ROBOT_DATA_TOOL_HAS_QTCHARTS
  showNoiseHistogramChart(result->histogram);
  showNoiseQqChart(result->qq_plot);
#endif
  result_view_->setPlainText(
      QString("分析对象: %1\n").arg(selectionDisplayText(key)) +
      formatNoiseDistributionResult(*result));
  qInfo().noquote()
      << QString("[robot_data_tool][noise_distribution] series='%1' bins=%2 "
                 "candidates=%3 best_sse='%4'")
             .arg(selectionDisplayText(key))
             .arg(static_cast<qulonglong>(result->histogram.bin_count))
             .arg(static_cast<qulonglong>(result->candidates.size()))
             .arg(QString::fromStdString(
                 result->candidates[result->best_sse_index].name));
}

#ifdef ROBOT_DATA_TOOL_HAS_QTCHARTS
void MainWindow::clearTimeSeries() {
  for (auto *series : time_series_) {
    interactive_time_chart_view_->chart()->removeSeries(series);
    series->deleteLater();
  }
  time_series_.clear();
}

QtCharts::QLineSeries *MainWindow::createTimeSeries(const DataSeriesKey &key) {
  auto *series = new QtCharts::QLineSeries(this);
  series->setName(selectionDisplayText(key));
  interactive_time_chart_view_->chart()->addSeries(series);
  series->attachAxis(time_axis_x_);
  series->attachAxis(time_axis_y_);
  return series;
}

void MainWindow::prepareSpectrumChart() {
  qq_chart_view_->hide();
  interactive_spectrum_chart_view_->chart()->setTitle("频谱图");
  spectrum_axis_x_->setTitleText("frequency (Hz)");
  spectrum_axis_y_->setTitleText("magnitude");
  interactive_spectrum_chart_view_->setValueLabels("frequency", "magnitude");
  interactive_spectrum_chart_view_->setValueSuffixes(" Hz", "");
}

void MainWindow::prepareNoiseQqChart() {
  qq_chart_view_->show();
  interactive_qq_chart_view_->chart()->setTitle("QQ 图");
  qq_axis_x_->setTitleText("theoretical quantile");
  qq_axis_y_->setTitleText("observed residual");
  interactive_qq_chart_view_->setValueLabels("theoretical", "observed");
  interactive_qq_chart_view_->setValueSuffixes("", "");
}

void MainWindow::prepareNoiseHistogramChart() {
  interactive_spectrum_chart_view_->chart()->setTitle("噪声残差直方图");
  spectrum_axis_x_->setTitleText("noise residual");
  spectrum_axis_y_->setTitleText("count");
  interactive_spectrum_chart_view_->setValueLabels("residual", "count");
  interactive_spectrum_chart_view_->setValueSuffixes("", "");
}

void MainWindow::showNoiseHistogramChart(const NoiseHistogram &histogram) {
  prepareNoiseHistogramChart();
  interactive_spectrum_chart_view_->restoreAutoRange();
  spectrum_series_->clear();

  const auto points = buildHistogramStepPoints(histogram);
  for (const auto &point : points) {
    spectrum_series_->append(static_cast<qreal>(point.x),
                             static_cast<qreal>(point.y));
  }

  if (points.empty()) {
    interactive_spectrum_chart_view_->setAutoRange(-1, 1, 0, 1);
    return;
  }

  const double max_count = maxHistogramCount(histogram);
  const qreal y_max =
      max_count <= 0.0 ? 1.0 : static_cast<qreal>(max_count * 1.1);
  interactive_spectrum_chart_view_->setAutoRange(
      static_cast<qreal>(histogram.min_value),
      static_cast<qreal>(histogram.max_value), 0, y_max);
}

void MainWindow::clearNoiseHistogramChart() {
  prepareNoiseHistogramChart();
  spectrum_series_->clear();
  interactive_spectrum_chart_view_->restoreAutoRange();
  interactive_spectrum_chart_view_->setAutoRange(-1, 1, 0, 1);
  clearNoiseQqChart();
}

void MainWindow::showNoiseQqChart(const NoiseQqPlot &plot) {
  prepareNoiseQqChart();
  interactive_qq_chart_view_->restoreAutoRange();
  qq_series_->clear();
  qq_reference_series_->clear();

  if (plot.points.empty()) {
    interactive_qq_chart_view_->setAutoRange(-1, 1, -1, 1);
    return;
  }

  double min_value = std::numeric_limits<double>::infinity();
  double max_value = -std::numeric_limits<double>::infinity();
  for (const auto &point : plot.points) {
    qq_series_->append(static_cast<qreal>(point.theoretical),
                       static_cast<qreal>(point.observed));
    min_value = std::min({min_value, point.theoretical, point.observed});
    max_value = std::max({max_value, point.theoretical, point.observed});
  }

  const auto [range_min, range_max] = paddedRange(min_value, max_value);
  qq_reference_series_->append(range_min, range_min);
  qq_reference_series_->append(range_max, range_max);
  interactive_qq_chart_view_->setAutoRange(range_min, range_max, range_min,
                                           range_max);
}

void MainWindow::clearNoiseQqChart() {
  prepareNoiseQqChart();
  qq_series_->clear();
  qq_reference_series_->clear();
  interactive_qq_chart_view_->restoreAutoRange();
  interactive_qq_chart_view_->setAutoRange(-1, 1, -1, 1);
}
#endif

TopicInfo MainWindow::currentTopic() const {
  const int row = topic_list_->currentRow();
  if (row < 0 || row >= static_cast<int>(topics_.size())) {
    return {};
  }

  const QString selected_name =
      topic_list_->item(row)->data(Qt::UserRole).toString();
  auto it = std::find_if(topics_.begin(), topics_.end(),
                         [&selected_name](const TopicInfo &t) {
                           return t.name == selected_name.toStdString();
                         });
  if (it == topics_.end()) {
    return {};
  }
  return *it;
}

TopicFieldSelection MainWindow::currentSelection() const {
  const auto topic = currentTopic();
  if (topic.name.empty() || !field_combo_->isEnabled() ||
      field_combo_->currentData().isNull()) {
    return {};
  }

  TopicFieldSelection selection;
  selection.topic_name = topic.name;
  selection.message_type = topic.type;
  selection.field_path = field_combo_->currentData().toString().toStdString();
  return selection;
}

DataSeriesKey MainWindow::currentAnalysisSeries() const {
  const int row = analysis_series_combo_->currentIndex();
  if (row < 0 || row >= static_cast<int>(analysis_series_.size())) {
    return {};
  }
  return analysis_series_[static_cast<std::size_t>(row)];
}

std::vector<DataPoint> MainWindow::selectedAnalysisPoints() const {
  const auto key = currentAnalysisSeries();
  if (key.topic_name.empty() || key.field_path.empty()) {
    return {};
  }
  return controller_->snapshot(key);
}

void MainWindow::refreshPendingSelections() {
  const int previous_row = selection_list_->currentRow();
  selection_list_->clear();

  for (const auto &selection : pending_selections_) {
    auto *item =
        new QListWidgetItem(selectionDisplayText(selection), selection_list_);
    item->setToolTip(QString("topic: %1\ntype: %2\nfield: %3")
                         .arg(QString::fromStdString(selection.topic_name),
                              QString::fromStdString(selection.message_type),
                              QString::fromStdString(selection.field_path)));
  }

  if (!pending_selections_.empty()) {
    const int next_row =
        previous_row < 0
            ? 0
            : std::min(previous_row,
                       static_cast<int>(pending_selections_.size()) - 1);
    selection_list_->setCurrentRow(next_row);
  }

  updateSelectionControls();
}

void MainWindow::refreshAnalysisSeriesChoices() {
  const auto previous_key = currentAnalysisSeries();
  const auto next_series = controller_->availableSeries();

  if (next_series == analysis_series_) {
    return;
  }

  analysis_series_ = next_series;
  analysis_series_combo_->clear();

  if (analysis_series_.empty()) {
    analysis_series_combo_->addItem("暂无数据");
    analysis_series_combo_->setEnabled(false);
    return;
  }

  int selected_row = 0;
  for (std::size_t i = 0; i < analysis_series_.size(); ++i) {
    analysis_series_combo_->addItem(selectionDisplayText(analysis_series_[i]));
    if (analysis_series_[i] == previous_key) {
      selected_row = static_cast<int>(i);
    }
  }

  analysis_series_combo_->setEnabled(true);
  analysis_series_combo_->setCurrentIndex(selected_row);
}

void MainWindow::updateSelectionControls() {
  add_selection_btn_->setEnabled(!currentSelection().topic_name.empty());
  start_btn_->setEnabled(!pending_selections_.empty());
  remove_selection_btn_->setEnabled(
      selection_list_->currentRow() >= 0 &&
      selection_list_->currentRow() <
          static_cast<int>(pending_selections_.size()));
}

bool MainWindow::hasPendingSelection(
    const TopicFieldSelection &selection) const {
  return std::find_if(pending_selections_.begin(), pending_selections_.end(),
                      [&selection](const TopicFieldSelection &candidate) {
                        return candidate.topic_name == selection.topic_name &&
                               candidate.message_type ==
                                   selection.message_type &&
                               candidate.field_path == selection.field_path;
                      }) != pending_selections_.end();
}

} // namespace robot_data_tool
