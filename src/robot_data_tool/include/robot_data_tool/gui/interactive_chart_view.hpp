#pragma once

#ifdef ROBOT_DATA_TOOL_HAS_QTCHARTS

#include <QString>
#include <QtCharts/QChartView>

namespace QtCharts {
class QValueAxis;
} // namespace QtCharts

namespace robot_data_tool {

class InteractiveChartView : public QtCharts::QChartView {
public:
  explicit InteractiveChartView(QtCharts::QChart *chart,
                                QWidget *parent = nullptr);

  void setAxes(QtCharts::QValueAxis *x_axis, QtCharts::QValueAxis *y_axis);
  void setValueLabels(const QString &x_label, const QString &y_label);
  void setValueSuffixes(const QString &x_suffix, const QString &y_suffix);

  QString tooltipTextForValue(const QPointF &value) const;

  bool autoRangeEnabled() const;
  void setAutoRange(qreal x_min, qreal x_max, qreal y_min, qreal y_max);
  void restoreAutoRange();
  bool applyZoomAt(const QPointF &center, qreal scale_factor);

protected:
  void leaveEvent(QEvent *event) override;
  void mouseDoubleClickEvent(QMouseEvent *event) override;
  void mouseMoveEvent(QMouseEvent *event) override;
  void mousePressEvent(QMouseEvent *event) override;
  void mouseReleaseEvent(QMouseEvent *event) override;
  void wheelEvent(QWheelEvent *event) override;

private:
  void applyStoredAutoRange();
  void setAutoRangeEnabled(bool enabled);

  QtCharts::QValueAxis *x_axis_{nullptr};
  QtCharts::QValueAxis *y_axis_{nullptr};
  QString x_label_{"x"};
  QString y_label_{"y"};
  QString x_suffix_;
  QString y_suffix_;
  bool auto_range_enabled_{true};
  bool has_stored_auto_range_{false};
  qreal auto_x_min_{0.0};
  qreal auto_x_max_{1.0};
  qreal auto_y_min_{-1.0};
  qreal auto_y_max_{1.0};
  QPoint drag_start_pos_;
};

} // namespace robot_data_tool

#endif // ROBOT_DATA_TOOL_HAS_QTCHARTS
