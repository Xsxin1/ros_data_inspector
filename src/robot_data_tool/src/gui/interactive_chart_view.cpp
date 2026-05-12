#include "robot_data_tool/gui/interactive_chart_view.hpp"

#ifdef ROBOT_DATA_TOOL_HAS_QTCHARTS

#include <algorithm>
#include <cmath>

#include <QEvent>
#include <QLocale>
#include <QMouseEvent>
#include <QPainter>
#include <QToolTip>
#include <QWheelEvent>
#include <QtCharts/QChart>
#include <QtCharts/QValueAxis>

namespace robot_data_tool {

InteractiveChartView::InteractiveChartView(QtCharts::QChart *chart,
                                           QWidget *parent)
    : QtCharts::QChartView(chart, parent) {
  setRenderHint(QPainter::Antialiasing);
  setMouseTracking(true);
  if (viewport() != nullptr) {
    viewport()->setMouseTracking(true);
  }
  setRubberBand(QtCharts::QChartView::RectangleRubberBand);
}

void InteractiveChartView::setAxes(QtCharts::QValueAxis *x_axis,
                                   QtCharts::QValueAxis *y_axis) {
  x_axis_ = x_axis;
  y_axis_ = y_axis;
}

void InteractiveChartView::setValueLabels(const QString &x_label,
                                          const QString &y_label) {
  x_label_ = x_label;
  y_label_ = y_label;
}

void InteractiveChartView::setValueSuffixes(const QString &x_suffix,
                                            const QString &y_suffix) {
  x_suffix_ = x_suffix;
  y_suffix_ = y_suffix;
}

QString InteractiveChartView::tooltipTextForValue(const QPointF &value) const {
  const QLocale locale;
  return QString("%1: %2%3\n%4: %5%6")
      .arg(x_label_, locale.toString(value.x(), 'g', 6), x_suffix_, y_label_,
           locale.toString(value.y(), 'g', 6), y_suffix_);
}

bool InteractiveChartView::autoRangeEnabled() const {
  return auto_range_enabled_;
}

void InteractiveChartView::setAutoRange(qreal x_min, qreal x_max, qreal y_min,
                                        qreal y_max) {
  auto_x_min_ = x_min;
  auto_x_max_ = x_max;
  auto_y_min_ = y_min;
  auto_y_max_ = y_max;
  has_stored_auto_range_ = true;

  if (auto_range_enabled_) {
    applyStoredAutoRange();
  }
}

void InteractiveChartView::restoreAutoRange() {
  setAutoRangeEnabled(true);
  applyStoredAutoRange();
}

bool InteractiveChartView::applyZoomAt(const QPointF &center,
                                       qreal scale_factor) {
  if (x_axis_ == nullptr || y_axis_ == nullptr || !std::isfinite(scale_factor) ||
      scale_factor <= 0.0) {
    return false;
  }

  const qreal x_min = x_axis_->min();
  const qreal x_max = x_axis_->max();
  const qreal y_min = y_axis_->min();
  const qreal y_max = y_axis_->max();
  const qreal x_span = x_max - x_min;
  const qreal y_span = y_max - y_min;
  if (x_span <= 0.0 || y_span <= 0.0) {
    return false;
  }

  const qreal x_ratio = std::clamp((center.x() - x_min) / x_span, 0.0, 1.0);
  const qreal y_ratio = std::clamp((center.y() - y_min) / y_span, 0.0, 1.0);
  const qreal new_x_span = x_span * scale_factor;
  const qreal new_y_span = y_span * scale_factor;

  x_axis_->setRange(center.x() - new_x_span * x_ratio,
                    center.x() + new_x_span * (1.0 - x_ratio));
  y_axis_->setRange(center.y() - new_y_span * y_ratio,
                    center.y() + new_y_span * (1.0 - y_ratio));
  setAutoRangeEnabled(false);
  return true;
}

void InteractiveChartView::leaveEvent(QEvent *event) {
  QToolTip::hideText();
  QtCharts::QChartView::leaveEvent(event);
}

void InteractiveChartView::mouseDoubleClickEvent(QMouseEvent *event) {
  if (event->button() == Qt::LeftButton) {
    restoreAutoRange();
    event->accept();
    return;
  }
  QtCharts::QChartView::mouseDoubleClickEvent(event);
}

void InteractiveChartView::mouseMoveEvent(QMouseEvent *event) {
  if (chart() != nullptr && chart()->plotArea().contains(event->pos())) {
    const QPointF value = chart()->mapToValue(event->pos());
    QToolTip::showText(event->globalPos(), tooltipTextForValue(value), this);
  } else {
    QToolTip::hideText();
  }
  QtCharts::QChartView::mouseMoveEvent(event);
}

void InteractiveChartView::mousePressEvent(QMouseEvent *event) {
  if (event->button() == Qt::RightButton) {
    restoreAutoRange();
    event->accept();
    return;
  }
  if (event->button() == Qt::LeftButton) {
    drag_start_pos_ = event->pos();
  }
  QtCharts::QChartView::mousePressEvent(event);
}

void InteractiveChartView::mouseReleaseEvent(QMouseEvent *event) {
  const bool was_left_drag =
      event->button() == Qt::LeftButton &&
      (event->pos() - drag_start_pos_).manhattanLength() > 4;
  QtCharts::QChartView::mouseReleaseEvent(event);
  if (was_left_drag) {
    setAutoRangeEnabled(false);
  }
}

void InteractiveChartView::wheelEvent(QWheelEvent *event) {
  if (chart() == nullptr || event->angleDelta().y() == 0) {
    QtCharts::QChartView::wheelEvent(event);
    return;
  }

  const qreal factor = event->angleDelta().y() > 0 ? 0.8 : 1.25;
  if (applyZoomAt(chart()->mapToValue(event->position()), factor)) {
    event->accept();
    return;
  }
  QtCharts::QChartView::wheelEvent(event);
}

void InteractiveChartView::applyStoredAutoRange() {
  if (!has_stored_auto_range_ || x_axis_ == nullptr || y_axis_ == nullptr) {
    return;
  }
  x_axis_->setRange(auto_x_min_, auto_x_max_);
  y_axis_->setRange(auto_y_min_, auto_y_max_);
}

void InteractiveChartView::setAutoRangeEnabled(bool enabled) {
  auto_range_enabled_ = enabled;
}

} // namespace robot_data_tool

#endif // ROBOT_DATA_TOOL_HAS_QTCHARTS
