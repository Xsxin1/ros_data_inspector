#include <memory>

#include <QApplication>
#include <QPointF>
#include <QString>
#include <QtCharts/QChart>
#include <QtCharts/QLineSeries>
#include <QtCharts/QValueAxis>
#include <gtest/gtest.h>

#include "robot_data_tool/gui/interactive_chart_view.hpp"

namespace {

QApplication *ensureApplication() {
  if (QApplication::instance() != nullptr) {
    return qobject_cast<QApplication *>(QApplication::instance());
  }

  qputenv("QT_QPA_PLATFORM", "offscreen");
  static int argc = 1;
  static char app_name[] = "test_interactive_chart_view";
  static char *argv[] = {app_name, nullptr};
  static QApplication app(argc, argv);
  return &app;
}

struct ChartFixture {
  robot_data_tool::InteractiveChartView *view{nullptr};
  QtCharts::QValueAxis *x_axis{nullptr};
  QtCharts::QValueAxis *y_axis{nullptr};
};

ChartFixture makeChartView() {
  auto *chart = new QtCharts::QChart();
  auto *series = new QtCharts::QLineSeries();
  series->append(0.0, 0.0);
  series->append(10.0, 10.0);
  chart->addSeries(series);

  auto *x_axis = new QtCharts::QValueAxis();
  auto *y_axis = new QtCharts::QValueAxis();
  x_axis->setRange(0.0, 10.0);
  y_axis->setRange(-5.0, 5.0);
  chart->addAxis(x_axis, Qt::AlignBottom);
  chart->addAxis(y_axis, Qt::AlignLeft);
  series->attachAxis(x_axis);
  series->attachAxis(y_axis);

  auto *view = new robot_data_tool::InteractiveChartView(chart);
  view->setAxes(x_axis, y_axis);
  view->resize(400, 300);
  return {view, x_axis, y_axis};
}

} // namespace

TEST(InteractiveChartView, FormatsValueTooltipWithLabelsAndSuffixes) {
  ensureApplication();
  auto fixture = makeChartView();
  std::unique_ptr<robot_data_tool::InteractiveChartView> view(fixture.view);

  view->setValueLabels("frequency", "magnitude");
  view->setValueSuffixes(" Hz", "");

  EXPECT_EQ(view->tooltipTextForValue(QPointF(12.5, 0.75)),
            QString("frequency: 12.5 Hz\nmagnitude: 0.75"));
}

TEST(InteractiveChartView, ManualZoomDisablesAutoRangeAndRestoreReappliesIt) {
  ensureApplication();
  auto fixture = makeChartView();
  std::unique_ptr<robot_data_tool::InteractiveChartView> view(fixture.view);

  view->setAutoRange(0.0, 10.0, -5.0, 5.0);
  ASSERT_TRUE(view->autoRangeEnabled());

  ASSERT_TRUE(view->applyZoomAt(QPointF(5.0, 0.0), 0.5));
  EXPECT_FALSE(view->autoRangeEnabled());
  EXPECT_DOUBLE_EQ(fixture.x_axis->min(), 2.5);
  EXPECT_DOUBLE_EQ(fixture.x_axis->max(), 7.5);
  EXPECT_DOUBLE_EQ(fixture.y_axis->min(), -2.5);
  EXPECT_DOUBLE_EQ(fixture.y_axis->max(), 2.5);

  view->setAutoRange(0.0, 20.0, -10.0, 10.0);
  EXPECT_FALSE(view->autoRangeEnabled());
  EXPECT_DOUBLE_EQ(fixture.x_axis->min(), 2.5);
  EXPECT_DOUBLE_EQ(fixture.x_axis->max(), 7.5);

  view->restoreAutoRange();
  EXPECT_TRUE(view->autoRangeEnabled());
  EXPECT_DOUBLE_EQ(fixture.x_axis->min(), 0.0);
  EXPECT_DOUBLE_EQ(fixture.x_axis->max(), 20.0);
  EXPECT_DOUBLE_EQ(fixture.y_axis->min(), -10.0);
  EXPECT_DOUBLE_EQ(fixture.y_axis->max(), 10.0);
}
