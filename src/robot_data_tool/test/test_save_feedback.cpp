#include <gtest/gtest.h>

#include <string>
#include <vector>

#include "robot_data_tool/gui/save_feedback.hpp"

TEST(SaveFeedback, BuildsNoDataMessage) {
  const auto message = robot_data_tool::formatSaveNoDataMessage("CSV");

  EXPECT_EQ(message.toStdString(), "当前没有数据可保存，CSV 未保存");
}

TEST(SaveFeedback, BuildsSuccessMessageWithPathAndCount) {
  const auto message =
      robot_data_tool::formatSaveSuccessMessage("CSV", "/tmp/data.csv", 3);

  EXPECT_EQ(message.toStdString(), "已保存 CSV: /tmp/data.csv，共 3 条数据");
}

TEST(SaveFeedback, BuildsFailureMessageWithError) {
  const auto message =
      robot_data_tool::formatSaveFailureMessage("CSV", "无法打开文件");

  EXPECT_EQ(message.toStdString(), "保存 CSV 失败: 无法打开文件");
}

TEST(SaveFeedback, ChoosesPathBeforeCountingData) {
  std::vector<std::string> events;

  const auto result = robot_data_tool::runSaveDataFlow(
      "CSV",
      [&events]() {
        events.push_back("choose_path");
        return QString("/tmp/data.csv");
      },
      [&events]() {
        events.push_back("count_points");
        return std::size_t{3};
      },
      [&events](const QString &path, std::string &) {
        events.push_back("save:" + path.toStdString());
        return true;
      });

  ASSERT_EQ(events.size(), 3u);
  EXPECT_EQ(events[0], "choose_path");
  EXPECT_EQ(events[1], "count_points");
  EXPECT_EQ(events[2], "save:/tmp/data.csv");
  EXPECT_EQ(result.outcome, robot_data_tool::SaveFlowOutcome::Saved);
  EXPECT_EQ(result.point_count, 3u);
  EXPECT_EQ(result.message.toStdString(),
            "已保存 CSV: /tmp/data.csv，共 3 条数据");
}

TEST(SaveFeedback, CancelDoesNotCountOrSaveData) {
  bool counted = false;
  bool saved = false;

  const auto result = robot_data_tool::runSaveDataFlow(
      "CSV", []() { return QString(); },
      [&counted]() {
        counted = true;
        return std::size_t{1};
      },
      [&saved](const QString &, std::string &) {
        saved = true;
        return true;
      });

  EXPECT_FALSE(counted);
  EXPECT_FALSE(saved);
  EXPECT_EQ(result.outcome, robot_data_tool::SaveFlowOutcome::Canceled);
  EXPECT_TRUE(result.message.isEmpty());
}

TEST(SaveFeedback, PrepareSaveRequestDoesNotWriteData) {
  std::vector<std::string> events;

  const auto request = robot_data_tool::prepareSaveDataFlow(
      "CSV",
      [&events]() {
        events.push_back("choose_path");
        return QString("/tmp/multi.csv");
      },
      [&events]() {
        events.push_back("count_points");
        return std::size_t{42};
      });

  ASSERT_EQ(events.size(), 2u);
  EXPECT_EQ(events[0], "choose_path");
  EXPECT_EQ(events[1], "count_points");
  EXPECT_EQ(request.outcome, robot_data_tool::SaveFlowOutcome::Ready);
  EXPECT_EQ(request.file_path.toStdString(), "/tmp/multi.csv");
  EXPECT_EQ(request.point_count, 42u);
}

TEST(SaveFeedback, BuildsAsyncSaveCompletionMessages) {
  const auto success = robot_data_tool::finishSaveDataFlow(
      "CSV", "/tmp/multi.csv", 42, true, "");
  EXPECT_EQ(success.outcome, robot_data_tool::SaveFlowOutcome::Saved);
  EXPECT_EQ(success.message.toStdString(),
            "已保存 CSV: /tmp/multi.csv，共 42 条数据");

  const auto failure = robot_data_tool::finishSaveDataFlow(
      "CSV", "/tmp/multi.csv", 42, false, "写入失败");
  EXPECT_EQ(failure.outcome, robot_data_tool::SaveFlowOutcome::Failed);
  EXPECT_EQ(failure.message.toStdString(), "保存 CSV 失败: 写入失败");
}
