#include <gtest/gtest.h>

#include <cmath>
#include <numeric>
#include <vector>

#include "robot_data_tool/analysis/noise_distribution_analyzer.hpp"

namespace {

std::size_t totalHistogramCount(
    const robot_data_tool::NoiseHistogram &histogram) {
  return std::accumulate(
      histogram.bins.begin(), histogram.bins.end(), std::size_t{0},
      [](std::size_t total, const robot_data_tool::NoiseHistogramBin &bin) {
        return total + bin.count;
      });
}

const robot_data_tool::NoiseDistributionCandidate *
findCandidate(const robot_data_tool::NoiseDistributionResult &result,
              robot_data_tool::NoiseDistributionKind kind) {
  for (const auto &candidate : result.candidates) {
    if (candidate.kind == kind) {
      return &candidate;
    }
  }
  return nullptr;
}

} // namespace

TEST(NoiseDistributionAnalyzer, BuildsResidualHistogramBeforeScoring) {
  const std::vector<double> values = {8.0, 9.0, 10.0, 11.0, 12.0};

  const robot_data_tool::NoiseDistributionAnalyzer analyzer;
  const auto result = analyzer.analyze(values);

  ASSERT_TRUE(result.has_value());
  EXPECT_DOUBLE_EQ(result->signal_mean, 10.0);
  EXPECT_NEAR(result->residual_mean, 0.0, 1e-12);
  EXPECT_DOUBLE_EQ(result->residual_min, -2.0);
  EXPECT_DOUBLE_EQ(result->residual_max, 2.0);
  ASSERT_GE(result->histogram.bin_count, 1u);
  EXPECT_EQ(result->histogram.sample_count, values.size());
  EXPECT_EQ(totalHistogramCount(result->histogram), values.size());
  ASSERT_LT(result->histogram.peak_bin_index, result->histogram.bins.size());
  EXPECT_GT(result->histogram.bin_width, 0.0);
  EXPECT_TRUE(std::isfinite(result->histogram.peak_center));
}

TEST(NoiseDistributionAnalyzer, ScoresGaussianUniformAndLaplaceFromHistogram) {
  const std::vector<double> values = {4.9, 5.1, 4.95, 5.05, 5.0, 5.02, 4.98};

  const robot_data_tool::NoiseDistributionAnalyzer analyzer;
  const auto result = analyzer.analyze(values);

  ASSERT_TRUE(result.has_value());

  const auto *gaussian =
      findCandidate(*result, robot_data_tool::NoiseDistributionKind::Gaussian);
  ASSERT_NE(gaussian, nullptr);
  ASSERT_EQ(gaussian->parameters.size(), 2u);
  EXPECT_TRUE(std::isfinite(gaussian->histogram_sse));
  EXPECT_TRUE(std::isfinite(gaussian->chi_square));

  const auto *uniform =
      findCandidate(*result, robot_data_tool::NoiseDistributionKind::Uniform);
  ASSERT_NE(uniform, nullptr);
  ASSERT_EQ(uniform->parameters.size(), 2u);
  EXPECT_NEAR(uniform->parameters[0].value, result->residual_min, 1e-12);
  EXPECT_NEAR(uniform->parameters[1].value, result->residual_max, 1e-12);

  const auto *laplace =
      findCandidate(*result, robot_data_tool::NoiseDistributionKind::Laplace);
  ASSERT_NE(laplace, nullptr);
  ASSERT_EQ(laplace->parameters.size(), 2u);
  EXPECT_GT(laplace->parameters[1].value, 0.0);
}

TEST(NoiseDistributionAnalyzer, SelectsBestCandidateByHistogramSse) {
  const std::vector<double> values = {1.0, 1.1, 0.9, 1.05, 0.95, 1.2, 0.8};

  const robot_data_tool::NoiseDistributionAnalyzer analyzer;
  const auto result = analyzer.analyze(values);

  ASSERT_TRUE(result.has_value());
  ASSERT_NE(result->best_sse_index,
            robot_data_tool::kNoNoiseDistributionFit);
  ASSERT_LT(result->best_sse_index, result->candidates.size());

  for (const auto &candidate : result->candidates) {
    EXPECT_LE(result->candidates[result->best_sse_index].histogram_sse,
              candidate.histogram_sse);
  }
}

TEST(NoiseDistributionAnalyzer, UsesRequestedHistogramResolution) {
  std::vector<double> values;
  for (int i = 0; i < 200; ++i) {
    values.push_back(10.0 + std::sin(static_cast<double>(i) * 0.15));
  }

  const robot_data_tool::NoiseDistributionAnalyzer analyzer;
  const auto result = analyzer.analyze(values, 64);

  ASSERT_TRUE(result.has_value());
  EXPECT_EQ(result->histogram.bin_count, 64u);
  EXPECT_EQ(result->histogram.bins.size(), 64u);
  EXPECT_EQ(totalHistogramCount(result->histogram), values.size());
}

TEST(NoiseDistributionAnalyzer, BuildsQqPlotForBestSseCandidate) {
  const std::vector<double> values = {9.8, 10.0, 10.2, 9.9, 10.1,
                                      9.7, 10.3, 9.95, 10.05};

  const robot_data_tool::NoiseDistributionAnalyzer analyzer;
  const auto result = analyzer.analyze(values, 32);

  ASSERT_TRUE(result.has_value());
  ASSERT_NE(result->best_sse_index,
            robot_data_tool::kNoNoiseDistributionFit);
  EXPECT_EQ(result->qq_plot.kind,
            result->candidates[result->best_sse_index].kind);
  EXPECT_EQ(result->qq_plot.distribution_name,
            result->candidates[result->best_sse_index].name);
  ASSERT_EQ(result->qq_plot.points.size(), values.size());

  double previous_theoretical = result->qq_plot.points.front().theoretical;
  for (const auto &point : result->qq_plot.points) {
    EXPECT_TRUE(std::isfinite(point.theoretical));
    EXPECT_TRUE(std::isfinite(point.observed));
    EXPECT_GE(point.theoretical, previous_theoretical);
    previous_theoretical = point.theoretical;
  }
}

TEST(NoiseDistributionAnalyzer, RejectsInsufficientOrConstantData) {
  const robot_data_tool::NoiseDistributionAnalyzer analyzer;

  EXPECT_FALSE(analyzer.analyze({}).has_value());
  EXPECT_FALSE(analyzer.analyze({1.0}).has_value());
  EXPECT_FALSE(analyzer.analyze({2.0, 2.0, 2.0}).has_value());
}
