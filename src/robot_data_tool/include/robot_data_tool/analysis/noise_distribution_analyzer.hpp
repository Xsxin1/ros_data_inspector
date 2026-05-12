#pragma once

#include <cstddef>
#include <optional>
#include <string>
#include <vector>

namespace robot_data_tool {

enum class NoiseDistributionKind {
  Gaussian,
  Uniform,
  Laplace,
};

struct NoiseHistogramBin {
  double lower_bound{0.0};
  double upper_bound{0.0};
  double center{0.0};
  std::size_t count{0};
};

struct NoiseHistogram {
  std::size_t sample_count{0};
  std::size_t bin_count{0};
  double min_value{0.0};
  double max_value{0.0};
  double bin_width{0.0};
  std::size_t peak_bin_index{0};
  double peak_center{0.0};
  std::vector<NoiseHistogramBin> bins;
};

struct NoiseDistributionParameter {
  std::string name;
  double value{0.0};
};

struct NoiseDistributionCandidate {
  NoiseDistributionKind kind{NoiseDistributionKind::Gaussian};
  std::string name;
  std::vector<NoiseDistributionParameter> parameters;
  std::vector<double> expected_counts;
  double histogram_sse{0.0};
  double chi_square{0.0};
};

struct NoiseQqPoint {
  double theoretical{0.0};
  double observed{0.0};
};

struct NoiseQqPlot {
  NoiseDistributionKind kind{NoiseDistributionKind::Gaussian};
  std::string distribution_name;
  std::vector<NoiseQqPoint> points;
};

constexpr std::size_t kNoNoiseDistributionFit =
    static_cast<std::size_t>(-1);

struct NoiseDistributionResult {
  double signal_mean{0.0};
  double residual_mean{0.0};
  double residual_stddev{0.0};
  double residual_rms{0.0};
  double residual_min{0.0};
  double residual_max{0.0};
  NoiseHistogram histogram;
  std::vector<NoiseDistributionCandidate> candidates;
  NoiseQqPlot qq_plot;
  std::size_t best_sse_index{kNoNoiseDistributionFit};
  std::size_t best_chi_square_index{kNoNoiseDistributionFit};
};

class NoiseDistributionAnalyzer {
public:
  std::optional<NoiseDistributionResult>
  analyze(const std::vector<double> &values) const;
  std::optional<NoiseDistributionResult>
  analyze(const std::vector<double> &values,
          std::size_t histogram_bin_count) const;
};

} // namespace robot_data_tool
