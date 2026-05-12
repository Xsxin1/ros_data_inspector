#include "robot_data_tool/analysis/noise_distribution_analyzer.hpp"

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <numeric>

namespace robot_data_tool {

namespace {

constexpr double kSqrt2 = 1.41421356237309504880168872420969808;
constexpr double kEpsilon = 1e-12;
constexpr std::size_t kMaxHistogramBins = 512;

double meanOf(const std::vector<double> &values) {
  return std::accumulate(values.begin(), values.end(), 0.0) /
         static_cast<double>(values.size());
}

double stddevOf(const std::vector<double> &values, double mean) {
  double squared_sum = 0.0;
  for (const double value : values) {
    const double diff = value - mean;
    squared_sum += diff * diff;
  }
  return std::sqrt(squared_sum / static_cast<double>(values.size()));
}

double rmsOf(const std::vector<double> &values) {
  double squared_sum = 0.0;
  for (const double value : values) {
    squared_sum += value * value;
  }
  return std::sqrt(squared_sum / static_cast<double>(values.size()));
}

double percentileFromSorted(const std::vector<double> &sorted, double p) {
  if (sorted.empty()) {
    return 0.0;
  }

  const double idx = p * static_cast<double>(sorted.size() - 1);
  const auto lo = static_cast<std::size_t>(std::floor(idx));
  const auto hi = static_cast<std::size_t>(std::ceil(idx));
  if (lo == hi) {
    return sorted[lo];
  }

  const double t = idx - static_cast<double>(lo);
  return sorted[lo] * (1.0 - t) + sorted[hi] * t;
}

double medianOfSorted(const std::vector<double> &sorted) {
  return percentileFromSorted(sorted, 0.5);
}

std::size_t chooseBinCount(const std::vector<double> &sorted) {
  const double min_value = sorted.front();
  const double max_value = sorted.back();
  const double range = max_value - min_value;
  if (range <= kEpsilon) {
    return 0;
  }

  const double n = static_cast<double>(sorted.size());
  const double q1 = percentileFromSorted(sorted, 0.25);
  const double q3 = percentileFromSorted(sorted, 0.75);
  const double iqr = q3 - q1;
  if (iqr > kEpsilon) {
    const double fd_width = 2.0 * iqr / std::cbrt(n);
    if (fd_width > kEpsilon) {
      const auto bins =
          static_cast<std::size_t>(std::ceil(range / fd_width));
      if (bins > 0) {
        return std::clamp<std::size_t>(bins, 1, kMaxHistogramBins);
      }
    }
  }

  return std::clamp<std::size_t>(
      static_cast<std::size_t>(std::ceil(std::sqrt(n))), 1,
      kMaxHistogramBins);
}

std::size_t normalizeRequestedBinCount(std::size_t requested_bin_count) {
  return std::clamp<std::size_t>(requested_bin_count, 1, kMaxHistogramBins);
}

NoiseHistogram buildHistogram(const std::vector<double> &sorted,
                              std::size_t bin_count) {
  NoiseHistogram histogram;
  histogram.sample_count = sorted.size();
  histogram.bin_count = bin_count;
  histogram.min_value = sorted.front();
  histogram.max_value = sorted.back();
  histogram.bin_width =
      (histogram.max_value - histogram.min_value) /
      static_cast<double>(bin_count);

  histogram.bins.reserve(bin_count);
  for (std::size_t i = 0; i < bin_count; ++i) {
    NoiseHistogramBin bin;
    bin.lower_bound =
        histogram.min_value + static_cast<double>(i) * histogram.bin_width;
    bin.upper_bound = i + 1 == bin_count
                          ? histogram.max_value
                          : bin.lower_bound + histogram.bin_width;
    bin.center = (bin.lower_bound + bin.upper_bound) / 2.0;
    histogram.bins.push_back(bin);
  }

  for (const double value : sorted) {
    std::size_t index = 0;
    if (histogram.bin_width > kEpsilon) {
      index = static_cast<std::size_t>(
          std::floor((value - histogram.min_value) / histogram.bin_width));
    }
    if (index >= bin_count) {
      index = bin_count - 1;
    }
    ++histogram.bins[index].count;
  }

  auto peak_it = std::max_element(
      histogram.bins.begin(), histogram.bins.end(),
      [](const NoiseHistogramBin &lhs, const NoiseHistogramBin &rhs) {
        return lhs.count < rhs.count;
      });
  histogram.peak_bin_index =
      static_cast<std::size_t>(std::distance(histogram.bins.begin(), peak_it));
  histogram.peak_center = peak_it->center;
  return histogram;
}

double gaussianCdf(double x, double location, double sigma) {
  return 0.5 * (1.0 + std::erf((x - location) / (sigma * kSqrt2)));
}

double uniformCdf(double x, double min_value, double max_value) {
  if (x <= min_value) {
    return 0.0;
  }
  if (x >= max_value) {
    return 1.0;
  }
  return (x - min_value) / (max_value - min_value);
}

double laplaceCdf(double x, double location, double scale) {
  if (x < location) {
    return 0.5 * std::exp((x - location) / scale);
  }
  return 1.0 - 0.5 * std::exp(-(x - location) / scale);
}

double inverseStandardNormal(double probability) {
  const double p = std::clamp(probability, kEpsilon, 1.0 - kEpsilon);

  constexpr double a1 = -3.969683028665376e+01;
  constexpr double a2 = 2.209460984245205e+02;
  constexpr double a3 = -2.759285104469687e+02;
  constexpr double a4 = 1.383577518672690e+02;
  constexpr double a5 = -3.066479806614716e+01;
  constexpr double a6 = 2.506628277459239e+00;

  constexpr double b1 = -5.447609879822406e+01;
  constexpr double b2 = 1.615858368580409e+02;
  constexpr double b3 = -1.556989798598866e+02;
  constexpr double b4 = 6.680131188771972e+01;
  constexpr double b5 = -1.328068155288572e+01;

  constexpr double c1 = -7.784894002430293e-03;
  constexpr double c2 = -3.223964580411365e-01;
  constexpr double c3 = -2.400758277161838e+00;
  constexpr double c4 = -2.549732539343734e+00;
  constexpr double c5 = 4.374664141464968e+00;
  constexpr double c6 = 2.938163982698783e+00;

  constexpr double d1 = 7.784695709041462e-03;
  constexpr double d2 = 3.224671290700398e-01;
  constexpr double d3 = 2.445134137142996e+00;
  constexpr double d4 = 3.754408661907416e+00;

  constexpr double p_low = 0.02425;
  constexpr double p_high = 1.0 - p_low;

  if (p < p_low) {
    const double q = std::sqrt(-2.0 * std::log(p));
    return (((((c1 * q + c2) * q + c3) * q + c4) * q + c5) * q + c6) /
           ((((d1 * q + d2) * q + d3) * q + d4) * q + 1.0);
  }

  if (p > p_high) {
    const double q = std::sqrt(-2.0 * std::log(1.0 - p));
    return -(((((c1 * q + c2) * q + c3) * q + c4) * q + c5) * q + c6) /
           ((((d1 * q + d2) * q + d3) * q + d4) * q + 1.0);
  }

  const double q = p - 0.5;
  const double r = q * q;
  return (((((a1 * r + a2) * r + a3) * r + a4) * r + a5) * r + a6) * q /
         (((((b1 * r + b2) * r + b3) * r + b4) * r + b5) * r + 1.0);
}

double gaussianQuantile(double probability, double location, double sigma) {
  return location + sigma * inverseStandardNormal(probability);
}

double uniformQuantile(double probability, double min_value, double max_value) {
  return min_value + std::clamp(probability, 0.0, 1.0) *
                         (max_value - min_value);
}

double laplaceQuantile(double probability, double location, double scale) {
  const double p = std::clamp(probability, kEpsilon, 1.0 - kEpsilon);
  if (p < 0.5) {
    return location + scale * std::log(2.0 * p);
  }
  return location - scale * std::log(2.0 * (1.0 - p));
}

std::vector<double> expectedCounts(
    const NoiseHistogram &histogram,
    const std::function<double(double)> &cdf) {
  std::vector<double> expected;
  expected.reserve(histogram.bins.size());
  for (const auto &bin : histogram.bins) {
    const double upper_probability = std::clamp(cdf(bin.upper_bound), 0.0, 1.0);
    const double lower_probability = std::clamp(cdf(bin.lower_bound), 0.0, 1.0);
    const double probability =
        std::max(0.0, upper_probability - lower_probability);
    expected.push_back(probability *
                       static_cast<double>(histogram.sample_count));
  }
  return expected;
}

void scoreCandidate(NoiseDistributionCandidate &candidate,
                    const NoiseHistogram &histogram) {
  double sse = 0.0;
  double chi_square = 0.0;
  for (std::size_t i = 0; i < histogram.bins.size(); ++i) {
    const double observed = static_cast<double>(histogram.bins[i].count);
    const double expected = candidate.expected_counts[i];
    const double diff = observed - expected;
    sse += diff * diff;
    chi_square += diff * diff / std::max(expected, 1e-9);
  }
  candidate.histogram_sse = sse;
  candidate.chi_square = chi_square;
}

std::optional<NoiseDistributionCandidate>
fitGaussian(const std::vector<double> &residuals,
            const NoiseHistogram &histogram) {
  const double location = meanOf(residuals);
  const double sigma = stddevOf(residuals, location);
  if (sigma <= kEpsilon) {
    return std::nullopt;
  }

  NoiseDistributionCandidate candidate;
  candidate.kind = NoiseDistributionKind::Gaussian;
  candidate.name = "Gaussian";
  candidate.parameters = {{"mu", location}, {"sigma", sigma}};
  candidate.expected_counts = expectedCounts(
      histogram, [location, sigma](double x) { return gaussianCdf(x, location, sigma); });
  scoreCandidate(candidate, histogram);
  return candidate;
}

std::optional<NoiseDistributionCandidate>
fitUniform(const NoiseHistogram &histogram) {
  const double min_value = histogram.min_value;
  const double max_value = histogram.max_value;
  if (max_value - min_value <= kEpsilon) {
    return std::nullopt;
  }

  NoiseDistributionCandidate candidate;
  candidate.kind = NoiseDistributionKind::Uniform;
  candidate.name = "Uniform";
  candidate.parameters = {{"min", min_value}, {"max", max_value}};
  candidate.expected_counts =
      expectedCounts(histogram, [min_value, max_value](double x) {
        return uniformCdf(x, min_value, max_value);
      });
  scoreCandidate(candidate, histogram);
  return candidate;
}

std::optional<NoiseDistributionCandidate>
fitLaplace(const std::vector<double> &residuals,
           const std::vector<double> &sorted,
           const NoiseHistogram &histogram) {
  const double location = medianOfSorted(sorted);
  double absolute_deviation_sum = 0.0;
  for (const double residual : residuals) {
    absolute_deviation_sum += std::abs(residual - location);
  }

  const double scale =
      absolute_deviation_sum / static_cast<double>(residuals.size());
  if (scale <= kEpsilon) {
    return std::nullopt;
  }

  NoiseDistributionCandidate candidate;
  candidate.kind = NoiseDistributionKind::Laplace;
  candidate.name = "Laplace";
  candidate.parameters = {{"location", location}, {"scale", scale}};
  candidate.expected_counts = expectedCounts(
      histogram, [location, scale](double x) { return laplaceCdf(x, location, scale); });
  scoreCandidate(candidate, histogram);
  return candidate;
}

void appendIfValid(std::vector<NoiseDistributionCandidate> &candidates,
                   std::optional<NoiseDistributionCandidate> candidate) {
  if (candidate.has_value() && std::isfinite(candidate->histogram_sse) &&
      std::isfinite(candidate->chi_square)) {
    candidates.push_back(*candidate);
  }
}

NoiseQqPlot buildQqPlot(const std::vector<double> &sorted_residuals,
                        const NoiseDistributionCandidate &candidate) {
  NoiseQqPlot plot;
  plot.kind = candidate.kind;
  plot.distribution_name = candidate.name;
  plot.points.reserve(sorted_residuals.size());

  for (std::size_t i = 0; i < sorted_residuals.size(); ++i) {
    const double probability =
        (static_cast<double>(i) + 0.5) /
        static_cast<double>(sorted_residuals.size());

    double theoretical = 0.0;
    switch (candidate.kind) {
    case NoiseDistributionKind::Gaussian:
      theoretical = gaussianQuantile(
          probability, candidate.parameters[0].value,
          candidate.parameters[1].value);
      break;
    case NoiseDistributionKind::Uniform:
      theoretical = uniformQuantile(
          probability, candidate.parameters[0].value,
          candidate.parameters[1].value);
      break;
    case NoiseDistributionKind::Laplace:
      theoretical = laplaceQuantile(
          probability, candidate.parameters[0].value,
          candidate.parameters[1].value);
      break;
    }

    if (std::isfinite(theoretical) && std::isfinite(sorted_residuals[i])) {
      plot.points.push_back({theoretical, sorted_residuals[i]});
    }
  }

  return plot;
}

} // namespace

std::optional<NoiseDistributionResult>
NoiseDistributionAnalyzer::analyze(const std::vector<double> &values) const {
  return analyze(values, 0);
}

std::optional<NoiseDistributionResult>
NoiseDistributionAnalyzer::analyze(
    const std::vector<double> &values,
    std::size_t histogram_bin_count) const {
  if (values.size() < 2) {
    return std::nullopt;
  }

  const double signal_mean = meanOf(values);
  std::vector<double> residuals;
  residuals.reserve(values.size());
  for (const double value : values) {
    residuals.push_back(value - signal_mean);
  }

  std::vector<double> sorted = residuals;
  std::sort(sorted.begin(), sorted.end());
  if (sorted.front() == sorted.back()) {
    return std::nullopt;
  }

  const std::size_t bin_count =
      histogram_bin_count == 0 ? chooseBinCount(sorted)
                               : normalizeRequestedBinCount(
                                     histogram_bin_count);
  if (bin_count == 0) {
    return std::nullopt;
  }

  NoiseDistributionResult result;
  result.signal_mean = signal_mean;
  result.residual_mean = meanOf(residuals);
  result.residual_stddev = stddevOf(residuals, result.residual_mean);
  result.residual_rms = rmsOf(residuals);
  result.residual_min = sorted.front();
  result.residual_max = sorted.back();
  result.histogram = buildHistogram(sorted, bin_count);

  appendIfValid(result.candidates, fitGaussian(residuals, result.histogram));
  appendIfValid(result.candidates, fitUniform(result.histogram));
  appendIfValid(result.candidates,
                fitLaplace(residuals, sorted, result.histogram));

  if (result.candidates.empty()) {
    return std::nullopt;
  }

  result.best_sse_index = 0;
  result.best_chi_square_index = 0;
  for (std::size_t i = 1; i < result.candidates.size(); ++i) {
    if (result.candidates[i].histogram_sse <
        result.candidates[result.best_sse_index].histogram_sse) {
      result.best_sse_index = i;
    }
    if (result.candidates[i].chi_square <
        result.candidates[result.best_chi_square_index].chi_square) {
      result.best_chi_square_index = i;
    }
  }
  result.qq_plot =
      buildQqPlot(sorted, result.candidates[result.best_sse_index]);

  return result;
}

} // namespace robot_data_tool
