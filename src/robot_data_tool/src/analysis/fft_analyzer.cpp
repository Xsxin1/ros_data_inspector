#include "robot_data_tool/analysis/fft_analyzer.hpp"

#include <algorithm>
#include <cmath>
#include <complex>
#include <vector>

#include <fftw3.h>

namespace robot_data_tool {

SpectrumResult FftAnalyzer::compute(const std::vector<double> &values,
                                    double sample_rate_hz) const {
  SpectrumResult out;
  if (values.size() < 2 || sample_rate_hz <= 0.0) {
    return out;
  }

  const int n = static_cast<int>(values.size());
  const int bins = n / 2 + 1;

  std::vector<double> in(values.begin(), values.end());
  std::vector<fftw_complex> freq(static_cast<std::size_t>(bins));

  fftw_plan plan =
      fftw_plan_dft_r2c_1d(n, in.data(), freq.data(), FFTW_ESTIMATE);
  if (!plan) {
    return out;
  }

  fftw_execute(plan);
  fftw_destroy_plan(plan);

  out.frequencies.reserve(static_cast<std::size_t>(bins));
  out.magnitudes.reserve(static_cast<std::size_t>(bins));

  double max_mag = -1.0;
  int max_idx = 0;
  for (int k = 0; k < bins; ++k) {
    const double re = freq[static_cast<std::size_t>(k)][0];
    const double im = freq[static_cast<std::size_t>(k)][1];
    const double mag = std::sqrt(re * re + im * im);
    const double hz =
        sample_rate_hz * static_cast<double>(k) / static_cast<double>(n);
    out.frequencies.push_back(hz);
    out.magnitudes.push_back(mag);

    if (k > 0 && mag > max_mag) {
      max_mag = mag;
      max_idx = k;
    }
  }
  out.dominant_frequency = out.frequencies[static_cast<std::size_t>(max_idx)];
  return out;
}

} // namespace robot_data_tool
