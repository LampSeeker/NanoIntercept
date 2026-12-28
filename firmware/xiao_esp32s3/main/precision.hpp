#pragma once

#include <cstddef>
#include <cstdio>
#include <span>

namespace precision {

template <typename Real>
struct Statistics {
    Real mean;
    Real variance;
};

template <typename Real>
Statistics<Real> statistics(std::span<const double> window, double offset) {
    Real sum = 0;
    for (auto value : window) {
        sum += static_cast<Real>(value - offset);
    }
    const Real count = static_cast<Real>(window.size());
    const Real mean = sum / count;
    Real squared_deviations = 0;
    for (auto value : window) {
        const Real deviation = static_cast<Real>(value - offset) - mean;
        squared_deviations += deviation * deviation;
    }
    return {mean, squared_deviations / count};
}

inline void run() {
    constexpr std::size_t window_size = 8;
    constexpr double offset = 10000.0;
    double samples[40];
    for (std::size_t i = 0; i < 40; ++i) {
        // Fractions at a large offset make input rounding visible in float.
        samples[i] = offset + static_cast<double>((i * 17) % 29) / 1000.0;
    }
    for (std::size_t i = 0; i + window_size <= 40; ++i) {
        const std::span<const double> window(samples + i, window_size);
        const auto single = statistics<float>(window, 0.0);
        const auto reference = statistics<double>(window, 0.0);
        const auto centered = statistics<float>(window, offset);
        std::printf("precision %zu %.17g %.17g %.17g %.17g %.17g %.17g\n",
                    i, static_cast<double>(single.mean), reference.mean,
                    static_cast<double>(single.variance), reference.variance,
                    offset + static_cast<double>(centered.mean),
                    static_cast<double>(centered.variance));
    }
}

}  // namespace precision
