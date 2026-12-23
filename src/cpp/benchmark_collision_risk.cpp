#include "closest_approach.hpp"

#include <chrono>
#include <iomanip>
#include <iostream>
#include <limits>
#include <vector>

namespace {

struct Sample {
    collision::Vec3 position;
    collision::Vec3 velocity;
    double radius_m;
    double horizon_s;
};

struct Result {
    collision::ClosestApproach approach;
    bool risk;
};

void compute(const std::vector<Sample>& samples, std::vector<Result>& results) {
    for (std::size_t i = 0; i < samples.size(); ++i) {
        const auto& sample = samples[i];
        const auto approach = collision::closest_approach(
            sample.position, sample.velocity, sample.horizon_s);
        results[i] = {approach, approach.distance_m <= sample.radius_m};
    }
}

} // namespace

int main() {
    std::size_t count = 0;
    unsigned int repetitions = 0;
    if (!(std::cin >> count >> repetitions) || count == 0 || repetitions == 0) {
        std::cerr << "Expected positive sample and repetition counts.\n";
        return 2;
    }

    std::vector<Sample> samples(count);
    for (auto& [p, v, radius, horizon] : samples) {
        if (!(std::cin >> p[0] >> p[1] >> p[2] >> v[0] >> v[1] >> v[2] >> radius >> horizon)) {
            std::cerr << "Expected eight values per sample.\n";
            return 2;
        }
    }

    std::vector<Result> results(count);
    compute(samples, results);
    std::cout << std::setprecision(std::numeric_limits<double>::max_digits10);
    for (unsigned int run = 0; run < repetitions; ++run) {
        const auto start = std::chrono::steady_clock::now();
        compute(samples, results);
        const auto elapsed = std::chrono::steady_clock::now() - start;
        const auto risks = std::count_if(results.begin(), results.end(),
                                         [](const Result& result) { return result.risk; });
        std::cout << std::chrono::duration<double, std::nano>(elapsed).count() / count
                  << ' ' << risks << '\n';
    }
    for (const auto& [approach, risk] : results) {
        std::cout << approach.time_s << ' ' << approach.distance_m << ' ' << risk << '\n';
    }
}
