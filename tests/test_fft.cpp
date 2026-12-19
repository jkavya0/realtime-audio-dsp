#include <algorithm>
#include <complex>
#include <random>
#include <vector>

#include "rtdsp/fft.hpp"
#include "test_framework.hpp"

using cf = std::complex<float>;

// Direct O(N^2) DFT as a reference.
static std::vector<std::complex<double>> naiveDft(const std::vector<cf>& x) {
    const std::size_t n = x.size();
    const double pi = std::acos(-1.0);
    std::vector<std::complex<double>> X(n);
    for (std::size_t k = 0; k < n; ++k)
        for (std::size_t t = 0; t < n; ++t)
            X[k] += std::complex<double>(x[t]) * std::polar(1.0, -2.0 * pi * double(k * t) / double(n));
    return X;
}

static std::vector<cf> randomSignal(std::size_t n, unsigned seed) {
    std::mt19937 rng(seed);
    std::uniform_real_distribution<float> d(-1.0f, 1.0f);
    std::vector<cf> x(n);
    for (auto& v : x) v = {d(rng), d(rng)};
    return x;
}

TEST(matches_naive_dft) {
    for (std::size_t n : {2u, 8u, 64u, 256u}) {
        auto x = randomSignal(n, static_cast<unsigned>(n));
        auto ref = naiveDft(x);
        rtdsp::FFT fft(n);
        fft.forward(x.data());
        double maxErr = 0.0;
        for (std::size_t k = 0; k < n; ++k) maxErr = std::max(maxErr, std::abs(std::complex<double>(x[k]) - ref[k]));
        CHECK(maxErr < 1e-4 * double(n));
    }
}

TEST(inverse_restores_input) {
    const std::size_t n = 1024;
    auto x = randomSignal(n, 7);
    auto y = x;
    rtdsp::FFT fft(n);
    fft.forward(y.data());
    fft.inverse(y.data());
    double maxErr = 0.0;
    for (std::size_t i = 0; i < n; ++i) maxErr = std::max(maxErr, double(std::abs(x[i] - y[i])));
    CHECK(maxErr < 1e-5);
}

TEST(sine_lands_in_one_bin) {
    const std::size_t n = 256;
    const double pi = std::acos(-1.0);
    std::vector<cf> x(n);
    for (std::size_t i = 0; i < n; ++i) x[i] = {static_cast<float>(std::cos(2.0 * pi * 10.0 * double(i) / double(n))), 0.0f};
    rtdsp::FFT fft(n);
    fft.forward(x.data());
    CHECK_NEAR(std::abs(x[10]), n / 2.0, 1e-2);
    CHECK_NEAR(std::abs(x[n - 10]), n / 2.0, 1e-2);
    CHECK(std::abs(x[11]) < 1e-2);
}

TEST(rejects_non_power_of_two) {
    bool threw = false;
    try {
        rtdsp::FFT f(100);
    } catch (const std::invalid_argument&) {
        threw = true;
    }
    CHECK(threw);
}

TEST_MAIN()
