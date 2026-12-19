#include <algorithm>
#include <cmath>

#include "rtdsp/block_runner.hpp"
#include "rtdsp/signals.hpp"
#include "rtdsp/stft.hpp"
#include "test_framework.hpp"

using namespace rtdsp;

// Without spectral processing, the STFT must reconstruct its input exactly,
// delayed by its latency.
TEST(perfect_reconstruction) {
    for (std::size_t frame : {64u, 256u, 512u}) {
        StftProcessor stft(frame);
        auto x = whiteNoise(10000, 0.3f, 5);
        auto y = runInBlocks(stft, x, 100, 16000.0);
        const std::size_t d = stft.latency();
        double maxErr = 0.0;
        for (std::size_t i = 0; i + d < x.size(); ++i) maxErr = std::max(maxErr, double(std::abs(y[i + d] - x[i])));
        CHECK(maxErr < 1e-5);
    }
}

// A processor that zeroes everything above a bin index acts as a crude lowpass.
class ZeroHighBins : public StftProcessor {
public:
    using StftProcessor::StftProcessor;

protected:
    void processSpectrum(std::complex<float>* bins, std::size_t numBins) override {
        for (std::size_t k = numBins / 4; k < numBins; ++k) bins[k] = 0.0f;
    }
};

TEST(spectral_modification_is_applied) {
    const double fs = 16000.0;
    ZeroHighBins proc(512);
    auto low = sine(500.0, fs, 16000, 0.5f);
    auto high = sine(6000.0, fs, 16000, 0.5f);
    auto yl = runInBlocks(proc, low, 128, fs);
    proc.reset();
    auto yh = runInBlocks(proc, high, 128, fs);
    double el = 0, eh = 0;
    for (std::size_t i = 4000; i < 16000; ++i) {
        el += double(yl[i]) * yl[i];
        eh += double(yh[i]) * yh[i];
    }
    CHECK(el > 0.9 * 0.125 * 12000);  // 500 Hz passes (power of a 0.5 sine is 0.125)
    CHECK(eh < 1e-6 * el);            // 6 kHz is removed
}

TEST(output_is_real_valued_and_in_place_works) {
    StftProcessor stft(256);
    auto x = whiteNoise(4096, 0.5f, 9);
    auto y = x;
    stft.process(y.data(), y.data(), y.size());  // in-place
    for (std::size_t i = 0; i + 256 < x.size(); ++i) CHECK_NEAR(y[i + 256], x[i], 1e-5);
}

TEST_MAIN()
