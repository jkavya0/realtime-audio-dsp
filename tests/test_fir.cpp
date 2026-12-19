#include <algorithm>
#include <cmath>

#include "rtdsp/fir.hpp"
#include "rtdsp/signals.hpp"
#include "test_framework.hpp"

using namespace rtdsp;

static double magDb(std::complex<double> h) { return 20.0 * std::log10(std::abs(h) + 1e-15); }

constexpr double fs = 16000.0;

TEST(lowpass_unity_dc_and_linear_phase) {
    auto h = designFirLowpass(101, fs, 2000.0, WindowType::Hamming);
    CHECK_NEAR(std::abs(firResponse(h, 0.0, fs)), 1.0, 1e-5);
    // Symmetric taps <=> linear phase.
    for (std::size_t i = 0; i < h.size() / 2; ++i) CHECK_NEAR(h[i], h[h.size() - 1 - i], 1e-7);
}

TEST(window_sets_stopband_attenuation) {
    // Known rule-of-thumb stopband levels: Hamming ~ -53 dB, Blackman ~ -74 dB.
    auto ham = designFirLowpass(129, fs, 2000.0, WindowType::Hamming);
    auto blk = designFirLowpass(129, fs, 2000.0, WindowType::Blackman);
    double worstHam = -200.0, worstBlk = -200.0;
    for (double f = 3000.0; f < fs / 2.0; f += 10.0) {
        worstHam = std::max(worstHam, magDb(firResponse(ham, f, fs)));
        worstBlk = std::max(worstBlk, magDb(firResponse(blk, f, fs)));
    }
    CHECK(worstHam < -50.0);
    CHECK(worstBlk < -70.0);
}

TEST(highpass_and_bandpass) {
    auto hp = designFirHighpass(101, fs, 1000.0, WindowType::Blackman);
    CHECK(magDb(firResponse(hp, 100.0, fs)) < -60.0);
    CHECK_NEAR(magDb(firResponse(hp, 5000.0, fs)), 0.0, 0.05);

    auto bp = designFirBandpass(201, fs, 1000.0, 2000.0, WindowType::Blackman);
    CHECK_NEAR(magDb(firResponse(bp, 1500.0, fs)), 0.0, 0.05);
    CHECK(magDb(firResponse(bp, 300.0, fs)) < -60.0);
    CHECK(magDb(firResponse(bp, 4000.0, fs)) < -60.0);
}

TEST(streaming_equals_direct_convolution) {
    auto h = designFirLowpass(31, fs, 3000.0, WindowType::Hann);
    auto x = whiteNoise(2000, 0.3f, 11);
    auto ref = convolve(x, h);
    FirFilter fir(h);
    std::vector<float> y(x.size());
    // Odd block sizes on purpose, to exercise the circular buffer wrap.
    std::size_t pos = 0, block = 1;
    while (pos < x.size()) {
        std::size_t n = std::min(block, x.size() - pos);
        fir.process(x.data() + pos, y.data() + pos, n);
        pos += n;
        block = block * 3 % 97 + 1;
    }
    double maxErr = 0.0;
    for (std::size_t i = 0; i < x.size(); ++i) maxErr = std::max(maxErr, double(std::abs(y[i] - ref[i])));
    CHECK(maxErr < 1e-5);
    CHECK(fir.latency() == 15);
}

TEST(reset_clears_history) {
    FirFilter fir({0.5f, 0.5f, 0.5f});
    fir.processSample(1.0f);
    fir.reset();
    CHECK_NEAR(fir.processSample(0.0f), 0.0, 0.0);
}

TEST_MAIN()
