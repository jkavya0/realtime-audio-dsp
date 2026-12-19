#include <algorithm>
#include <cmath>

#include "rtdsp/block_runner.hpp"
#include "rtdsp/metrics.hpp"
#include "rtdsp/noise_reduction.hpp"
#include "rtdsp/signals.hpp"
#include "test_framework.hpp"

using namespace rtdsp;

constexpr double fs = 16000.0;

static std::vector<float> withLeadIn(const std::vector<float>& s, std::size_t lead) {
    std::vector<float> out(lead, 0.0f);
    out.insert(out.end(), s.begin(), s.end());
    return out;
}

TEST(improves_snr_white_noise) {
    auto clean = withLeadIn(speechLike(fs, 5 * 16000), 8000);
    auto noisy = mixAtSnr(clean, whiteNoise(clean.size(), 0.1f, 21), 5.0);
    NoiseReducer nr;
    auto out = runInBlocks(nr, noisy, 128, fs);
    const double before = segmentalSnrDb(clean, noisy, 320);
    const double after = segmentalSnrDb(clean, out, 320, nr.latency());
    std::printf("  white noise: segSNR %.1f dB -> %.1f dB\n", before, after);
    CHECK(after > before + 4.0);
    CHECK(snrDb(clean, out, nr.latency()) > snrDb(clean, noisy) + 6.0);
}

TEST(improves_snr_pink_noise) {
    auto clean = withLeadIn(speechLike(fs, 5 * 16000, 8), 8000);
    auto noisy = mixAtSnr(clean, pinkNoise(clean.size(), 0.1f, 22), 5.0);
    NoiseReducer nr;
    auto out = runInBlocks(nr, noisy, 128, fs);
    const double before = segmentalSnrDb(clean, noisy, 320);
    const double after = segmentalSnrDb(clean, out, 320, nr.latency());
    std::printf("  pink noise: segSNR %.1f dB -> %.1f dB\n", before, after);
    CHECK(after > before + 3.0);
}

TEST(follows_noise_level_step) {
    // Background noise gets 6 dB louder halfway through. The estimate must catch up,
    // otherwise the second half would be left with much more residual noise.
    const std::size_t n = 10 * 16000;
    auto clean = withLeadIn(speechLike(fs, n - 8000), 8000);
    auto noise = whiteNoise(n, 0.03f, 5);
    for (std::size_t i = n / 2; i < n; ++i) noise[i] *= 2.0f;
    std::vector<float> noisy(n);
    for (std::size_t i = 0; i < n; ++i) noisy[i] = clean[i] + noise[i];
    NoiseReducer nr;
    auto out = runInBlocks(nr, noisy, 128, fs);
    // Compare the last two seconds: by then the tracker should have settled on the new level.
    const std::size_t from = n - 2 * 16000, d = nr.latency();
    std::vector<float> ref(clean.begin() + from, clean.end() - d);
    std::vector<float> in(noisy.begin() + from, noisy.end() - d);
    std::vector<float> est(out.begin() + from + d, out.end());
    const double before = snrDb(ref, in), after = snrDb(ref, est);
    std::printf("  after 6 dB noise step: SNR %.1f dB -> %.1f dB\n", before, after);
    CHECK(after > before + 6.0);
}

TEST(attenuates_noise_only_input) {
    auto noise = whiteNoise(3 * 16000, 0.05f, 23);
    NoiseReducer nr;
    auto out = runInBlocks(nr, noise, 256, fs);
    std::vector<float> tail(out.begin() + 16000, out.end());
    std::vector<float> ref(noise.begin() + 16000, noise.end());
    const double reductionDb = 20.0 * std::log10(rms(ref) / rms(tail));
    std::printf("  noise-only attenuation: %.1f dB\n", reductionDb);
    CHECK(reductionDb > 10.0);
    CHECK(reductionDb < 16.0);  // limited by the gain floor (-15 dB)
}

TEST(gain_stays_in_range) {
    auto x = mixAtSnr(speechLike(fs, 16000), whiteNoise(16000, 0.1f, 24), 0.0);
    NoiseReducer nr;
    runInBlocks(nr, x, 128, fs);
    for (float g : nr.lastGain()) {
        CHECK(g >= 0.17f);
        CHECK(g <= 1.0f);
    }
}

TEST(silence_stays_silent) {
    std::vector<float> zeros(8000, 0.0f);
    NoiseReducer nr;
    auto out = runInBlocks(nr, zeros, 64, fs);
    for (float v : out) CHECK(std::isfinite(v) && v == 0.0f);
}

TEST_MAIN()
