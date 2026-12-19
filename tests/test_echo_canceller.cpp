#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <numeric>

#include "rtdsp/echo_canceller.hpp"
#include "rtdsp/metrics.hpp"
#include "rtdsp/signals.hpp"
#include "test_framework.hpp"

using namespace rtdsp;

constexpr double fs = 16000.0;

static double meanFinite(const std::vector<double>& v, std::size_t from) {
    double s = 0.0;
    std::size_t n = 0;
    for (std::size_t i = from; i < v.size(); ++i)
        if (std::isfinite(v[i])) { s += v[i]; ++n; }
    return n ? s / double(n) : 0.0;
}

TEST(converges_on_white_noise) {
    auto far = whiteNoise(4 * 16000, 0.2f, 31);
    auto rir = roomImpulseResponse(fs, 512, 40, 0.05, 0.4f);
    auto echo = convolve(far, rir);
    EchoCanceller aec({1024, 0.5f, 1e-4f, 0.5f, 480});
    std::vector<float> out(far.size());
    aec.process(far.data(), echo.data(), out.data(), far.size());
    auto erle = erleCurve(echo, out, 1600);
    const double late = meanFinite(erle, erle.size() / 2);
    std::printf("  white noise far-end: ERLE %.1f dB after convergence\n", late);
    CHECK(late > 30.0);
}

TEST(converges_on_speech_like_signal) {
    auto far = speechLike(fs, 8 * 16000, 12);
    auto rir = roomImpulseResponse(fs, 800, 64, 0.08, 0.3f);
    auto echo = convolve(far, rir);
    EchoCanceller aec;
    std::vector<float> out(far.size());
    aec.process(far.data(), echo.data(), out.data(), far.size());
    auto erle = erleCurve(echo, out, 1600);
    const double late = meanFinite(erle, erle.size() / 2);
    std::printf("  speech-like far-end: ERLE %.1f dB after convergence\n", late);
    CHECK(late > 15.0);
}

TEST(double_talk_preserves_near_end) {
    const std::size_t n = 8 * 16000;
    auto far = speechLike(fs, n, 13);
    auto rir = roomImpulseResponse(fs, 800, 64, 0.08, 0.3f);
    auto echo = convolve(far, rir);
    // Near-end speaker only in the second half.
    auto nearRaw = speechLike(fs, n, 14, 210.0);
    std::vector<float> nearEnd(n, 0.0f);
    for (std::size_t i = n / 2; i < n; ++i) nearEnd[i] = nearRaw[i];
    std::vector<float> mic(n);
    for (std::size_t i = 0; i < n; ++i) mic[i] = echo[i] + nearEnd[i];

    EchoCanceller aec;
    std::vector<float> out(n);
    aec.process(far.data(), mic.data(), out.data(), n);

    // In the double-talk half, the output should be close to the near-end speech alone:
    // the echo is removed and the near-end isn't distorted by a drifting filter.
    std::vector<float> refHalf(nearEnd.begin() + n / 2, nearEnd.end());
    std::vector<float> outHalf(out.begin() + n / 2, out.end());
    std::vector<float> micHalf(mic.begin() + n / 2, mic.end());
    const double snrMic = snrDb(refHalf, micHalf);
    const double snrOut = snrDb(refHalf, outHalf);
    std::printf("  double-talk: near-end to echo ratio %.1f dB -> %.1f dB\n", snrMic, snrOut);
    CHECK(snrOut > snrMic + 6.0);
    CHECK(snrOut > 12.0);
}

TEST(silent_far_end_passes_mic_through) {
    std::vector<float> far(4000, 0.0f);
    auto mic = whiteNoise(4000, 0.1f, 40);
    EchoCanceller aec;
    std::vector<float> out(4000);
    aec.process(far.data(), mic.data(), out.data(), 4000);
    for (std::size_t i = 0; i < 4000; ++i) CHECK_NEAR(out[i], mic[i], 1e-7);
    CHECK(aec.adaptedSamples() == 0);
}

TEST(rejects_unstable_step_size) {
    bool threw = false;
    try {
        EchoCanceller aec({1024, 2.5f, 1e-4f, 0.5f, 480});
    } catch (const std::invalid_argument&) {
        threw = true;
    }
    CHECK(threw);
}

TEST_MAIN()
