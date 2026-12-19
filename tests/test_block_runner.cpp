#include <algorithm>
#include <memory>
#include "rtdsp/biquad.hpp"
#include "rtdsp/block_runner.hpp"
#include "rtdsp/noise_reduction.hpp"
#include "rtdsp/signals.hpp"
#include "test_framework.hpp"

using namespace rtdsp;

// A real-time processor must give the same output whatever block size the driver uses.
template <typename Make>
static void checkBlockSizeIndependence(Make make, double tol) {
    auto x = mixAtSnr(speechLike(16000.0, 16000), whiteNoise(16000, 0.1f, 3), 5.0);
    auto p1 = make();
    auto ref = runInBlocks(*p1, x, 1, 16000.0);
    for (std::size_t bs : {7u, 64u, 128u, 333u, 1024u}) {
        auto p = make();
        auto y = runInBlocks(*p, x, bs, 16000.0);
        double maxErr = 0.0;
        for (std::size_t i = 0; i < x.size(); ++i) maxErr = std::max(maxErr, double(std::abs(y[i] - ref[i])));
        CHECK(maxErr <= tol);
    }
}

TEST(biquad_block_size_independent) {
    checkBlockSizeIndependence(
        [] { return std::make_unique<Biquad>(designBiquad(BiquadType::Peaking, 16000.0, 1000.0, 2.0, 6.0)); }, 0.0);
}

TEST(noise_reducer_block_size_independent) {
    checkBlockSizeIndependence([] { return std::make_unique<NoiseReducer>(); }, 0.0);
}

TEST(timing_stats_are_filled) {
    Biquad bq(designBiquad(BiquadType::Lowpass, 48000.0, 1000.0, 0.7));
    std::vector<float> x(48000, 0.1f);
    TimingStats s;
    runInBlocks(bq, x, 256, 48000.0, &s);
    CHECK(s.blocks == (48000 + 255) / 256);
    CHECK_NEAR(s.deadlineUs, 1e6 * 256 / 48000.0, 1e-9);
    CHECK(s.meanUs > 0.0);
    CHECK(s.maxUs >= s.meanUs);
}

TEST_MAIN()
