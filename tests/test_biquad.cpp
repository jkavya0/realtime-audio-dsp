#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "rtdsp/biquad.hpp"
#include "rtdsp/metrics.hpp"
#include "rtdsp/signals.hpp"
#include "test_framework.hpp"

using namespace rtdsp;

static double magDb(std::complex<double> h) { return 20.0 * std::log10(std::abs(h)); }

constexpr double fs = 48000.0;

TEST(lowpass_response) {
    auto c = designBiquad(BiquadType::Lowpass, fs, 1000.0, 1.0 / std::sqrt(2.0));
    CHECK_NEAR(magDb(c.response(1.0, fs)), 0.0, 0.01);       // passes DC
    CHECK_NEAR(magDb(c.response(1000.0, fs)), -3.01, 0.05);  // -3 dB at cutoff for Q = 0.707
    CHECK(magDb(c.response(10000.0, fs)) < -38.0);           // ~ -12 dB/octave above cutoff
}

TEST(highpass_response) {
    auto c = designBiquad(BiquadType::Highpass, fs, 500.0, 0.707);
    CHECK(magDb(c.response(20.0, fs)) < -50.0);
    CHECK_NEAR(magDb(c.response(20000.0, fs)), 0.0, 0.1);
}

TEST(notch_removes_its_frequency) {
    auto c = designBiquad(BiquadType::Notch, fs, 50.0, 10.0);
    CHECK(magDb(c.response(50.0, fs)) < -80.0);
    CHECK_NEAR(magDb(c.response(1000.0, fs)), 0.0, 0.05);
}

TEST(peaking_gain_at_centre) {
    for (double g : {-12.0, 6.0, 9.5}) {
        auto c = designBiquad(BiquadType::Peaking, fs, 2000.0, 1.0, g);
        CHECK_NEAR(magDb(c.response(2000.0, fs)), g, 0.01);
        CHECK_NEAR(magDb(c.response(20.0, fs)), 0.0, 0.1);
    }
}

TEST(shelves_reach_their_gain) {
    auto lo = designBiquad(BiquadType::LowShelf, fs, 200.0, 0.707, 6.0);
    CHECK_NEAR(magDb(lo.response(10.0, fs)), 6.0, 0.1);
    CHECK_NEAR(magDb(lo.response(15000.0, fs)), 0.0, 0.1);
    auto hi = designBiquad(BiquadType::HighShelf, fs, 5000.0, 0.707, -6.0);
    CHECK_NEAR(magDb(hi.response(23000.0, fs)), -6.0, 0.1);
    CHECK_NEAR(magDb(hi.response(50.0, fs)), 0.0, 0.1);
}

TEST(time_domain_matches_response) {
    // Steady-state amplitude of a filtered sine should match |H(f)|.
    auto c = designBiquad(BiquadType::Lowpass, fs, 1000.0, 0.707);
    Biquad bq(c);
    auto x = sine(2000.0, fs, 48000, 1.0f);
    std::vector<float> y(x.size());
    bq.process(x.data(), y.data(), x.size());
    std::vector<float> tail(y.begin() + 24000, y.end());
    const double measured = rms(tail) * std::sqrt(2.0);
    CHECK_NEAR(measured, std::abs(c.response(2000.0, fs)), 1e-3);
}

TEST(butterworth_order4) {
    auto bw = designButterworth(false, 4, fs, 1000.0);
    CHECK(bw.stages() == 2);
    CHECK_NEAR(magDb(bw.response(1000.0, fs)), -3.01, 0.05);
    CHECK_NEAR(magDb(bw.response(100.0, fs)), 0.0, 0.01);  // maximally flat passband
    CHECK(magDb(bw.response(4000.0, fs)) < -46.0);         // ~24 dB/octave
}

TEST(rejects_bad_parameters) {
    bool threw = false;
    try {
        designBiquad(BiquadType::Lowpass, fs, 30000.0, 0.7);
    } catch (const std::invalid_argument&) {
        threw = true;
    }
    CHECK(threw);
}

TEST_MAIN()
