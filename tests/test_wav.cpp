#include <algorithm>
#include <cstdio>
#include <fstream>
#include <string>

#include "rtdsp/signals.hpp"
#include "rtdsp/wav.hpp"
#include "test_framework.hpp"

TEST(roundtrip_16bit_mono) {
    const std::string path = "test_roundtrip.wav";
    auto x = rtdsp::sine(440.0, 16000.0, 1600, 0.8f);
    rtdsp::writeMonoWav(path, x, 16000);
    auto buf = rtdsp::readWav(path);
    CHECK(buf.sampleRate == 16000);
    CHECK(buf.channels == 1);
    CHECK(buf.samples.size() == x.size());
    double maxErr = 0.0;
    for (std::size_t i = 0; i < x.size(); ++i) maxErr = std::max(maxErr, double(std::abs(x[i] - buf.samples[i])));
    CHECK(maxErr < 1.0 / 16000.0);  // within 16-bit quantisation
    std::remove(path.c_str());
}

TEST(stereo_mixdown) {
    const std::string path = "test_stereo.wav";
    rtdsp::AudioBuffer b;
    b.sampleRate = 48000;
    b.channels = 2;
    b.samples = {0.5f, -0.5f, 0.25f, 0.25f};
    rtdsp::writeWav(path, b);
    auto mono = rtdsp::toMono(rtdsp::readWav(path));
    CHECK(mono.size() == 2);
    CHECK_NEAR(mono[0], 0.0, 1e-4);
    CHECK_NEAR(mono[1], 0.25, 1e-4);
    std::remove(path.c_str());
}

TEST(clips_out_of_range) {
    const std::string path = "test_clip.wav";
    rtdsp::writeMonoWav(path, {2.0f, -3.0f}, 8000);
    auto buf = rtdsp::readWav(path);
    CHECK(buf.samples[0] > 0.99f);
    CHECK(buf.samples[1] < -0.99f);
    std::remove(path.c_str());
}

TEST(rejects_non_wav) {
    const std::string path = "test_not_wav.wav";
    { std::ofstream f(path); f << "this is not a wav file"; }
    bool threw = false;
    try {
        rtdsp::readWav(path);
    } catch (const std::runtime_error&) {
        threw = true;
    }
    CHECK(threw);
    std::remove(path.c_str());
}

TEST_MAIN()
