#include "rtdsp/signals.hpp"

#include <algorithm>
#include <cmath>
#include <random>
#include <stdexcept>

#include "rtdsp/biquad.hpp"
#include "rtdsp/metrics.hpp"

namespace rtdsp {

namespace {
const double kPi = std::acos(-1.0);
}

std::vector<float> sine(double freq, double fs, std::size_t n, float amplitude) {
    std::vector<float> x(n);
    for (std::size_t i = 0; i < n; ++i)
        x[i] = amplitude * static_cast<float>(std::sin(2.0 * kPi * freq * static_cast<double>(i) / fs));
    return x;
}

std::vector<float> logSweep(double f0, double f1, double fs, std::size_t n, float amplitude) {
    std::vector<float> x(n);
    const double T = static_cast<double>(n) / fs;
    const double k = std::log(f1 / f0);
    for (std::size_t i = 0; i < n; ++i) {
        // Phase is the integral of the instantaneous frequency f0 * exp(k * t / T).
        double t = static_cast<double>(i) / fs;
        double phase = 2.0 * kPi * f0 * T / k * (std::exp(k * t / T) - 1.0);
        x[i] = amplitude * static_cast<float>(std::sin(phase));
    }
    return x;
}

std::vector<float> whiteNoise(std::size_t n, float rmsValue, std::uint32_t seed) {
    std::mt19937 rng(seed);
    std::normal_distribution<float> dist(0.0f, rmsValue);
    std::vector<float> x(n);
    for (auto& v : x) v = dist(rng);
    return x;
}

std::vector<float> pinkNoise(std::size_t n, float rmsValue, std::uint32_t seed) {
    auto w = whiteNoise(n, 1.0f, seed);
    std::vector<float> x(n);
    double b0 = 0, b1 = 0, b2 = 0, b3 = 0, b4 = 0, b5 = 0, b6 = 0;
    for (std::size_t i = 0; i < n; ++i) {
        double white = w[i];
        // A bank of one-pole lowpass filters at spread-out cutoffs; their sum approximates
        // a -3 dB/octave slope across the audio band.
        b0 = 0.99886 * b0 + white * 0.0555179;
        b1 = 0.99332 * b1 + white * 0.0750759;
        b2 = 0.96900 * b2 + white * 0.1538520;
        b3 = 0.86650 * b3 + white * 0.3104856;
        b4 = 0.55000 * b4 + white * 0.5329522;
        b5 = -0.7616 * b5 - white * 0.0168980;
        x[i] = static_cast<float>(b0 + b1 + b2 + b3 + b4 + b5 + b6 + white * 0.5362);
        b6 = white * 0.115926;
    }
    const float r = rms(x);
    if (r > 0.0f)
        for (auto& v : x) v *= rmsValue / r;
    return x;
}

std::vector<float> speechLike(double fs, std::size_t n, std::uint32_t seed, double basePitch) {
    std::mt19937 rng(seed);
    std::uniform_real_distribution<double> uni(0.0, 1.0);

    // Glottal-like source: sum of harmonics with falling amplitude, plus a little breath noise.
    std::vector<float> src(n);
    std::normal_distribution<float> breath(0.0f, 0.02f);
    double phase = 0.0;
    for (std::size_t i = 0; i < n; ++i) {
        double t = static_cast<double>(i) / fs;
        double pitch = basePitch * (1.0 + 0.15 * std::sin(2.0 * kPi * 0.7 * t) + 0.05 * std::sin(2.0 * kPi * 2.3 * t));
        phase += 2.0 * kPi * pitch / fs;
        double s = 0.0;
        for (int h = 1; h * pitch < fs / 2.0 && h <= 40; ++h) s += std::sin(h * phase) / h;
        src[i] = static_cast<float>(s) + breath(rng);
    }

    // Three formant resonances roughly like an open vowel.
    BiquadCascade formants;
    formants.add(designBiquad(BiquadType::Peaking, fs, 700.0, 4.0, 12.0));
    formants.add(designBiquad(BiquadType::Peaking, fs, 1200.0, 5.0, 9.0));
    formants.add(designBiquad(BiquadType::Peaking, fs, 2600.0, 6.0, 6.0));
    formants.add(designBiquad(BiquadType::Lowpass, fs, std::min(3800.0, fs * 0.45), 0.707));
    std::vector<float> voiced(n);
    formants.process(src.data(), voiced.data(), n);

    // Syllables of 120-300 ms with short gaps, and longer pauses between "words".
    std::vector<float> env(n, 0.0f);
    std::size_t pos = static_cast<std::size_t>(0.05 * fs);
    while (pos < n) {
        const auto syl = static_cast<std::size_t>((0.12 + 0.18 * uni(rng)) * fs);
        const double level = 0.5 + 0.5 * uni(rng);  // some syllables are louder than others
        for (std::size_t i = 0; i < syl && pos + i < n; ++i) {
            double u = static_cast<double>(i) / static_cast<double>(syl);
            env[pos + i] = static_cast<float>(level * std::sin(kPi * u));
        }
        pos += syl;
        pos += static_cast<std::size_t>((uni(rng) < 0.3 ? 0.25 + 0.3 * uni(rng) : 0.03 + 0.05 * uni(rng)) * fs);
    }

    std::vector<float> out(n);
    for (std::size_t i = 0; i < n; ++i) out[i] = voiced[i] * env[i];
    const float peak = *std::max_element(out.begin(), out.end(), [](float a, float b) { return std::abs(a) < std::abs(b); });
    const float scale = std::abs(peak) > 0.0f ? 0.5f / std::abs(peak) : 1.0f;
    for (auto& v : out) v *= scale;
    return out;
}

std::vector<float> roomImpulseResponse(double fs, std::size_t length, std::size_t delaySamples,
                                       double rt60Seconds, float directGain, std::uint32_t seed) {
    if (delaySamples >= length) throw std::invalid_argument("RIR delay must be shorter than its length");
    std::mt19937 rng(seed);
    std::normal_distribution<double> dist(0.0, 1.0);
    std::vector<float> h(length, 0.0f);
    h[delaySamples] = directGain;
    // Amplitude falls by 60 dB (factor 1000) over rt60 seconds.
    const double decayPerSample = std::log(1000.0) / (rt60Seconds * fs);
    for (std::size_t i = delaySamples + 1; i < length; ++i) {
        double t = static_cast<double>(i - delaySamples);
        h[i] = static_cast<float>(0.1 * directGain * dist(rng) * std::exp(-decayPerSample * t));
    }
    return h;
}

std::vector<float> convolve(const std::vector<float>& x, const std::vector<float>& h) {
    std::vector<float> y(x.size(), 0.0f);
    for (std::size_t n = 0; n < x.size(); ++n) {
        double acc = 0.0;
        const std::size_t kmax = std::min(h.size(), n + 1);
        for (std::size_t k = 0; k < kmax; ++k) acc += static_cast<double>(h[k]) * x[n - k];
        y[n] = static_cast<float>(acc);
    }
    return y;
}

std::vector<float> mixAtSnr(const std::vector<float>& signal, const std::vector<float>& noise, double snrDb) {
    if (noise.size() < signal.size()) throw std::invalid_argument("noise shorter than signal");
    const double ps = static_cast<double>(rms(signal)) * rms(signal);
    std::vector<float> n(noise.begin(), noise.begin() + static_cast<std::ptrdiff_t>(signal.size()));
    const double pn = static_cast<double>(rms(n)) * rms(n);
    const double g = pn > 0.0 ? std::sqrt(ps / (pn * std::pow(10.0, snrDb / 10.0))) : 0.0;
    std::vector<float> y(signal.size());
    for (std::size_t i = 0; i < y.size(); ++i) y[i] = signal[i] + static_cast<float>(g) * n[i];
    return y;
}

} // namespace rtdsp
