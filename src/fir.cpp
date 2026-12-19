#include "rtdsp/fir.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace rtdsp {
namespace {

const double kPi = std::acos(-1.0);

double sinc(double x) { return std::abs(x) < 1e-12 ? 1.0 : std::sin(kPi * x) / (kPi * x); }

void checkDesign(std::size_t numTaps, double fs, double fc) {
    if (numTaps < 3 || numTaps % 2 == 0) throw std::invalid_argument("FIR: numTaps must be odd and >= 3");
    if (fc <= 0.0 || fc >= fs / 2.0) throw std::invalid_argument("FIR: cutoff must be in (0, fs/2)");
}

// Ideal lowpass impulse response, centred, before windowing.
std::vector<double> idealLowpass(std::size_t numTaps, double fs, double fc) {
    std::vector<double> h(numTaps);
    const double m = static_cast<double>(numTaps - 1) / 2.0;
    const double fn = fc / fs;  // cutoff as a fraction of the sample rate
    for (std::size_t i = 0; i < numTaps; ++i) h[i] = 2.0 * fn * sinc(2.0 * fn * (static_cast<double>(i) - m));
    return h;
}

std::vector<float> finish(std::vector<double> h, WindowType w) {
    auto win = makeWindow(w, h.size());
    std::vector<float> taps(h.size());
    for (std::size_t i = 0; i < h.size(); ++i) taps[i] = static_cast<float>(h[i] * win[i]);
    return taps;
}

} // namespace

std::vector<double> makeWindow(WindowType type, std::size_t n) {
    std::vector<double> w(n, 1.0);
    if (n < 2) return w;
    const double d = static_cast<double>(n - 1);
    for (std::size_t i = 0; i < n; ++i) {
        const double x = 2.0 * kPi * static_cast<double>(i) / d;
        switch (type) {
        case WindowType::Rectangular: w[i] = 1.0; break;
        case WindowType::Hann: w[i] = 0.5 - 0.5 * std::cos(x); break;
        case WindowType::Hamming: w[i] = 0.54 - 0.46 * std::cos(x); break;
        case WindowType::Blackman: w[i] = 0.42 - 0.5 * std::cos(x) + 0.08 * std::cos(2.0 * x); break;
        }
    }
    return w;
}

std::vector<float> designFirLowpass(std::size_t numTaps, double fs, double fc, WindowType w) {
    checkDesign(numTaps, fs, fc);
    auto h = idealLowpass(numTaps, fs, fc);
    // Normalise so the DC gain is exactly 1 after windowing.
    auto win = makeWindow(w, numTaps);
    double sum = 0.0;
    for (std::size_t i = 0; i < numTaps; ++i) sum += h[i] * win[i];
    for (auto& v : h) v /= sum;
    return finish(h, w);
}

std::vector<float> designFirHighpass(std::size_t numTaps, double fs, double fc, WindowType w) {
    // Spectral inversion: highpass = delayed impulse minus lowpass.
    auto lp = designFirLowpass(numTaps, fs, fc, w);
    std::vector<float> hp(numTaps);
    for (std::size_t i = 0; i < numTaps; ++i) hp[i] = -lp[i];
    hp[(numTaps - 1) / 2] += 1.0f;
    return hp;
}

std::vector<float> designFirBandpass(std::size_t numTaps, double fs, double f1, double f2, WindowType w) {
    if (f1 >= f2) throw std::invalid_argument("FIR bandpass: need f1 < f2");
    checkDesign(numTaps, fs, f1);
    checkDesign(numTaps, fs, f2);
    // A bandpass is the difference of two ideal lowpass filters.
    auto hi = idealLowpass(numTaps, fs, f2);
    auto lo = idealLowpass(numTaps, fs, f1);
    for (std::size_t i = 0; i < numTaps; ++i) hi[i] -= lo[i];
    return finish(hi, w);
}

std::complex<double> firResponse(const std::vector<float>& taps, double f, double fs) {
    const double w = 2.0 * kPi * f / fs;
    std::complex<double> h = 0.0;
    for (std::size_t n = 0; n < taps.size(); ++n) h += static_cast<double>(taps[n]) * std::polar(1.0, -w * static_cast<double>(n));
    return h;
}

FirFilter::FirFilter(std::vector<float> taps) : taps_(std::move(taps)) {
    if (taps_.empty()) throw std::invalid_argument("FIR filter needs at least one tap");
    std::reverse(taps_.begin(), taps_.end());
    history_.assign(2 * taps_.size(), 0.0f);
}

float FirFilter::processSample(float x) {
    const std::size_t n = taps_.size();
    history_[pos_] = x;
    history_[pos_ + n] = x;
    pos_ = (pos_ + 1) % n;
    // history_[pos_ .. pos_+n) now holds the last n inputs, oldest first,
    // which lines up with the reversed taps.
    const float* h = history_.data() + pos_;
    float acc = 0.0f;
    for (std::size_t k = 0; k < n; ++k) acc += taps_[k] * h[k];
    return acc;
}

void FirFilter::process(const float* in, float* out, std::size_t n) {
    for (std::size_t i = 0; i < n; ++i) out[i] = processSample(in[i]);
}

void FirFilter::reset() {
    std::fill(history_.begin(), history_.end(), 0.0f);
    pos_ = 0;
}

} // namespace rtdsp
