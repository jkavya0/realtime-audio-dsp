#include "rtdsp/biquad.hpp"

#include <cmath>
#include <stdexcept>

namespace rtdsp {

std::complex<double> BiquadCoeffs::response(double f, double fs) const {
    const double w = 2.0 * std::acos(-1.0) * f / fs;
    const std::complex<double> z1 = std::polar(1.0, -w);  // z^-1 on the unit circle
    const std::complex<double> z2 = z1 * z1;
    return (b0 + b1 * z1 + b2 * z2) / (1.0 + a1 * z1 + a2 * z2);
}

BiquadCoeffs designBiquad(BiquadType type, double fs, double f0, double q, double gainDb) {
    if (fs <= 0.0 || f0 <= 0.0 || f0 >= fs / 2.0 || q <= 0.0)
        throw std::invalid_argument("biquad: need 0 < f0 < fs/2 and q > 0");

    const double pi = std::acos(-1.0);
    const double w0 = 2.0 * pi * f0 / fs;
    const double cw = std::cos(w0);
    const double sw = std::sin(w0);
    const double alpha = sw / (2.0 * q);
    const double A = std::pow(10.0, gainDb / 40.0);  // amplitude for peaking/shelf

    double b0 = 1, b1 = 0, b2 = 0, a0 = 1, a1 = 0, a2 = 0;
    switch (type) {
    case BiquadType::Lowpass:
        b0 = (1 - cw) / 2; b1 = 1 - cw; b2 = (1 - cw) / 2;
        a0 = 1 + alpha; a1 = -2 * cw; a2 = 1 - alpha;
        break;
    case BiquadType::Highpass:
        b0 = (1 + cw) / 2; b1 = -(1 + cw); b2 = (1 + cw) / 2;
        a0 = 1 + alpha; a1 = -2 * cw; a2 = 1 - alpha;
        break;
    case BiquadType::Bandpass:  // constant 0 dB peak gain
        b0 = alpha; b1 = 0; b2 = -alpha;
        a0 = 1 + alpha; a1 = -2 * cw; a2 = 1 - alpha;
        break;
    case BiquadType::Notch:
        b0 = 1; b1 = -2 * cw; b2 = 1;
        a0 = 1 + alpha; a1 = -2 * cw; a2 = 1 - alpha;
        break;
    case BiquadType::Peaking:
        b0 = 1 + alpha * A; b1 = -2 * cw; b2 = 1 - alpha * A;
        a0 = 1 + alpha / A; a1 = -2 * cw; a2 = 1 - alpha / A;
        break;
    case BiquadType::LowShelf: {
        const double sa = 2 * std::sqrt(A) * alpha;
        b0 = A * ((A + 1) - (A - 1) * cw + sa);
        b1 = 2 * A * ((A - 1) - (A + 1) * cw);
        b2 = A * ((A + 1) - (A - 1) * cw - sa);
        a0 = (A + 1) + (A - 1) * cw + sa;
        a1 = -2 * ((A - 1) + (A + 1) * cw);
        a2 = (A + 1) + (A - 1) * cw - sa;
        break;
    }
    case BiquadType::HighShelf: {
        const double sa = 2 * std::sqrt(A) * alpha;
        b0 = A * ((A + 1) + (A - 1) * cw + sa);
        b1 = -2 * A * ((A - 1) + (A + 1) * cw);
        b2 = A * ((A + 1) + (A - 1) * cw - sa);
        a0 = (A + 1) - (A - 1) * cw + sa;
        a1 = 2 * ((A - 1) - (A + 1) * cw);
        a2 = (A + 1) - (A - 1) * cw - sa;
        break;
    }
    }

    BiquadCoeffs c;
    c.b0 = b0 / a0; c.b1 = b1 / a0; c.b2 = b2 / a0;
    c.a1 = a1 / a0; c.a2 = a2 / a0;
    return c;
}

void Biquad::process(const float* in, float* out, std::size_t n) {
    for (std::size_t i = 0; i < n; ++i) out[i] = processSample(in[i]);
}

std::complex<double> BiquadCascade::response(double f, double fs) const {
    std::complex<double> h = 1.0;
    for (const auto& s : stages_) h *= s.coeffs().response(f, fs);
    return h;
}

void BiquadCascade::process(const float* in, float* out, std::size_t n) {
    if (stages_.empty()) {
        if (in != out) for (std::size_t i = 0; i < n; ++i) out[i] = in[i];
        return;
    }
    stages_[0].process(in, out, n);
    for (std::size_t s = 1; s < stages_.size(); ++s) stages_[s].process(out, out, n);
}

void BiquadCascade::reset() {
    for (auto& s : stages_) s.reset();
}

BiquadCascade designButterworth(bool highpass, int order, double fs, double fc) {
    if (order < 2 || order % 2 != 0) throw std::invalid_argument("Butterworth order must be even and >= 2");

    // The Butterworth poles are spread evenly on a half circle. Pairing them up gives
    // second-order sections whose Q values follow from the pole angles.
    BiquadCascade cascade;
    const double pi = std::acos(-1.0);
    for (int k = 0; k < order / 2; ++k) {
        double theta = pi * (2.0 * k + 1.0) / (2.0 * order);
        double q = 1.0 / (2.0 * std::sin(theta));
        cascade.add(designBiquad(highpass ? BiquadType::Highpass : BiquadType::Lowpass, fs, fc, q));
    }
    return cascade;
}

} // namespace rtdsp
