#pragma once

#include <complex>
#include <vector>

#include "rtdsp/processor.hpp"

namespace rtdsp {

// Normalised second-order section coefficients (a0 already divided out).
struct BiquadCoeffs {
    double b0 = 1.0, b1 = 0.0, b2 = 0.0;
    double a1 = 0.0, a2 = 0.0;

    // Frequency response at frequency f (Hz) for sample rate fs.
    std::complex<double> response(double f, double fs) const;
};

enum class BiquadType { Lowpass, Highpass, Bandpass, Notch, Peaking, LowShelf, HighShelf };

// Designs the classic "Audio EQ Cookbook" (R. Bristow-Johnson) filters by bilinear
// transform of analog prototypes. gainDb is only used by Peaking and the shelves.
BiquadCoeffs designBiquad(BiquadType type, double fs, double f0, double q, double gainDb = 0.0);

// One second-order IIR section in transposed direct form II.
// This form needs only two state variables and behaves well in floating point,
// which is why it's the usual choice for audio EQs.
class Biquad : public BlockProcessor {
public:
    Biquad() = default;
    explicit Biquad(const BiquadCoeffs& c) { setCoeffs(c); }

    // Coefficients can be swapped while running (e.g. an EQ knob) without resetting state.
    void setCoeffs(const BiquadCoeffs& c) { c_ = c; }
    const BiquadCoeffs& coeffs() const { return c_; }

    float processSample(float x) {
        double y = c_.b0 * x + s1_;
        s1_ = c_.b1 * x - c_.a1 * y + s2_;
        s2_ = c_.b2 * x - c_.a2 * y;
        return static_cast<float>(y);
    }

    void process(const float* in, float* out, std::size_t n) override;
    void reset() override { s1_ = s2_ = 0.0; }

private:
    BiquadCoeffs c_;
    double s1_ = 0.0, s2_ = 0.0;
};

// Several biquads in series, e.g. a multi-band EQ or a higher-order Butterworth filter.
class BiquadCascade : public BlockProcessor {
public:
    void add(const BiquadCoeffs& c) { stages_.emplace_back(c); }
    std::size_t stages() const { return stages_.size(); }
    std::complex<double> response(double f, double fs) const;

    void process(const float* in, float* out, std::size_t n) override;
    void reset() override;

private:
    std::vector<Biquad> stages_;
};

// Butterworth lowpass/highpass of even order built from biquads.
// Each section gets the Q of one pole pair of the Butterworth prototype.
BiquadCascade designButterworth(bool highpass, int order, double fs, double fc);

} // namespace rtdsp
