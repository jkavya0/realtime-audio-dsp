#pragma once

#include <complex>
#include <vector>

#include "rtdsp/processor.hpp"

namespace rtdsp {

enum class WindowType { Rectangular, Hann, Hamming, Blackman };

// Symmetric window of length n (used for FIR design).
std::vector<double> makeWindow(WindowType type, std::size_t n);

// Windowed-sinc FIR design. The ideal filter has an infinitely long sinc impulse response;
// we cut it to numTaps samples and taper the ends with a window. A smoother window gives
// more stopband attenuation but a wider transition band. numTaps should be odd so the
// filter has an integer group delay of (numTaps - 1) / 2 samples (linear phase).
std::vector<float> designFirLowpass(std::size_t numTaps, double fs, double fc, WindowType w);
std::vector<float> designFirHighpass(std::size_t numTaps, double fs, double fc, WindowType w);
std::vector<float> designFirBandpass(std::size_t numTaps, double fs, double f1, double f2, WindowType w);

// Frequency response of an FIR filter at frequency f (Hz).
std::complex<double> firResponse(const std::vector<float>& taps, double f, double fs);

// Streaming FIR filter (direct-form convolution).
// The delay line is stored twice back to back, so the most recent numTaps samples are
// always one contiguous run of memory. That avoids a modulo in the inner loop.
class FirFilter : public BlockProcessor {
public:
    explicit FirFilter(std::vector<float> taps);

    float processSample(float x);
    void process(const float* in, float* out, std::size_t n) override;
    void reset() override;
    std::size_t latency() const override { return (taps_.size() - 1) / 2; }

    const std::vector<float>& taps() const { return taps_; }

private:
    std::vector<float> taps_;      // stored reversed for a forward dot product
    std::vector<float> history_;   // 2 * numTaps
    std::size_t pos_ = 0;
};

} // namespace rtdsp
