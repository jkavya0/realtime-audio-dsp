#pragma once

#include <complex>
#include <vector>

#include "rtdsp/fft.hpp"
#include "rtdsp/processor.hpp"

namespace rtdsp {

// Streaming short-time Fourier transform with weighted overlap-add (WOLA).
//
// Incoming samples are collected until one hop is available. Then the last frameSize
// samples are windowed, transformed, handed to processSpectrum(), transformed back,
// windowed again and overlap-added into the output. With a square-root Hann window on
// both sides and 50% overlap the two windows multiply to a Hann window, and shifted Hann
// windows sum to exactly one. So if processSpectrum() does nothing, the output is the
// input delayed by frameSize samples.
//
// The input can arrive in blocks of any size; the hop-size framing is handled internally.
class StftProcessor : public BlockProcessor {
public:
    explicit StftProcessor(std::size_t frameSize);
    ~StftProcessor() override = default;

    void process(const float* in, float* out, std::size_t n) override;
    void reset() override;
    std::size_t latency() const override { return frameSize_; }

    std::size_t frameSize() const { return frameSize_; }
    std::size_t hopSize() const { return hop_; }
    std::size_t numBins() const { return frameSize_ / 2 + 1; }

protected:
    // Called once per hop with bins 0 .. frameSize/2 (DC to Nyquist).
    // Derived classes modify the spectrum in place. The default leaves it unchanged.
    virtual void processSpectrum(std::complex<float>* bins, std::size_t numBins);
    virtual void onReset() {}

private:
    void processFrame();

    std::size_t frameSize_;
    std::size_t hop_;
    FFT fft_;
    std::vector<float> window_;
    std::vector<float> frame_;      // last frameSize input samples
    std::vector<float> inFifo_;     // samples collected for the next hop
    std::vector<float> outFifo_;    // finished output samples for the current hop
    std::vector<float> accum_;      // overlap-add accumulator
    std::vector<std::complex<float>> spectrum_;
    std::size_t fill_ = 0;
};

} // namespace rtdsp
