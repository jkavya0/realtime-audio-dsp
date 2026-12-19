#include "rtdsp/stft.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace rtdsp {

StftProcessor::StftProcessor(std::size_t frameSize)
    : frameSize_(frameSize), hop_(frameSize / 2), fft_(frameSize), window_(frameSize),
      frame_(frameSize, 0.0f), inFifo_(frameSize / 2, 0.0f), outFifo_(frameSize / 2, 0.0f),
      accum_(frameSize, 0.0f), spectrum_(frameSize) {
    if (frameSize < 4) throw std::invalid_argument("STFT frame size too small");

    // Periodic Hann (divide by N, not N-1). Only the periodic version sums to a constant
    // when shifted by N/2, which is what makes the reconstruction exact.
    const double pi = std::acos(-1.0);
    for (std::size_t i = 0; i < frameSize_; ++i) {
        double hann = 0.5 - 0.5 * std::cos(2.0 * pi * static_cast<double>(i) / static_cast<double>(frameSize_));
        window_[i] = static_cast<float>(std::sqrt(hann));
    }
}

void StftProcessor::reset() {
    std::fill(frame_.begin(), frame_.end(), 0.0f);
    std::fill(inFifo_.begin(), inFifo_.end(), 0.0f);
    std::fill(outFifo_.begin(), outFifo_.end(), 0.0f);
    std::fill(accum_.begin(), accum_.end(), 0.0f);
    fill_ = 0;
    onReset();
}

void StftProcessor::process(const float* in, float* out, std::size_t n) {
    for (std::size_t i = 0; i < n; ++i) {
        // Read before write, so in and out can be the same buffer.
        const float x = in[i];
        out[i] = outFifo_[fill_];
        inFifo_[fill_] = x;
        if (++fill_ == hop_) {
            processFrame();
            fill_ = 0;
        }
    }
}

void StftProcessor::processFrame() {
    // Slide the analysis frame by one hop and append the new samples.
    std::copy(frame_.begin() + static_cast<std::ptrdiff_t>(hop_), frame_.end(), frame_.begin());
    std::copy(inFifo_.begin(), inFifo_.end(), frame_.begin() + static_cast<std::ptrdiff_t>(frameSize_ - hop_));

    for (std::size_t i = 0; i < frameSize_; ++i) spectrum_[i] = {frame_[i] * window_[i], 0.0f};
    fft_.forward(spectrum_.data());

    const std::size_t bins = numBins();
    processSpectrum(spectrum_.data(), bins);

    // A real signal has a conjugate-symmetric spectrum. Rebuilding the upper half from the
    // lower half keeps the inverse FFT real even if processSpectrum() only touched 0..N/2.
    spectrum_[0].imag(0.0f);
    spectrum_[bins - 1].imag(0.0f);
    for (std::size_t k = 1; k < bins - 1; ++k) spectrum_[frameSize_ - k] = std::conj(spectrum_[k]);

    fft_.inverse(spectrum_.data());

    for (std::size_t i = 0; i < frameSize_; ++i) accum_[i] += spectrum_[i].real() * window_[i];

    // The first hop of the accumulator has now received both of its overlapping frames.
    std::copy(accum_.begin(), accum_.begin() + static_cast<std::ptrdiff_t>(hop_), outFifo_.begin());
    std::copy(accum_.begin() + static_cast<std::ptrdiff_t>(hop_), accum_.end(), accum_.begin());
    std::fill(accum_.begin() + static_cast<std::ptrdiff_t>(frameSize_ - hop_), accum_.end(), 0.0f);
}

void StftProcessor::processSpectrum(std::complex<float>*, std::size_t) {}

} // namespace rtdsp
