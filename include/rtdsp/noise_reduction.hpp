#pragma once

#include <vector>

#include "rtdsp/stft.hpp"

namespace rtdsp {

struct NoiseReductionConfig {
    std::size_t frameSize = 512;      // 32 ms at 16 kHz
    float minGainDb = -15.0f;         // how far a bin may be attenuated; lower = more reduction, more artefacts
    float ddAlpha = 0.98f;            // decision-directed smoothing of the a-priori SNR
    float powerSmoothing = 0.8f;      // smoothing of the noisy power before noise tracking
    float speechThreshold = 2.0f;     // smoothed power above this * noise counts as speech (3 dB)
    float noiseAlpha = 0.95f;         // averaging factor while the bin looks like noise (~0.3 s time constant)
    float noiseCreep = 1.003f;        // per-frame growth while speech is present (~0.8 dB per second)
    float initSeconds = 0.25f;        // assume the first part of the signal is noise only
    float sampleRate = 16000.0f;
};

// Single-channel noise reduction in the STFT domain.
//
// Per frequency bin it
//   1. tracks the noise power with speech-presence-gated recursive averaging: the estimate
//      is only updated in bins where the smoothed power is close to the current noise level,
//      so speech doesn't leak into it, but it still follows changes in the background noise,
//   2. estimates the a-priori SNR with the decision-directed approach (Ephraim & Malah),
//      which mixes the previous frame's clean-speech estimate with the current frame and
//      is the main thing that keeps "musical noise" down,
//   3. applies a Wiener gain with a lower limit, so noise is attenuated rather than removed
//      completely. Removing it fully tends to sound unnatural.
class NoiseReducer : public StftProcessor {
public:
    explicit NoiseReducer(const NoiseReductionConfig& cfg = {});

    const std::vector<float>& noiseEstimate() const { return noise_; }
    const std::vector<float>& lastGain() const { return gain_; }

protected:
    void processSpectrum(std::complex<float>* bins, std::size_t numBins) override;
    void onReset() override;

private:
    NoiseReductionConfig cfg_;
    float minGain_;
    std::size_t initFrames_;
    std::size_t frameCount_ = 0;

    std::vector<float> smoothPower_;
    std::vector<float> noise_;
    std::vector<float> prevCleanPower_;  // |G * X|^2 from the previous frame
    std::vector<float> gain_;
};

} // namespace rtdsp
