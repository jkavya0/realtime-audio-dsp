#include "rtdsp/noise_reduction.hpp"

#include <algorithm>
#include <cmath>

namespace rtdsp {

namespace {
constexpr float kTiny = 1e-12f;
}

NoiseReducer::NoiseReducer(const NoiseReductionConfig& cfg)
    : StftProcessor(cfg.frameSize), cfg_(cfg),
      minGain_(std::pow(10.0f, cfg.minGainDb / 20.0f)) {
    const float hopSeconds = static_cast<float>(hopSize()) / cfg_.sampleRate;
    initFrames_ = std::max<std::size_t>(1, static_cast<std::size_t>(cfg_.initSeconds / hopSeconds));
    onReset();
}

void NoiseReducer::onReset() {
    const std::size_t bins = numBins();
    smoothPower_.assign(bins, 0.0f);
    noise_.assign(bins, 0.0f);
    prevCleanPower_.assign(bins, 0.0f);
    gain_.assign(bins, 1.0f);
    frameCount_ = 0;
}

void NoiseReducer::processSpectrum(std::complex<float>* X, std::size_t numBins) {
    ++frameCount_;
    const bool initialising = frameCount_ <= initFrames_;

    for (std::size_t k = 0; k < numBins; ++k) {
        const float power = std::norm(X[k]);

        // Smoothing the periodogram over a few frames makes the speech/noise decision less jumpy.
        smoothPower_[k] = cfg_.powerSmoothing * smoothPower_[k] + (1.0f - cfg_.powerSmoothing) * power;

        if (initialising) {
            // Running mean over the noise-only lead-in gives a good starting point.
            noise_[k] += (power - noise_[k]) / static_cast<float>(frameCount_);
        } else if (smoothPower_[k] < cfg_.speechThreshold * noise_[k]) {
            // The bin looks like noise: track it with recursive averaging, up or down.
            noise_[k] = cfg_.noiseAlpha * noise_[k] + (1.0f - cfg_.noiseAlpha) * smoothPower_[k];
        } else {
            // Speech is probably present in this bin. Don't learn from it, but let the
            // estimate creep up very slowly, so a real rise in noise level is eventually
            // picked up even if it stays above the threshold.
            noise_[k] *= cfg_.noiseCreep;
        }

        const float noise = std::max(noise_[k], kTiny);
        const float postSnr = power / noise;
        const float priorSnr = cfg_.ddAlpha * prevCleanPower_[k] / noise +
                               (1.0f - cfg_.ddAlpha) * std::max(postSnr - 1.0f, 0.0f);

        float g = priorSnr / (1.0f + priorSnr);
        g = std::max(g, minGain_);

        gain_[k] = g;
        prevCleanPower_[k] = g * g * power;
        X[k] *= g;
    }
}

} // namespace rtdsp
