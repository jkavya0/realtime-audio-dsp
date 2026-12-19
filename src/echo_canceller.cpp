#include "rtdsp/echo_canceller.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace rtdsp {

namespace {
constexpr std::size_t kChunk = 64;
}

EchoCanceller::EchoCanceller(const EchoCancellerConfig& cfg) : cfg_(cfg) {
    if (cfg_.filterLength == 0) throw std::invalid_argument("echo canceller: filterLength must be > 0");
    if (cfg_.stepSize <= 0.0f || cfg_.stepSize >= 2.0f)
        throw std::invalid_argument("echo canceller: NLMS step size must be in (0, 2)");
    reset();
}

void EchoCanceller::reset() {
    weights_.assign(cfg_.filterLength, 0.0f);
    history_.assign(2 * cfg_.filterLength, 0.0f);
    pos_ = 0;
    energy_ = 0.0;
    chunkMax_.assign(cfg_.filterLength / kChunk + 1, 0.0f);
    chunkPos_ = 0;
    inChunk_ = 0;
    currentChunkMax_ = 0.0f;
    holdCounter_ = 0;
    adaptedSamples_ = 0;

    smoothing_ = 1.0f / (0.02f * cfg_.sampleRate);    // 20 ms power smoothing
    erleTrack_ = 1.0f / (0.5f * cfg_.sampleRate);     // ERLE estimate settles in about half a second
    // During long double-talk the ERLE estimate slowly decays (about 3 dB per second), so a
    // changed echo path, which also makes the error jump, can't lock adaptation off forever.
    erleDecay_ = std::pow(0.5f, 1.0f / cfg_.sampleRate);
    micPower_ = errPower_ = echoPower_ = 0.0f;
    erleEstimate_ = 1.0f;
}

float EchoCanceller::erleEstimateDb() const { return 10.0f * std::log10(erleEstimate_); }

void EchoCanceller::process(const float* far, const float* mic, float* out, std::size_t n) {
    for (std::size_t i = 0; i < n; ++i) out[i] = processSample(far[i], mic[i]);
}

float EchoCanceller::processSample(float far, float mic) {
    const std::size_t L = cfg_.filterLength;

    // Update the window energy incrementally: add the new sample, drop the one that falls out.
    const float leaving = history_[pos_];
    energy_ += static_cast<double>(far) * far - static_cast<double>(leaving) * leaving;
    if (energy_ < 0.0) energy_ = 0.0;  // guard against rounding drift

    history_[pos_] = far;
    history_[pos_ + L] = far;
    pos_ = (pos_ + 1) % L;
    const float* x = history_.data() + pos_;  // oldest .. newest

    // weights_[k] multiplies x delayed by k samples, so pair it with x[L-1-k].
    float echoEstimate = 0.0f;
    for (std::size_t k = 0; k < L; ++k) echoEstimate += weights_[k] * x[L - 1 - k];
    const float error = mic - echoEstimate;

    // Geigel double-talk detector. The echo can't be louder than the loudest recent
    // far-end sample times the echo path gain. If the mic is clearly louder than that,
    // someone in the room must be talking.
    currentChunkMax_ = std::max(currentChunkMax_, std::abs(far));
    if (++inChunk_ == kChunk) {
        chunkMax_[chunkPos_] = currentChunkMax_;
        chunkPos_ = (chunkPos_ + 1) % chunkMax_.size();
        currentChunkMax_ = 0.0f;
        inChunk_ = 0;
    }
    float farPeak = currentChunkMax_;
    for (float m : chunkMax_) farPeak = std::max(farPeak, m);

    micPower_ += smoothing_ * (mic * mic - micPower_);
    errPower_ += smoothing_ * (error * error - errPower_);
    echoPower_ += smoothing_ * (echoEstimate * echoEstimate - echoPower_);

    const bool geigel = farPeak > 0.0f && std::abs(mic) > cfg_.doubleTalkThreshold * farPeak;
    const bool energy = errPower_ * erleEstimate_ > cfg_.energyThreshold * micPower_ &&
                        micPower_ > cfg_.micToEchoThreshold * echoPower_ && micPower_ > 1e-10f;

    if (geigel || energy) {
        holdCounter_ = cfg_.doubleTalkHold;
        erleEstimate_ = std::max(1.0f, erleEstimate_ * erleDecay_);
    } else if (holdCounter_ > 0) {
        --holdCounter_;
    }

    // Only adapt when there is far-end signal to learn from and no double-talk.
    if (holdCounter_ == 0 && farPeak > 1e-4f) {
        const float step = cfg_.stepSize * error / (static_cast<float>(energy_) + cfg_.regularisation);
        for (std::size_t k = 0; k < L; ++k) weights_[k] += step * x[L - 1 - k];
        ++adaptedSamples_;

        // Learn how much echo the filter removes, only from far-end-only periods.
        const float ratio = std::clamp(micPower_ / std::max(errPower_, 1e-12f), 1.0f, 1e5f);
        erleEstimate_ += erleTrack_ * (ratio - erleEstimate_);
    }
    return error;
}

} // namespace rtdsp
