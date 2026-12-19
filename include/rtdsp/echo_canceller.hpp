#pragma once

#include <cstddef>
#include <vector>

namespace rtdsp {

struct EchoCancellerConfig {
    std::size_t filterLength = 1024;   // taps; must cover the echo path (64 ms at 16 kHz)
    float stepSize = 0.5f;             // NLMS mu, between 0 and 2; larger adapts faster but is noisier
    float regularisation = 1e-4f;      // keeps the update stable when the far-end is silent
    float doubleTalkThreshold = 0.5f;  // Geigel detector: mic louder than this * far-end peak => near-end talking
    std::size_t doubleTalkHold = 240;  // keep adaptation frozen this many samples (15 ms) after double-talk ends
    float energyThreshold = 8.0f;      // error detector: error this many times above expected (9 dB) => double-talk
    float micToEchoThreshold = 1.0f;   // ...and the mic must also be louder than the echo estimate
    float sampleRate = 16000.0f;
};

// Acoustic echo canceller with an NLMS adaptive filter.
//
// The loudspeaker plays the far-end signal x, the room turns it into echo, and the
// microphone picks up echo + near-end speech. The adaptive filter learns the room's
// impulse response from x and subtracts its echo estimate from the mic signal. NLMS
// normalises the step by the far-end energy in the filter window, so convergence speed
// doesn't depend on how loud the far-end is.
//
// When the near-end person talks at the same time (double-talk), the error signal contains
// their speech, and adapting on it would make the filter drift. Two detectors freeze
// adaptation in that case, while the current filter keeps cancelling:
//  - Geigel: the mic is much louder than the recent far-end peak. Fast, but it only catches
//    near-end speech that is louder than the echo.
//  - Error energy: once the filter has converged, the error should be the mic power divided
//    by the achieved ERLE. If it's much larger than that, and the mic is also louder than the
//    filter's echo estimate, something other than echo is in the mic. The second condition
//    matters: when the far-end excites frequencies the filter hasn't learned yet, the error
//    also jumps, but then the mic isn't louder than the echo estimate, and we want to keep
//    adapting in that case.
class EchoCanceller {
public:
    explicit EchoCanceller(const EchoCancellerConfig& cfg = {});

    // far: loudspeaker signal, mic: microphone signal, out: echo-cancelled signal.
    void process(const float* far, const float* mic, float* out, std::size_t n);
    void reset();

    const std::vector<float>& filter() const { return weights_; }
    bool doubleTalkActive() const { return holdCounter_ > 0; }
    float erleEstimateDb() const;
    std::size_t adaptedSamples() const { return adaptedSamples_; }

private:
    float processSample(float far, float mic);

    EchoCancellerConfig cfg_;
    std::vector<float> weights_;
    std::vector<float> history_;   // far-end delay line stored twice, like in FirFilter
    std::size_t pos_ = 0;
    double energy_ = 0.0;          // running sum of squares of the far-end window

    // Geigel detector needs the peak of |far| over the filter window.
    // A monotonic deque would be faster, but blockwise max over a small ring is simple and
    // cheap enough here: we keep the max of each 64-sample chunk.
    std::vector<float> chunkMax_;
    std::size_t chunkPos_ = 0;
    std::size_t inChunk_ = 0;
    float currentChunkMax_ = 0.0f;

    // Short-term powers (about 20 ms) and a slow running estimate of the achieved ERLE.
    float smoothing_ = 0.0f;
    float micPower_ = 0.0f;
    float errPower_ = 0.0f;
    float echoPower_ = 0.0f;
    float erleEstimate_ = 1.0f;
    float erleTrack_ = 0.0f;
    float erleDecay_ = 1.0f;

    std::size_t holdCounter_ = 0;
    std::size_t adaptedSamples_ = 0;
};

} // namespace rtdsp
