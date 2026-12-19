#pragma once

#include <cstddef>
#include <functional>
#include <vector>

#include "rtdsp/processor.hpp"

namespace rtdsp {

// Timing of a block-by-block run, compared against the real-time deadline.
// In a live system, each block must be finished before the next one arrives,
// i.e. within blockSize / sampleRate seconds.
struct TimingStats {
    std::size_t blockSize = 0;
    std::size_t blocks = 0;
    double deadlineUs = 0.0;   // time available per block
    double meanUs = 0.0;       // average processing time per block
    double maxUs = 0.0;        // worst block, which is what actually causes dropouts
    std::size_t overruns = 0;  // blocks that took longer than the deadline

    // Fraction of the available time used on average (0.1 = 10% CPU of one core).
    double realTimeFactor() const { return deadlineUs > 0.0 ? meanUs / deadlineUs : 0.0; }
};

// Feeds input through the processor in blocks of blockSize, the way an audio callback would,
// and times every block.
std::vector<float> runInBlocks(BlockProcessor& proc, const std::vector<float>& input, std::size_t blockSize,
                               double sampleRate, TimingStats* stats = nullptr);

// Same idea for processors with a custom signature (e.g. the echo canceller's two inputs).
// The callback gets the start index and length of each block.
TimingStats timeBlocks(std::size_t totalSamples, std::size_t blockSize, double sampleRate,
                       const std::function<void(std::size_t start, std::size_t n)>& processBlock);

} // namespace rtdsp
