#include "rtdsp/block_runner.hpp"

#include <algorithm>
#include <chrono>
#include <stdexcept>

namespace rtdsp {

TimingStats timeBlocks(std::size_t totalSamples, std::size_t blockSize, double sampleRate,
                       const std::function<void(std::size_t, std::size_t)>& processBlock) {
    if (blockSize == 0) throw std::invalid_argument("block size must be > 0");
    using clock = std::chrono::steady_clock;

    TimingStats s;
    s.blockSize = blockSize;
    s.deadlineUs = 1e6 * static_cast<double>(blockSize) / sampleRate;

    double total = 0.0;
    for (std::size_t start = 0; start < totalSamples; start += blockSize) {
        const std::size_t n = std::min(blockSize, totalSamples - start);
        const auto t0 = clock::now();
        processBlock(start, n);
        const double us = std::chrono::duration<double, std::micro>(clock::now() - t0).count();
        total += us;
        s.maxUs = std::max(s.maxUs, us);
        if (us > s.deadlineUs) ++s.overruns;
        ++s.blocks;
    }
    s.meanUs = s.blocks ? total / static_cast<double>(s.blocks) : 0.0;
    return s;
}

std::vector<float> runInBlocks(BlockProcessor& proc, const std::vector<float>& input, std::size_t blockSize,
                               double sampleRate, TimingStats* stats) {
    std::vector<float> out(input.size());
    TimingStats s = timeBlocks(input.size(), blockSize, sampleRate, [&](std::size_t start, std::size_t n) {
        proc.process(input.data() + start, out.data() + start, n);
    });
    if (stats) *stats = s;
    return out;
}

} // namespace rtdsp
