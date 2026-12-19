#pragma once

#include <cstddef>

namespace rtdsp {

// Common interface for anything that processes a mono audio stream block by block.
// This mirrors how an audio callback works: the driver hands over a small block of
// samples, the processor must return the same number of samples, and it has to keep
// whatever state it needs between calls. Block size can change from call to call.
class BlockProcessor {
public:
    virtual ~BlockProcessor() = default;

    // Clears all internal state, as if the stream started again.
    virtual void reset() = 0;

    // Processes n samples. in and out may point to the same buffer.
    virtual void process(const float* in, float* out, std::size_t n) = 0;

    // Algorithmic delay in samples between input and output.
    virtual std::size_t latency() const { return 0; }
};

} // namespace rtdsp
