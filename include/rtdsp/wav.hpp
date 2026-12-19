#pragma once

#include <string>
#include <vector>

namespace rtdsp {

struct AudioBuffer {
    int sampleRate = 0;
    int channels = 0;
    // Interleaved samples scaled to [-1, 1].
    std::vector<float> samples;

    std::size_t frames() const { return channels > 0 ? samples.size() / channels : 0; }
};

// Reads 16-bit, 24-bit or 32-bit PCM and 32-bit float WAV files.
// Throws std::runtime_error if the file can't be read or the format isn't supported.
AudioBuffer readWav(const std::string& path);

// Writes 16-bit PCM. Samples outside [-1, 1] are clipped.
void writeWav(const std::string& path, const AudioBuffer& buffer);

// Convenience helpers for the mono processing used in this project.
std::vector<float> toMono(const AudioBuffer& buffer);
void writeMonoWav(const std::string& path, const std::vector<float>& samples, int sampleRate);

} // namespace rtdsp
