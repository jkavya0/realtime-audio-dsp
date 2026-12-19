#include "rtdsp/wav.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <stdexcept>

namespace rtdsp {
namespace {

// WAV files are little-endian. Reading byte by byte keeps this portable
// regardless of the machine's own byte order.
std::uint32_t readU32(const unsigned char* p) {
    return std::uint32_t(p[0]) | (std::uint32_t(p[1]) << 8) | (std::uint32_t(p[2]) << 16) |
           (std::uint32_t(p[3]) << 24);
}

std::uint16_t readU16(const unsigned char* p) {
    return static_cast<std::uint16_t>(p[0] | (p[1] << 8));
}

void putU32(std::ofstream& f, std::uint32_t v) {
    unsigned char b[4] = {static_cast<unsigned char>(v), static_cast<unsigned char>(v >> 8),
                          static_cast<unsigned char>(v >> 16), static_cast<unsigned char>(v >> 24)};
    f.write(reinterpret_cast<const char*>(b), 4);
}

void putU16(std::ofstream& f, std::uint16_t v) {
    unsigned char b[2] = {static_cast<unsigned char>(v), static_cast<unsigned char>(v >> 8)};
    f.write(reinterpret_cast<const char*>(b), 2);
}

constexpr std::uint16_t kFormatPcm = 1;
constexpr std::uint16_t kFormatFloat = 3;
constexpr std::uint16_t kFormatExtensible = 0xFFFE;

} // namespace

AudioBuffer readWav(const std::string& path) {
    std::ifstream f(path, std::ios::binary);
    if (!f) throw std::runtime_error("cannot open " + path);

    std::vector<unsigned char> data((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
    if (data.size() < 12 || std::memcmp(data.data(), "RIFF", 4) != 0 ||
        std::memcmp(data.data() + 8, "WAVE", 4) != 0) {
        throw std::runtime_error(path + " is not a RIFF/WAVE file");
    }

    std::uint16_t format = 0, channels = 0, bits = 0;
    std::uint32_t rate = 0;
    const unsigned char* pcm = nullptr;
    std::size_t pcmBytes = 0;

    // A WAV file is a list of chunks. We only need "fmt " and "data" and skip the rest
    // (LIST, fact, etc.). Chunks are padded to an even number of bytes.
    std::size_t pos = 12;
    while (pos + 8 <= data.size()) {
        const unsigned char* hdr = data.data() + pos;
        std::uint32_t size = readU32(hdr + 4);
        std::size_t body = pos + 8;
        std::size_t avail = std::min<std::size_t>(size, data.size() - body);

        if (std::memcmp(hdr, "fmt ", 4) == 0 && avail >= 16) {
            format = readU16(data.data() + body);
            channels = readU16(data.data() + body + 2);
            rate = readU32(data.data() + body + 4);
            bits = readU16(data.data() + body + 14);
            // In the extensible format the real format code sits at the start of the sub-format GUID.
            if (format == kFormatExtensible && avail >= 26) format = readU16(data.data() + body + 24);
        } else if (std::memcmp(hdr, "data", 4) == 0) {
            pcm = data.data() + body;
            pcmBytes = avail;
        }
        pos = body + size + (size & 1u);
    }

    if (!pcm || channels == 0 || rate == 0) throw std::runtime_error(path + ": missing fmt or data chunk");

    const bool isPcm = format == kFormatPcm && (bits == 16 || bits == 24 || bits == 32);
    const bool isFloat = format == kFormatFloat && bits == 32;
    if (!isPcm && !isFloat) throw std::runtime_error(path + ": unsupported sample format");

    const std::size_t bytesPerSample = bits / 8;
    const std::size_t count = (pcmBytes / (bytesPerSample * channels)) * channels;

    AudioBuffer out;
    out.sampleRate = static_cast<int>(rate);
    out.channels = channels;
    out.samples.resize(count);

    for (std::size_t i = 0; i < count; ++i) {
        const unsigned char* s = pcm + i * bytesPerSample;
        float v = 0.0f;
        if (isFloat) {
            std::uint32_t u = readU32(s);
            std::memcpy(&v, &u, 4);
        } else if (bits == 16) {
            v = static_cast<float>(static_cast<std::int16_t>(readU16(s))) / 32768.0f;
        } else if (bits == 24) {
            // Shift the 3 bytes into the top of a 32-bit int so the sign bit ends up in the right place.
            std::int32_t x = static_cast<std::int32_t>((std::uint32_t(s[0]) << 8) | (std::uint32_t(s[1]) << 16) |
                                                       (std::uint32_t(s[2]) << 24));
            v = static_cast<float>(x / 2147483648.0);
        } else {
            v = static_cast<float>(static_cast<std::int32_t>(readU32(s)) / 2147483648.0);
        }
        out.samples[i] = v;
    }
    return out;
}

void writeWav(const std::string& path, const AudioBuffer& buffer) {
    if (buffer.channels <= 0 || buffer.sampleRate <= 0) throw std::runtime_error("invalid audio buffer");

    std::ofstream f(path, std::ios::binary);
    if (!f) throw std::runtime_error("cannot write " + path);

    const auto channels = static_cast<std::uint16_t>(buffer.channels);
    const auto rate = static_cast<std::uint32_t>(buffer.sampleRate);
    const auto dataBytes = static_cast<std::uint32_t>(buffer.samples.size() * 2);

    f.write("RIFF", 4);
    putU32(f, 36 + dataBytes);
    f.write("WAVE", 4);
    f.write("fmt ", 4);
    putU32(f, 16);
    putU16(f, kFormatPcm);
    putU16(f, channels);
    putU32(f, rate);
    putU32(f, rate * channels * 2);
    putU16(f, static_cast<std::uint16_t>(channels * 2));
    putU16(f, 16);
    f.write("data", 4);
    putU32(f, dataBytes);

    for (float s : buffer.samples) {
        float c = std::clamp(s, -1.0f, 1.0f);
        auto q = static_cast<std::int16_t>(std::lrint(c * 32767.0f));
        putU16(f, static_cast<std::uint16_t>(q));
    }
    if (!f) throw std::runtime_error("write failed for " + path);
}

std::vector<float> toMono(const AudioBuffer& buffer) {
    if (buffer.channels == 1) return buffer.samples;
    std::vector<float> mono(buffer.frames(), 0.0f);
    const float scale = 1.0f / static_cast<float>(buffer.channels);
    for (std::size_t i = 0; i < mono.size(); ++i) {
        float sum = 0.0f;
        for (int c = 0; c < buffer.channels; ++c) sum += buffer.samples[i * buffer.channels + c];
        mono[i] = sum * scale;
    }
    return mono;
}

void writeMonoWav(const std::string& path, const std::vector<float>& samples, int sampleRate) {
    AudioBuffer b;
    b.sampleRate = sampleRate;
    b.channels = 1;
    b.samples = samples;
    writeWav(path, b);
}

} // namespace rtdsp
