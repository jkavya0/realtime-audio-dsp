// Reduces stationary background noise in a speech recording.
//
// Example:
//   rtdsp_denoise --floor -15 --block 128 noisy.wav clean.wav
//
// The first ~0.25 s should contain noise only, so the noise estimate has a good start.

#include <cstdio>

#include "cli.hpp"
#include "rtdsp/noise_reduction.hpp"
#include "rtdsp/wav.hpp"

using namespace rtdsp;

int main(int argc, char** argv) {
    try {
        cli::Args args(argc, argv);
        if (args.has("help") || args.positional.size() != 2) {
            std::puts(
                "usage: rtdsp_denoise [options] input.wav output.wav\n"
                "  --floor DB   maximum attenuation per bin (default -15)\n"
                "  --frame N    STFT frame size, power of two (default: 32 ms worth of samples)\n"
                "  --block N    processing block size (default 128)");
            return args.has("help") ? 0 : 1;
        }

        AudioBuffer in = readWav(args.positional[0]);
        std::vector<float> x = toMono(in);
        const double fs = in.sampleRate;

        NoiseReductionConfig cfg;
        cfg.sampleRate = static_cast<float>(fs);
        cfg.minGainDb = static_cast<float>(args.num("floor", -15.0));
        // Default to the power of two closest to 32 ms, so the frequency resolution is the same at any rate.
        std::size_t frame = 256;
        while (frame * 2 <= static_cast<std::size_t>(0.032 * fs * 1.5)) frame *= 2;
        cfg.frameSize = static_cast<std::size_t>(args.num("frame", static_cast<double>(frame)));

        NoiseReducer nr(cfg);
        TimingStats stats;
        auto y = runInBlocks(nr, x, static_cast<std::size_t>(args.num("block", 128)), fs, &stats);

        // Remove the STFT latency so the output lines up with the input.
        std::vector<float> aligned(y.begin() + static_cast<std::ptrdiff_t>(std::min(nr.latency(), y.size())), y.end());
        aligned.resize(y.size(), 0.0f);
        writeMonoWav(args.positional[1], aligned, in.sampleRate);

        std::printf("frame size     : %zu (latency %.1f ms)\n", cfg.frameSize, 1000.0 * double(nr.latency()) / fs);
        cli::printTiming(stats, fs);
        return 0;
    } catch (const std::exception& e) {
        std::fprintf(stderr, "error: %s\n", e.what());
        return 1;
    }
}
