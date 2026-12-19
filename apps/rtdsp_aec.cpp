// Removes loudspeaker echo from a microphone recording.
//
// Example:
//   rtdsp_aec --taps 1024 --mu 0.5 far_end.wav microphone.wav output.wav
//
// far_end.wav is what was played on the loudspeaker; microphone.wav is the recording.
// Both must have the same sample rate and be time-aligned (as they would be inside a device).

#include <algorithm>
#include <cstdio>

#include "cli.hpp"
#include "rtdsp/echo_canceller.hpp"
#include "rtdsp/wav.hpp"

using namespace rtdsp;

int main(int argc, char** argv) {
    try {
        cli::Args args(argc, argv);
        if (args.has("help") || args.positional.size() != 3) {
            std::puts(
                "usage: rtdsp_aec [options] far_end.wav microphone.wav output.wav\n"
                "  --taps N     adaptive filter length (default 1024)\n"
                "  --mu X       NLMS step size, 0 < mu < 2 (default 0.5)\n"
                "  --block N    processing block size (default 128)");
            return args.has("help") ? 0 : 1;
        }

        AudioBuffer farBuf = readWav(args.positional[0]);
        AudioBuffer micBuf = readWav(args.positional[1]);
        if (farBuf.sampleRate != micBuf.sampleRate) throw std::runtime_error("sample rates differ");

        std::vector<float> far = toMono(farBuf);
        std::vector<float> mic = toMono(micBuf);
        const std::size_t n = std::min(far.size(), mic.size());
        const double fs = micBuf.sampleRate;

        EchoCancellerConfig cfg;
        cfg.filterLength = static_cast<std::size_t>(args.num("taps", 1024));
        cfg.stepSize = static_cast<float>(args.num("mu", 0.5));
        cfg.sampleRate = static_cast<float>(fs);
        cfg.doubleTalkHold = static_cast<std::size_t>(0.015 * fs);
        EchoCanceller aec(cfg);

        std::vector<float> out(n);
        auto stats = timeBlocks(n, static_cast<std::size_t>(args.num("block", 128)), fs,
                                [&](std::size_t start, std::size_t len) {
                                    aec.process(far.data() + start, mic.data() + start, out.data() + start, len);
                                });
        writeMonoWav(args.positional[2], out, micBuf.sampleRate);

        std::printf("filter length  : %zu taps (%.1f ms echo tail)\n", cfg.filterLength, 1000.0 * double(cfg.filterLength) / fs);
        std::printf("final ERLE est.: %.1f dB\n", aec.erleEstimateDb());
        cli::printTiming(stats, fs);
        return 0;
    } catch (const std::exception& e) {
        std::fprintf(stderr, "error: %s\n", e.what());
        return 1;
    }
}
