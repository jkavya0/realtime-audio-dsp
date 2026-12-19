// Applies a digital filter to a WAV file, block by block.
//
// Examples:
//   rtdsp_filter --type notch --freq 50 --q 10 in.wav out.wav       (remove mains hum)
//   rtdsp_filter --type peaking --freq 3000 --q 1 --gain 6 in.wav out.wav
//   rtdsp_filter --type butter-hp --freq 100 --order 4 in.wav out.wav
//   rtdsp_filter --type fir-lp --freq 4000 --taps 101 --window blackman in.wav out.wav

#include <cstdio>
#include <memory>

#include "cli.hpp"
#include "rtdsp/biquad.hpp"
#include "rtdsp/fir.hpp"
#include "rtdsp/wav.hpp"

using namespace rtdsp;

static void usage() {
    std::puts(
        "usage: rtdsp_filter --type TYPE --freq HZ [options] input.wav output.wav\n"
        "  TYPE: lowpass highpass bandpass notch peaking lowshelf highshelf\n"
        "        butter-lp butter-hp fir-lp fir-hp\n"
        "  --q Q             quality factor for biquads (default 0.707)\n"
        "  --gain DB         gain for peaking / shelf filters (default 0)\n"
        "  --order N         Butterworth order, even (default 4)\n"
        "  --taps N          FIR length, odd (default 101)\n"
        "  --window W        FIR window: hann hamming blackman (default hamming)\n"
        "  --block N         processing block size (default 256)");
}

static WindowType parseWindow(const std::string& w) {
    if (w == "hann") return WindowType::Hann;
    if (w == "blackman") return WindowType::Blackman;
    if (w == "rect") return WindowType::Rectangular;
    return WindowType::Hamming;
}

int main(int argc, char** argv) {
    try {
        cli::Args args(argc, argv);
        if (args.has("help") || args.positional.size() != 2 || !args.has("type") || !args.has("freq")) {
            usage();
            return args.has("help") ? 0 : 1;
        }

        AudioBuffer in = readWav(args.positional[0]);
        std::vector<float> x = toMono(in);
        const double fs = in.sampleRate;
        const std::string type = args.get("type", "");
        const double f = args.num("freq", 1000.0);
        const double q = args.num("q", 0.707);
        const double g = args.num("gain", 0.0);

        std::unique_ptr<BlockProcessor> proc;
        if (type == "butter-lp" || type == "butter-hp") {
            proc = std::make_unique<BiquadCascade>(
                designButterworth(type == "butter-hp", static_cast<int>(args.num("order", 4)), fs, f));
        } else if (type == "fir-lp" || type == "fir-hp") {
            auto taps = static_cast<std::size_t>(args.num("taps", 101));
            auto w = parseWindow(args.get("window", "hamming"));
            proc = std::make_unique<FirFilter>(type == "fir-lp" ? designFirLowpass(taps, fs, f, w)
                                                                : designFirHighpass(taps, fs, f, w));
        } else {
            static const std::map<std::string, BiquadType> types = {
                {"lowpass", BiquadType::Lowpass},     {"highpass", BiquadType::Highpass},
                {"bandpass", BiquadType::Bandpass},   {"notch", BiquadType::Notch},
                {"peaking", BiquadType::Peaking},     {"lowshelf", BiquadType::LowShelf},
                {"highshelf", BiquadType::HighShelf}};
            auto it = types.find(type);
            if (it == types.end()) throw std::runtime_error("unknown filter type " + type);
            proc = std::make_unique<Biquad>(designBiquad(it->second, fs, f, q, g));
        }

        TimingStats stats;
        auto y = runInBlocks(*proc, x, static_cast<std::size_t>(args.num("block", 256)), fs, &stats);
        writeMonoWav(args.positional[1], y, in.sampleRate);

        std::printf("filter         : %s at %.1f Hz\n", type.c_str(), f);
        cli::printTiming(stats, fs);
        return 0;
    } catch (const std::exception& e) {
        std::fprintf(stderr, "error: %s\n", e.what());
        return 1;
    }
}
