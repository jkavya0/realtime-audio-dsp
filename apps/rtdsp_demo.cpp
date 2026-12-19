// Runs all three parts of the project on generated test signals and writes the results:
//   - WAV files to listen to (noisy vs. denoised, mic vs. echo-cancelled, hum removal)
//   - CSV files that scripts/plot_results.py turns into the plots in the README
//   - a metrics summary (results/metrics.md) and a real-time benchmark table
//
// Usage: rtdsp_demo [output_dir]      (default: results)

#include <cmath>
#include <cstdio>
#include <fstream>
#include <iomanip>
#include <memory>
#include <sstream>
#include <string>
#include <filesystem>

#include "rtdsp/biquad.hpp"
#include "rtdsp/block_runner.hpp"
#include "rtdsp/echo_canceller.hpp"
#include "rtdsp/fir.hpp"
#include "rtdsp/metrics.hpp"
#include "rtdsp/noise_reduction.hpp"
#include "rtdsp/signals.hpp"
#include "rtdsp/wav.hpp"

using namespace rtdsp;

namespace {

constexpr double kFs = 16000.0;
constexpr int kFsInt = 16000;
const double kPi = std::acos(-1.0);

std::string g_dir = "results";
std::ostringstream g_report;

std::string path(const std::string& name) { return g_dir + "/" + name; }

double db(std::complex<double> h) { return 20.0 * std::log10(std::abs(h) + 1e-15); }

std::vector<float> leadIn(const std::vector<float>& s, std::size_t n) {
    std::vector<float> out(n, 0.0f);
    out.insert(out.end(), s.begin(), s.end());
    return out;
}

std::vector<float> dropLatency(const std::vector<float>& y, std::size_t d) {
    std::vector<float> out(y.begin() + static_cast<std::ptrdiff_t>(d), y.end());
    out.resize(y.size(), 0.0f);
    return out;
}

// ---------------------------------------------------------------- filters
void filterDemo() {
    std::puts("== Filters");
    std::ofstream csv(path("filter_responses.csv"));
    csv << "freq,lowpass_1k,highpass_300,peaking_2k_+6,notch_50,butter4_lp_1k,fir_hamming_lp_2k,fir_blackman_lp_2k\n";

    auto lp = designBiquad(BiquadType::Lowpass, kFs, 1000.0, 0.707);
    auto hp = designBiquad(BiquadType::Highpass, kFs, 300.0, 0.707);
    auto pk = designBiquad(BiquadType::Peaking, kFs, 2000.0, 1.0, 6.0);
    auto nt = designBiquad(BiquadType::Notch, kFs, 50.0, 10.0);
    auto bw = designButterworth(false, 4, kFs, 1000.0);
    auto firH = designFirLowpass(101, kFs, 2000.0, WindowType::Hamming);
    auto firB = designFirLowpass(101, kFs, 2000.0, WindowType::Blackman);

    // Log-spaced frequency grid from 10 Hz to Nyquist.
    for (int i = 0; i <= 400; ++i) {
        double f = 10.0 * std::pow(kFs / 2.0 / 10.0, i / 400.0) * 0.9999;
        csv << f << ',' << db(lp.response(f, kFs)) << ',' << db(hp.response(f, kFs)) << ','
            << db(pk.response(f, kFs)) << ',' << db(nt.response(f, kFs)) << ',' << db(bw.response(f, kFs)) << ','
            << db(firResponse(firH, f, kFs)) << ',' << db(firResponse(firB, f, kFs)) << '\n';
    }

    // Practical example: speech with 50 Hz mains hum and its harmonics, removed with a notch cascade.
    auto speech = speechLike(kFs, 5 * kFsInt, 50);
    std::vector<float> hummy(speech.size());
    for (std::size_t i = 0; i < speech.size(); ++i) {
        double t = double(i) / kFs;
        hummy[i] = speech[i] + static_cast<float>(0.15 * std::sin(2 * kPi * 50 * t) + 0.08 * std::sin(2 * kPi * 150 * t) +
                                                  0.04 * std::sin(2 * kPi * 250 * t));
    }
    BiquadCascade dehum;
    for (double f : {50.0, 150.0, 250.0}) dehum.add(designBiquad(BiquadType::Notch, kFs, f, 30.0));
    auto clean = runInBlocks(dehum, hummy, 128, kFs);
    writeMonoWav(path("hum_input.wav"), hummy, kFsInt);
    writeMonoWav(path("hum_removed.wav"), clean, kFsInt);

    const std::size_t settle = kFsInt / 2;  // skip the notch filters' start-up transient
    std::vector<float> ref(speech.begin() + settle, speech.end());
    std::vector<float> in(hummy.begin() + settle, hummy.end());
    std::vector<float> out(clean.begin() + settle, clean.end());
    const double before = snrDb(ref, in), after = snrDb(ref, out);
    std::printf("hum removal: SNR %.1f dB -> %.1f dB\n", before, after);

    g_report << "## Filters\n\n"
             << "| Check | Result |\n|---|---|\n"
             << "| Biquad lowpass 1 kHz, Q 0.707: gain at cutoff | " << db(lp.response(1000, kFs)) << " dB |\n"
             << "| Peaking EQ +6 dB at 2 kHz: gain at centre | " << db(pk.response(2000, kFs)) << " dB |\n"
             << "| Notch 50 Hz: gain at 50 Hz | " << (db(nt.response(50, kFs)) < -100 ? std::string("below -100") : std::to_string(db(nt.response(50, kFs)))) << " dB |\n"
             << "| 4th-order Butterworth 1 kHz: gain at 4 kHz | " << db(bw.response(4000, kFs)) << " dB |\n"
             << "| 50/150/250 Hz hum removal on speech-like signal (SNR) | " << before << " dB -> " << after << " dB |\n\n";
}

// ---------------------------------------------------------------- noise reduction
void noiseReductionDemo() {
    std::puts("== Noise reduction");
    g_report << "## Noise reduction\n\n"
             << "8 s speech-like signal, 0.5 s noise-only lead-in, 128-sample blocks, 512-point STFT.\n\n"
             << "| Noise | Input SNR | Output SNR | Input segSNR | Output segSNR |\n|---|---|---|---|---|\n";

    auto clean = leadIn(speechLike(kFs, 8 * kFsInt, 60), kFsInt / 2);
    struct Case { const char* name; std::vector<float> noise; double snr; };
    Case cases[] = {
        {"white, 5 dB", whiteNoise(clean.size(), 0.1f, 61), 5.0},
        {"pink, 5 dB", pinkNoise(clean.size(), 0.1f, 62), 5.0},
        {"white, 0 dB", whiteNoise(clean.size(), 0.1f, 63), 0.0},
        {"pink, 10 dB", pinkNoise(clean.size(), 0.1f, 64), 10.0},
    };

    writeMonoWav(path("nr_clean.wav"), clean, kFsInt);
    bool first = true;
    for (auto& c : cases) {
        auto noisy = mixAtSnr(clean, c.noise, c.snr);
        NoiseReducer nr;
        auto out = dropLatency(runInBlocks(nr, noisy, 128, kFs), nr.latency());
        const double s0 = snrDb(clean, noisy), s1 = snrDb(clean, out);
        const double g0 = segmentalSnrDb(clean, noisy, 320), g1 = segmentalSnrDb(clean, out, 320);
        std::printf("%-12s SNR %.1f -> %.1f dB, segSNR %.1f -> %.1f dB\n", c.name, s0, s1, g0, g1);
        g_report << "| " << c.name << " | " << s0 << " dB | " << s1 << " dB | " << g0 << " dB | " << g1 << " dB |\n";
        if (first) {  // keep one example as audio and for the spectrogram plot
            writeMonoWav(path("nr_noisy.wav"), noisy, kFsInt);
            writeMonoWav(path("nr_denoised.wav"), out, kFsInt);
            first = false;
        }
    }
    g_report << "\nSNR is measured against the clean signal after removing the 32 ms STFT latency.\n\n";
}

// ---------------------------------------------------------------- echo cancellation
void echoDemo() {
    std::puts("== Echo cancellation");
    const std::size_t n = 14 * kFsInt;
    auto far = speechLike(kFs, n, 70);
    auto rir = roomImpulseResponse(kFs, 800, 64, 0.1, 0.3f, 71);  // 50 ms, 4 ms direct-path delay
    auto echo = convolve(far, rir);

    // Near-end talker joins for 9-12 s; low background noise in the mic throughout (-45 dB).
    auto nearRaw = speechLike(kFs, n, 72, 210.0);
    std::vector<float> nearEnd(n, 0.0f);
    for (std::size_t i = 9 * kFsInt; i < 12 * kFsInt; ++i) nearEnd[i] = nearRaw[i];
    auto bg = whiteNoise(n, rms(echo) * 0.0056f, 73);  // about 45 dB below the echo

    std::vector<float> mic(n);
    for (std::size_t i = 0; i < n; ++i) mic[i] = echo[i] + nearEnd[i] + bg[i];

    EchoCanceller aec;
    std::vector<float> out(n);
    std::vector<int> dt(n);
    for (std::size_t start = 0; start < n; start += 128) {
        const std::size_t len = std::min<std::size_t>(128, n - start);
        aec.process(far.data() + start, mic.data() + start, out.data() + start, len);
        for (std::size_t i = start; i < start + len; ++i) dt[i] = aec.doubleTalkActive() ? 1 : 0;
    }

    writeMonoWav(path("aec_far_end.wav"), far, kFsInt);
    writeMonoWav(path("aec_mic.wav"), mic, kFsInt);
    writeMonoWav(path("aec_output.wav"), out, kFsInt);

    // ERLE needs the echo part only, so subtract the known near-end and noise from the output.
    std::vector<float> residual(n);
    for (std::size_t i = 0; i < n; ++i) residual[i] = out[i] - nearEnd[i] - bg[i];
    const std::size_t win = kFsInt / 10;
    const double winD = static_cast<double>(win);
    auto windowTime = [&](std::size_t w) { return (static_cast<double>(w) + 0.5) * winD / kFs; };
    auto erle = erleCurve(echo, residual, win);

    std::ofstream csv(path("aec_erle.csv"));
    csv << "time,erle_db,double_talk,mic,out\n";
    for (std::size_t w = 0; w < erle.size(); ++w) {
        double dtFrac = 0, pm = 0, po = 0;
        for (std::size_t i = w * win; i < (w + 1) * win; ++i) {
            dtFrac += dt[i];
            pm += double(mic[i]) * mic[i];
            po += double(out[i]) * out[i];
        }
        csv << windowTime(w) << ',' << erle[w] << ',' << dtFrac / winD << ',' << toDb(pm / winD) << ','
            << toDb(po / winD) << '\n';
    }

    auto meanErle = [&](double t0, double t1) {
        double s = 0; int c = 0;
        for (std::size_t w = 0; w < erle.size(); ++w) {
            double t = windowTime(w);
            if (t >= t0 && t < t1 && std::isfinite(erle[w])) { s += erle[w]; ++c; }
        }
        return c ? s / c : 0.0;
    };
    // Time to reach 20 dB ERLE (first window above it).
    double tConv = -1;
    for (std::size_t w = 0; w < erle.size(); ++w)
        if (std::isfinite(erle[w]) && erle[w] > 20.0) { tConv = windowTime(w); break; }

    std::vector<float> refDt(nearEnd.begin() + 9 * kFsInt, nearEnd.begin() + 12 * kFsInt);
    std::vector<float> micDt(mic.begin() + 9 * kFsInt, mic.begin() + 12 * kFsInt);
    std::vector<float> outDt(out.begin() + 9 * kFsInt, out.begin() + 12 * kFsInt);
    const double nerIn = snrDb(refDt, micDt), nerOut = snrDb(refDt, outDt);

    std::printf("ERLE 3-9 s: %.1f dB, 12-14 s: %.1f dB, 20 dB reached after %.1f s\n", meanErle(3, 9), meanErle(12, 14), tConv);
    std::printf("double-talk near-end/echo: %.1f dB -> %.1f dB\n", nerIn, nerOut);

    g_report << "## Echo cancellation\n\n"
             << "14 s far-end speech-like signal, 50 ms simulated room (RT60 100 ms), 1024-tap NLMS, mu = 0.5.\n"
             << "Near-end talker active from 9 to 12 s (double-talk).\n\n"
             << "| Metric | Result |\n|---|---|\n"
             << "| Time to reach 20 dB ERLE | " << tConv << " s |\n"
             << "| Mean ERLE, 3-9 s (far-end only, converged) | " << meanErle(3, 9) << " dB |\n"
             << "| Mean ERLE, 12-14 s (after double-talk) | " << meanErle(12, 14) << " dB |\n"
             << "| Near-end to echo ratio during double-talk | " << nerIn << " dB -> " << nerOut << " dB |\n\n";
}

// ---------------------------------------------------------------- benchmark
void benchmark() {
    std::puts("== Real-time benchmark");
    g_report << "## Real-time performance\n\n"
             << "Processing time per block vs. the time the block represents (one core, Release build).\n\n"
             << "| Processor | Sample rate | Block | Deadline | Mean | Max | Load |\n|---|---|---|---|---|---|---|\n";

    std::ofstream csv(path("benchmark.csv"));
    csv << "processor,fs,block,deadline_us,mean_us,max_us,load_percent\n";

    auto report = [&](const char* name, double fs, const TimingStats& s) {
        std::printf("%-26s %5.0f Hz block %4zu: mean %7.1f us, max %7.1f us, load %5.2f %%\n", name, fs, s.blockSize,
                    s.meanUs, s.maxUs, 100 * s.realTimeFactor());
        csv << name << ',' << fs << ',' << s.blockSize << ',' << s.deadlineUs << ',' << s.meanUs << ',' << s.maxUs << ','
            << 100 * s.realTimeFactor() << '\n';
        g_report << "| " << name << " | " << fs / 1000 << " kHz | " << s.blockSize << " | " << s.deadlineUs / 1000
                 << " ms | " << s.meanUs << " us | " << s.maxUs << " us | " << std::setprecision(2) << 100 * s.realTimeFactor()
                 << std::setprecision(1) << " % |\n";
    };

    for (double fs : {16000.0, 48000.0}) {
        const auto len = static_cast<std::size_t>(10 * fs);
        auto x = mixAtSnr(speechLike(fs, len, 80), whiteNoise(len, 0.1f, 81), 10.0);
        for (std::size_t block : {64u, 256u}) {
            BiquadCascade eq;  // 5-band parametric EQ
            for (double f : {100.0, 400.0, 1500.0, 4000.0, 7000.0}) eq.add(designBiquad(BiquadType::Peaking, fs, f, 1.0, 3.0));
            TimingStats s;
            runInBlocks(eq, x, block, fs, &s);
            report("5-band biquad EQ", fs, s);

            FirFilter fir(designFirLowpass(129, fs, 4000.0, WindowType::Blackman));
            runInBlocks(fir, x, block, fs, &s);
            report("129-tap FIR", fs, s);

            NoiseReductionConfig cfg;
            cfg.sampleRate = static_cast<float>(fs);
            cfg.frameSize = fs > 20000 ? 2048 : 512;
            NoiseReducer nr(cfg);
            runInBlocks(nr, x, block, fs, &s);
            report("Noise reduction (STFT)", fs, s);

            EchoCancellerConfig ac;
            ac.filterLength = static_cast<std::size_t>(0.064 * fs);
            ac.sampleRate = static_cast<float>(fs);
            EchoCanceller aec(ac);
            std::vector<float> out(len);
            auto echo = convolve(x, roomImpulseResponse(fs, static_cast<std::size_t>(0.05 * fs), 64, 0.1, 0.3f));
            s = timeBlocks(len, block, fs, [&](std::size_t st, std::size_t n) {
                aec.process(x.data() + st, echo.data() + st, out.data() + st, n);
            });
            report(fs > 20000 ? "Echo canceller (3072 taps)" : "Echo canceller (1024 taps)", fs, s);
        }
    }
    g_report << "\nLoad = mean time per block / block duration. Numbers depend on the machine; run `rtdsp_demo` to measure yours.\n";
}

} // namespace

int main(int argc, char** argv) {
    if (argc > 1) g_dir = argv[1];
    std::filesystem::create_directories(g_dir);
    g_report.setf(std::ios::fixed);
    g_report.precision(1);

    try {
        filterDemo();
        noiseReductionDemo();
        echoDemo();
        benchmark();
    } catch (const std::exception& e) {
        std::fprintf(stderr, "error: %s\n", e.what());
        return 1;
    }

    std::ofstream md(path("metrics.md"));
    md << "# Results\n\nGenerated by `rtdsp_demo`. All signals are synthetic and generated with fixed seeds.\n\n"
       << g_report.str();
    std::printf("\nwrote results to %s/\n", g_dir.c_str());
    return 0;
}
