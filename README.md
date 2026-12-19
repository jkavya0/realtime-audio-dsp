# Real-Time Audio DSP in C++

[![CI](https://github.com/jkavya0/realtime-audio-dsp/actions/workflows/ci.yml/badge.svg)](https://github.com/jkavya0/realtime-audio-dsp/actions/workflows/ci.yml)
![C++17](https://img.shields.io/badge/C%2B%2B-17-blue)
![License: MIT](https://img.shields.io/badge/license-MIT-green)

A small C++17 library of real-time audio algorithms, written from scratch without external dependencies:

- **Digital filters**: biquad IIR (lowpass, highpass, bandpass, notch, peaking EQ, shelves), Butterworth cascades and windowed-sinc FIR filters
- **Noise reduction**: STFT-domain Wiener filtering with decision-directed SNR estimation and noise tracking
- **Acoustic echo cancellation**: NLMS adaptive filter with a two-part double-talk detector
- **Real-time framework**: every processor works on blocks of any size, like an audio callback, and the timing of each block is measured against its deadline

Everything is tested with CTest, built in CI on Linux, macOS and Windows (including an AddressSanitizer/UBSan build), and the results below come from the included demo program.

## Results

All numbers come from `rtdsp_demo`, which uses synthetic, deterministic test signals (see [docs/results.md](docs/results.md) for the full report).

| Part | Test | Result |
|---|---|---|
| Noise reduction | speech-like signal + white noise at 5 dB SNR | SNR 5.0 → 10.7 dB, segmental SNR 4.0 → 8.4 dB |
| Noise reduction | speech-like signal + pink noise at 5 dB SNR | SNR 5.0 → 9.7 dB, segmental SNR 4.2 → 7.5 dB |
| Echo cancellation | 50 ms simulated room, far-end only | 27 dB mean ERLE, 20 dB reached after 0.9 s |
| Echo cancellation | double-talk (both sides talking) | near-end to echo ratio 9.6 → 15.9 dB |
| Filters | 50/150/250 Hz mains hum on speech-like signal | SNR −5.6 → 10.8 dB with a notch cascade |
| Real-time load | 1024-tap echo canceller, 16 kHz, 64-sample blocks | ~1 % of one CPU core |

### Filter responses

![Filter responses](docs/images/filter_responses.png)

The left panel shows the biquad designs. The right panel shows how the window choice for an FIR filter trades transition width for stopband attenuation: about −58 dB with Hamming and about −86 dB with Blackman for this 101-tap design.

### Noise reduction

![Noise reduction spectrograms](docs/images/noise_reduction_spectrogram.png)

The harmonics and formants come through, and the background noise is attenuated by up to 15 dB (the configured gain floor).

### Echo cancellation

![Echo cancellation](docs/images/echo_cancellation.png)

The far-end signal plays for the whole 14 s, and a near-end talker joins from 9 to 12 s. Outside double-talk, the output is 25–35 dB below the microphone signal. During double-talk, the detector freezes adaptation and the near-end speech passes through.

### Audio examples

Example files in [docs/audio](docs/audio). GitHub lets you play them from the file view:
[noisy](docs/audio/nr_noisy.wav) / [denoised](docs/audio/nr_denoised.wav) ·
[microphone with echo](docs/audio/aec_mic.wav) / [echo cancelled](docs/audio/aec_output.wav) ·
[with hum](docs/audio/hum_input.wav) / [hum removed](docs/audio/hum_removed.wav)

## How it works

### Block processing

Audio drivers call the application with small blocks (typically 32–512 samples) and expect the output before the next block arrives. Every processor implements the same interface:

```cpp
class BlockProcessor {
public:
    virtual void process(const float* in, float* out, std::size_t n) = 0;
    virtual void reset() = 0;
    virtual std::size_t latency() const;
};
```

Design rules that follow from running inside a callback:

- **No heap allocation, locks or I/O in `process()`.** All buffers are allocated in the constructor.
- **Output doesn't depend on block size.** A test runs each processor with block sizes 1, 7, 64, 128, 333 and 1024 and checks the outputs are identical.
- **Latency is reported**, so callers can align signals: 0 for IIR filters, (N−1)/2 for linear-phase FIR, one frame for the STFT.
- `runInBlocks()` / `timeBlocks()` measure mean and worst-case time per block against the deadline (block size / sample rate).

### Filters (`biquad.hpp`, `fir.hpp`)

- **Biquads** use the bilinear-transform designs from the *Audio EQ Cookbook* and run in **transposed direct form II**. This form needs only two state variables and has good numerical behaviour in floating point. Coefficients can be changed while running, as needed for an EQ.
- **Butterworth** filters of any even order are built as cascades of biquads, with one section per conjugate pole pair. Each section's Q comes from its pole angle.
- **FIR** filters use the windowed-sinc method (lowpass, highpass by spectral inversion, bandpass as a difference of lowpasses). The streaming filter stores its delay line twice back to back, so the last N samples are always contiguous and the inner loop needs no modulo.

### STFT framework (`stft.hpp`)

`StftProcessor` collects samples into 50 %-overlapping frames, applies a square-root Hann window, runs an FFT, calls a virtual `processSpectrum()`, and resynthesises with weighted overlap-add. Two square-root Hann windows multiply to a Hann window, and shifted Hann windows at 50 % overlap sum to one. Without spectral changes the output is therefore the input delayed by one frame, which a unit test checks to within 1e-5. The FFT is an iterative radix-2 implementation with precomputed twiddles and bit-reversal table.

### Noise reduction (`noise_reduction.hpp`)

Per frequency bin and frame:

1. **Noise estimate**: initialised from the first 0.25 s (assumed noise-only), then updated by recursive averaging only in bins where the smoothed power is within 3 dB of the current estimate. If a bin looks like speech, the estimate only creeps up slowly (about 0.8 dB/s), so a real rise in noise level is still picked up. A test checks the estimate recovers from a 6 dB step in noise level.
2. **A-priori SNR** with the **decision-directed** method (Ephraim & Malah): a weighted mix of the previous frame's cleaned power and the current excess power. This smoothing is what keeps "musical noise" down compared with plain spectral subtraction.
3. **Wiener gain** ξ / (1 + ξ), limited to a floor of −15 dB. Attenuating noise rather than removing it completely sounds more natural and limits artefacts.

I first tried continuous minimum tracking (Doblinger) for the noise estimate. Comparing it against a fixed, ideal noise estimate showed that speech energy leaked into the estimate and cost about 2.5 dB of SNR improvement. The gated update gets within 0.5 dB of the ideal case.

### Echo cancellation (`echo_canceller.hpp`)

The mic signal is echo (the far-end signal filtered by the room) plus near-end speech. An **NLMS** filter estimates the room impulse response from the far-end signal and subtracts its echo estimate. The step size is normalised by the far-end energy in the filter window, which is updated incrementally (O(1) per sample), so convergence speed doesn't depend on the playback level.

Adapting while the near-end person talks would make the filter drift, so two detectors freeze adaptation:

- **Geigel**: the mic sample is louder than half the far-end peak over the filter window. Fast, but only catches near-end speech that is louder than the echo.
- **Error energy**: the filter keeps a running estimate of the ERLE it achieves. If the error power is 9 dB above what that ERLE predicts *and* the mic is louder than the echo estimate, something other than echo is present. The second condition separates double-talk from the case where the far-end excites frequencies the filter hasn't learned yet. That case also raises the error, but there the filter should keep adapting. In the demo scenario, adding it cut false detections during far-end-only speech from 31 % to 10 % of the time and raised the mean ERLE from about 23 to 27 dB.

During long double-talk the ERLE estimate decays slowly, so a changed echo path can't lock adaptation off for good.

## Building

Requires CMake ≥ 3.16 and a C++17 compiler. There are no other dependencies.

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel
ctest --test-dir build --output-on-failure
```

Options: `-DRTDSP_SANITIZE=ON` (AddressSanitizer + UBSan), `-DRTDSP_BUILD_TESTS=OFF`, `-DRTDSP_BUILD_APPS=OFF`.

## Command-line tools

```bash
# Noise reduction (the first ~0.25 s should be noise only)
./build/rtdsp_denoise --floor -15 --block 128 noisy.wav denoised.wav

# Echo cancellation: far-end (loudspeaker) signal, mic recording, output
./build/rtdsp_aec --taps 1024 --mu 0.5 far_end.wav mic.wav out.wav

# Filters
./build/rtdsp_filter --type notch --freq 50 --q 30 in.wav out.wav
./build/rtdsp_filter --type peaking --freq 3000 --q 1 --gain 6 in.wav out.wav
./build/rtdsp_filter --type butter-hp --freq 100 --order 4 in.wav out.wav
./build/rtdsp_filter --type fir-lp --freq 4000 --taps 101 --window blackman in.wav out.wav

# All demos, metrics and the real-time benchmark
./build/rtdsp_demo results
python3 scripts/plot_results.py results docs/images   # optional, needs numpy + matplotlib
```

Each tool prints the per-block timing. For example, `rtdsp_aec` on the 14 s demo recording:

```
filter length  : 1024 taps (64.0 ms echo tail)
block size     : 128 samples (8.00 ms at 16000 Hz)
blocks         : 1750
mean per block : 81.11 us
max per block  : 295.32 us
real-time load : 1.01 % of one core
deadline misses: 0
```

WAV input can be 16/24/32-bit PCM or 32-bit float, mono or stereo (mixed to mono). Output is 16-bit PCM.

## Project structure

```
include/rtdsp/       public headers
  processor.hpp        BlockProcessor interface
  biquad.hpp fir.hpp   filters and filter design
  fft.hpp stft.hpp     FFT and streaming STFT / overlap-add
  noise_reduction.hpp  Wiener noise reducer
  echo_canceller.hpp   NLMS echo canceller with double-talk detection
  block_runner.hpp     block-wise processing and timing
  signals.hpp          test signals (sweeps, noise, speech-like signal, room responses)
  metrics.hpp          SNR, segmental SNR, ERLE
  wav.hpp              WAV reader/writer
src/                 implementations
apps/                rtdsp_filter, rtdsp_denoise, rtdsp_aec, rtdsp_demo
tests/               unit tests (one executable per module, run by CTest)
scripts/             plotting script for the figures
docs/                figures, audio examples, full results
```

## Testing

There are 8 test executables with 38 tests, covering:

- **FFT** against a direct DFT, inverse roundtrip
- **Filters**: −3 dB point, notch depth, peaking/shelf gain, Butterworth slope, FIR linear phase and stopband attenuation per window, streaming FIR vs. direct convolution with odd block sizes
- **STFT**: perfect reconstruction for several frame sizes, in-place processing
- **Block-size independence** of the IIR filters and the noise reducer
- **Noise reduction**: SNR improvement on white and pink noise, tracking a noise level step, gain range, silence in → silence out
- **Echo cancellation**: convergence on white noise and speech-like signals, near-end preserved during double-talk, no adaptation with a silent far-end
- **WAV**: roundtrip, stereo mixdown, clipping, rejecting non-WAV files

## Limitations and next steps

- The evaluation uses **synthetic signals** (harmonic speech-like source with formants, simulated room impulse responses). They are reproducible, but real recordings would be the next step. For example, VoiceBank+DEMAND for noise reduction and the AEC Challenge data for echo cancellation, evaluated with PESQ/STOI.
- The echo canceller is **time-domain NLMS**, with cost O(L) per sample. For longer echo tails or 48 kHz, a partitioned frequency-domain filter (MDF) would be much cheaper and converges faster on speech.
- At the **onset of near-end speech** a few milliseconds leak into the adaptation before the detectors react, which shows as the ERLE dip around 10.4 s in the plot. Real systems add a **residual echo suppressor** after the linear filter.
- **Fixed-point (Q15/Q31) versions** of the filters and NLMS, compared against these float implementations, would match how this runs on DSPs and embedded targets.
- Live audio I/O (e.g. PortAudio or RtAudio) to run the processors on a real sound card.
- Denormal handling (flush-to-zero) for very quiet signals on x86.

## References

- R. Bristow-Johnson, *Cookbook formulae for audio EQ biquad filter coefficients*
- Y. Ephraim, D. Malah, "Speech enhancement using a minimum mean-square error short-time spectral amplitude estimator", IEEE Trans. ASSP, 1984
- S. Haykin, *Adaptive Filter Theory*, Prentice Hall
- D. L. Duttweiler, "A twelve-channel digital echo canceler", IEEE Trans. Communications, 1978 (Geigel detector)
- A. V. Oppenheim, R. W. Schafer, *Discrete-Time Signal Processing*

## License

MIT, see [LICENSE](LICENSE).
