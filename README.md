# Real-Time Audio DSP in C++

A C++17 library of classical audio algorithms that I wrote to run in real time: digital
filters, single-channel noise reduction and acoustic echo cancellation. Everything is written
from scratch without external libraries, including the FFT and the WAV reader.

I built it to practise the part of audio work that matters in products like headsets,
hearing aids or conferencing systems: the algorithms have to process the signal block by block
while it arrives, with a fixed time budget per block, and they must not allocate memory or
block in the processing path. The streaming STFT from this library is also what my
[neural denoising project](https://github.com/jkavya0/neural-audio-denoising) uses for its C++
inference.

## Real-time processing

An audio driver calls the application with small blocks of samples, typically 32 to 512, and
needs the output before the next block arrives. At 16 kHz, a block of 128 samples gives 8 ms of
processing time. If the processing takes longer even once, there is an audible dropout.

Every algorithm in the library implements the same interface:

```cpp
class BlockProcessor {
public:
    virtual void process(const float* in, float* out, std::size_t n) = 0;
    virtual void reset() = 0;
    virtual std::size_t latency() const;
};
```

Rules I followed for everything inside `process()`:

- All buffers are allocated in the constructor. No `new`, no locks, no file access while
  processing, because their timing is not predictable.
- The result must not depend on the block size. The driver decides the block size, and it can
  even change between calls. The tests run every processor with block sizes from 1 to 1024
  and check that the outputs are identical.
- Each processor reports its latency, so signals can be aligned: zero for IIR filters,
  (N - 1) / 2 samples for a linear-phase FIR filter, one frame for STFT processing.

A small timing harness measures the average and the worst-case time per block and counts
deadline misses. The worst case matters more than the average, because one slow block is
enough to cause a dropout.

## Digital filters

### Biquad IIR filters

A biquad is a second-order recursive filter with two poles and two zeros. Most audio
equalisers are built from them, because any higher-order filter can be split into a cascade
of second-order sections, and each section is numerically well behaved.

I designed the coefficients with the bilinear transform from analog prototypes, using the
formulas from Robert Bristow-Johnson's Audio EQ Cookbook: lowpass, highpass, bandpass, notch,
peaking EQ and low/high shelf. The filters run in transposed direct form II. It needs only two
state variables per section and is the usual choice for floating-point implementations.
The coefficients can be changed while the filter is running, as when someone turns an EQ knob.

Butterworth filters of higher order are built as cascades of biquads. The poles of an N-th order
Butterworth filter lie evenly spaced on a half circle, and each conjugate pole pair becomes one
biquad with its own Q.

### FIR filters

FIR filters are designed with the windowed-sinc method. The ideal lowpass filter has an
infinitely long sinc impulse response. Cutting it to N taps causes ripple (the Gibbs
phenomenon), and a window tapers the ends to reduce it. The window choice is a trade-off: a
smoother window gives more stopband attenuation but a wider transition band. For my 101-tap
design, Hamming reaches about -58 dB and Blackman about -86 dB. Highpass filters are made by
spectral inversion, bandpass filters as the difference of two lowpasses.

Symmetric FIR filters have linear phase, so all frequencies are delayed by the same
(N - 1) / 2 samples, which IIR filters can't do. The streaming implementation stores its delay
line twice back to back, so the last N samples are always in one contiguous block of memory and
the inner loop needs no modulo operation.

![Filter responses](docs/images/filter_responses.png)

As a practical example, a cascade of three notch filters removes 50 Hz mains hum and its
harmonics at 150 and 250 Hz from a speech signal. The SNR goes from -5.6 dB to 10.8 dB.

## STFT processing

Noise reduction works in the frequency domain, so the library has a streaming short-time
Fourier transform. It collects samples until half a frame (a hop) is available, then windows
the latest full frame, runs an FFT, lets the algorithm modify the spectrum, transforms back and
overlap-adds the result.

I use a square-root Hann window for both analysis and synthesis. Together they act as one Hann
window, and Hann windows at 50 % overlap add up to exactly one. So if the spectrum isn't
changed, the output is exactly the input, delayed by one frame. The FFT is an iterative radix-2
implementation with the twiddle factors and the bit-reversal table computed once in the
constructor.

## Noise reduction

The noise reducer is a Wiener filter in the STFT domain. For every frequency bin of every frame
it computes a gain between a lower limit and 1 and multiplies the spectrum by it. The gain
depends on the estimated SNR of the bin: high SNR means the bin is mostly speech and is kept,
low SNR means it is mostly noise and is attenuated.

This needs three things:

1. **A noise estimate.** It starts from the first 0.25 s of the signal, which is assumed to be
   noise only. After that, the estimate is updated by averaging, but only in bins where the
   power is close to the current noise level. If a bin looks like speech, the estimate only
   rises very slowly, so it can still follow a change in the background noise.
2. **An SNR estimate.** I use the decision-directed method by Ephraim and Malah. It combines the
   cleaned power from the previous frame with the current frame. This smoothing over time is
   the main reason why the result doesn't have the "musical noise" of simple spectral
   subtraction, where random isolated bins pop up as short tones.
3. **A gain floor of -15 dB.** Removing the noise completely sounds unnatural and damages the
   speech, so the noise is attenuated rather than removed.

My first noise estimator used continuous minimum tracking. When I compared it with an ideal,
fixed noise estimate, I saw that speech energy was leaking into the estimate, which cost about
2.5 dB of SNR improvement. The gated update I use now is within 0.5 dB of the ideal case.

| Test signal | SNR before | SNR after |
|---|---|---|
| Speech-like signal + white noise | 5.0 dB | 10.7 dB |
| Speech-like signal + pink noise | 5.0 dB | 9.7 dB |

On the VoiceBank+DEMAND test set of real speech, the same filter improves PESQ from 1.97 to
2.43, which I measured as the baseline for the neural denoising project.

![Noise reduction spectrograms](docs/images/noise_reduction_spectrogram.png)

## Echo cancellation

In a call, the voice of the far-end person comes out of the loudspeaker, travels through the
room and is picked up again by the microphone. Without echo cancellation, the far-end person
hears their own voice delayed.

The microphone signal is the far-end signal filtered by the room's impulse response, plus the
voice of the person in the room. An adaptive FIR filter learns that impulse response from the
far-end signal and subtracts its echo estimate from the microphone signal. What is left (the
error signal) is sent to the far end, and it is also used to update the filter.

I use the NLMS algorithm (normalised least mean squares). The update step is divided by the
energy of the far-end signal in the filter window, so the speed of convergence doesn't depend
on how loud the far-end is. This energy is updated incrementally, adding the newest sample and
removing the oldest, so it costs a constant amount per sample.

The hard part is double-talk, when both people talk at the same time. The error signal then
contains the near-end voice, and adapting on it would make the filter drift away from the room
response. So adaptation has to be stopped, while the current filter keeps cancelling. I use
two detectors:

- **Geigel detector.** If the microphone sample is louder than half of the recent far-end peak,
  it can't be echo alone. This is fast, but only catches near-end speech that is louder than
  the echo.
- **Error-energy detector.** The canceller keeps a running estimate of how much echo it
  removes. If the error becomes much larger than expected and the microphone is also louder
  than the echo estimate, someone in the room is talking.

The second condition of the error detector came from a problem I found in the plots. When the
far-end signal contains frequencies the filter hasn't learned yet, the error also jumps, and
the detector wrongly stopped the adaptation exactly when it was needed. Checking the microphone
level against the echo estimate separates the two cases. It reduced false detections from 31 %
to 10 % of the far-end-only time and increased the average echo reduction from 23 to 27 dB.

| Test | Result |
|---|---|
| Echo reduction (ERLE), far-end only | 27 dB on average, 20 dB reached after 0.9 s |
| Double-talk: near-end voice to echo ratio | 9.6 dB before, 15.9 dB after |
| CPU load, 1024 taps at 16 kHz, 64-sample blocks | about 1 % of one core |

![Echo cancellation](docs/images/echo_cancellation.png)

## Testing

The library has 38 unit tests in 8 test programs, run with CTest. They check the FFT against a
direct DFT, filter responses at known frequencies, perfect STFT reconstruction, block-size
independence, noise reduction and echo cancellation performance, and the WAV reader. CI builds
and tests on Linux, macOS and Windows, plus a build with AddressSanitizer and UBSan to catch
memory errors.

The results above come from `rtdsp_demo`, which generates the test signals with fixed random
seeds so every run gives the same numbers. The full report is in
[docs/results.md](docs/results.md), and example audio files are in [docs/audio](docs/audio).

## Building and running

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel
ctest --test-dir build --output-on-failure

./build/rtdsp_denoise noisy.wav denoised.wav
./build/rtdsp_aec far_end.wav microphone.wav output.wav
./build/rtdsp_filter --type notch --freq 50 --q 30 input.wav output.wav
./build/rtdsp_demo results
```

Each tool prints the time per block and the CPU load.

## Limitations

- Most tests use synthetic signals and simulated rooms. They are reproducible, but don't
  replace real recordings.
- The echo canceller works in the time domain, so its cost grows with the filter length. For
  long echo tails or 48 kHz, a frequency-domain adaptive filter would be much cheaper.
- There is no residual echo suppressor after the linear filter, so some echo remains at the
  start of double-talk.
- Everything is floating point. A fixed-point version would be needed for many DSP and
  embedded targets.

## References

- R. Bristow-Johnson, Cookbook formulae for audio EQ biquad filter coefficients
- Y. Ephraim and D. Malah, Speech enhancement using a minimum mean-square error short-time
  spectral amplitude estimator, IEEE Trans. ASSP, 1984
- S. Haykin, Adaptive Filter Theory
- A. V. Oppenheim and R. W. Schafer, Discrete-Time Signal Processing
