#pragma once

#include <cstdint>
#include <vector>

namespace rtdsp {

// Test signal generators. Everything is deterministic (fixed seeds), so tests and
// the demo produce the same numbers on every machine.

std::vector<float> sine(double freq, double fs, std::size_t n, float amplitude = 0.5f);

// Logarithmic sweep from f0 to f1, useful for looking at a filter's response by ear or in a spectrogram.
std::vector<float> logSweep(double f0, double f1, double fs, std::size_t n, float amplitude = 0.5f);

std::vector<float> whiteNoise(std::size_t n, float rms, std::uint32_t seed = 1);

// Pink (1/f) noise with Paul Kellet's filter. Its spectrum is closer to real background
// noise (fans, traffic) than white noise is.
std::vector<float> pinkNoise(std::size_t n, float rms, std::uint32_t seed = 2);

// Synthetic speech-like signal: a harmonic source with a slowly gliding pitch, shaped by
// three formant resonances and switched on and off in syllable-length bursts with pauses.
// It's no substitute for real speech, but it has the properties that matter for testing
// noise reduction and echo cancellation: harmonics, formants, and on/off structure.
std::vector<float> speechLike(double fs, std::size_t n, std::uint32_t seed = 3, double basePitch = 140.0);

// Simple room impulse response: a direct path after delaySamples, then an exponentially
// decaying noise tail with the given RT60 (time for the reverb to fall by 60 dB).
std::vector<float> roomImpulseResponse(double fs, std::size_t length, std::size_t delaySamples,
                                       double rt60Seconds, float directGain, std::uint32_t seed = 4);

// Full linear convolution of x with h, truncated to the length of x.
std::vector<float> convolve(const std::vector<float>& x, const std::vector<float>& h);

// Scales noise so that 10*log10(P_signal / P_noise) equals snrDb, then returns signal + noise.
std::vector<float> mixAtSnr(const std::vector<float>& signal, const std::vector<float>& noise, double snrDb);

} // namespace rtdsp
