#pragma once

#include <cstddef>
#include <vector>

namespace rtdsp {

float rms(const std::vector<float>& x);
double toDb(double powerRatio);

// SNR of an estimate against a clean reference: 10*log10(sum ref^2 / sum (ref - est)^2).
// offset shifts the estimate by that many samples, to compensate a processor's latency.
double snrDb(const std::vector<float>& reference, const std::vector<float>& estimate, std::size_t offset = 0);

// Segmental SNR: mean of per-frame SNRs, clamped to [-10, 35] dB as is usual.
// Closer to perceived quality than plain SNR, because quiet segments count as much as loud ones.
double segmentalSnrDb(const std::vector<float>& reference, const std::vector<float>& estimate,
                      std::size_t frame, std::size_t offset = 0);

// Echo return loss enhancement per window: 10*log10(power of the echo / power of the residual).
// How many dB of echo the canceller removed.
std::vector<double> erleCurve(const std::vector<float>& echo, const std::vector<float>& residual, std::size_t window);

} // namespace rtdsp
