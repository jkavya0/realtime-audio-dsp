#include "rtdsp/fft.hpp"

#include <cmath>
#include <stdexcept>
#include <utility>

namespace rtdsp {

FFT::FFT(std::size_t size) : n_(size), bitrev_(size), twiddle_(size / 2) {
    if (!isPowerOfTwo(size)) throw std::invalid_argument("FFT size must be a power of two");

    std::size_t bits = 0;
    while ((std::size_t(1) << bits) < n_) ++bits;

    // The iterative algorithm works on the input in bit-reversed order, so that the
    // butterflies can combine neighbouring blocks in place.
    for (std::size_t i = 0; i < n_; ++i) {
        std::size_t r = 0;
        for (std::size_t b = 0; b < bits; ++b)
            if (i & (std::size_t(1) << b)) r |= std::size_t(1) << (bits - 1 - b);
        bitrev_[i] = r;
    }

    // Twiddles are computed in double precision to keep rounding error low for large sizes.
    const double pi = std::acos(-1.0);
    for (std::size_t k = 0; k < n_ / 2; ++k) {
        double a = -2.0 * pi * static_cast<double>(k) / static_cast<double>(n_);
        twiddle_[k] = {static_cast<float>(std::cos(a)), static_cast<float>(std::sin(a))};
    }
}

void FFT::forward(std::complex<float>* data) const { transform(data, false); }

void FFT::inverse(std::complex<float>* data) const {
    transform(data, true);
    const float scale = 1.0f / static_cast<float>(n_);
    for (std::size_t i = 0; i < n_; ++i) data[i] *= scale;
}

void FFT::transform(std::complex<float>* data, bool inverse) const {
    for (std::size_t i = 0; i < n_; ++i)
        if (i < bitrev_[i]) std::swap(data[i], data[bitrev_[i]]);

    // Each stage merges pairs of DFTs of length half into DFTs of length len.
    // The inverse uses the conjugate twiddles.
    for (std::size_t len = 2; len <= n_; len <<= 1) {
        const std::size_t half = len / 2;
        const std::size_t step = n_ / len;
        for (std::size_t start = 0; start < n_; start += len) {
            for (std::size_t k = 0; k < half; ++k) {
                std::complex<float> w = twiddle_[k * step];
                if (inverse) w = std::conj(w);
                std::complex<float> a = data[start + k];
                std::complex<float> b = data[start + k + half] * w;
                data[start + k] = a + b;
                data[start + k + half] = a - b;
            }
        }
    }
}

} // namespace rtdsp
