#pragma once

#include <complex>
#include <cstddef>
#include <vector>

namespace rtdsp {

// Iterative radix-2 FFT for power-of-two sizes.
// Twiddle factors and the bit-reversal table are computed once in the constructor,
// so forward()/inverse() don't allocate and are safe to call from an audio callback.
class FFT {
public:
    explicit FFT(std::size_t size);

    std::size_t size() const { return n_; }

    // In-place transforms. inverse() includes the 1/N scaling, so inverse(forward(x)) == x.
    void forward(std::complex<float>* data) const;
    void inverse(std::complex<float>* data) const;

    static bool isPowerOfTwo(std::size_t n) { return n != 0 && (n & (n - 1)) == 0; }

private:
    void transform(std::complex<float>* data, bool inverse) const;

    std::size_t n_;
    std::vector<std::size_t> bitrev_;
    std::vector<std::complex<float>> twiddle_;
};

} // namespace rtdsp
