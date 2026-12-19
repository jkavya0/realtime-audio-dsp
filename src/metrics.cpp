#include "rtdsp/metrics.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace rtdsp {

namespace {
constexpr double kEps = 1e-20;
}

float rms(const std::vector<float>& x) {
    if (x.empty()) return 0.0f;
    double s = 0.0;
    for (float v : x) s += static_cast<double>(v) * v;
    return static_cast<float>(std::sqrt(s / static_cast<double>(x.size())));
}

double toDb(double powerRatio) { return 10.0 * std::log10(std::max(powerRatio, kEps)); }

double snrDb(const std::vector<float>& ref, const std::vector<float>& est, std::size_t offset) {
    double sig = 0.0, err = 0.0;
    for (std::size_t i = 0; i < ref.size() && i + offset < est.size(); ++i) {
        double d = static_cast<double>(ref[i]) - est[i + offset];
        sig += static_cast<double>(ref[i]) * ref[i];
        err += d * d;
    }
    return toDb(sig / std::max(err, kEps));
}

double segmentalSnrDb(const std::vector<float>& ref, const std::vector<float>& est, std::size_t frame,
                      std::size_t offset) {
    double total = 0.0;
    std::size_t count = 0;
    for (std::size_t start = 0; start + frame <= ref.size() && start + frame + offset <= est.size(); start += frame) {
        double sig = 0.0, err = 0.0;
        for (std::size_t i = start; i < start + frame; ++i) {
            double d = static_cast<double>(ref[i]) - est[i + offset];
            sig += static_cast<double>(ref[i]) * ref[i];
            err += d * d;
        }
        if (sig < 1e-10) continue;  // skip silent frames; their SNR isn't meaningful
        total += std::clamp(toDb(sig / std::max(err, kEps)), -10.0, 35.0);
        ++count;
    }
    return count ? total / static_cast<double>(count) : std::numeric_limits<double>::quiet_NaN();
}

std::vector<double> erleCurve(const std::vector<float>& echo, const std::vector<float>& residual, std::size_t window) {
    std::vector<double> out;
    const std::size_t n = std::min(echo.size(), residual.size());
    for (std::size_t start = 0; start + window <= n; start += window) {
        double pe = 0.0, pr = 0.0;
        for (std::size_t i = start; i < start + window; ++i) {
            pe += static_cast<double>(echo[i]) * echo[i];
            pr += static_cast<double>(residual[i]) * residual[i];
        }
        out.push_back(pe > 1e-12 ? toDb(pe / std::max(pr, kEps)) : std::numeric_limits<double>::quiet_NaN());
    }
    return out;
}

} // namespace rtdsp
