#pragma once

// Small helpers shared by the command-line tools: option parsing and printing timing results.

#include <cstdio>
#include <cstdlib>
#include <map>
#include <stdexcept>
#include <string>
#include <vector>

#include "rtdsp/block_runner.hpp"

namespace cli {

// Splits argv into "--key value" options and positional arguments.
struct Args {
    std::map<std::string, std::string> options;
    std::vector<std::string> positional;

    Args(int argc, char** argv) {
        for (int i = 1; i < argc; ++i) {
            std::string a = argv[i];
            if (a.rfind("--", 0) == 0) {
                if (a == "--help" || a == "-h") {
                    options["help"] = "1";
                } else if (i + 1 < argc) {
                    options[a.substr(2)] = argv[++i];
                } else {
                    throw std::runtime_error("missing value for " + a);
                }
            } else {
                positional.push_back(a);
            }
        }
    }

    bool has(const std::string& k) const { return options.count(k) != 0; }
    std::string get(const std::string& k, const std::string& def) const {
        auto it = options.find(k);
        return it == options.end() ? def : it->second;
    }
    double num(const std::string& k, double def) const {
        auto it = options.find(k);
        return it == options.end() ? def : std::stod(it->second);
    }
};

inline void printTiming(const rtdsp::TimingStats& s, double sampleRate) {
    std::printf("block size     : %zu samples (%.2f ms at %.0f Hz)\n", s.blockSize, s.deadlineUs / 1000.0, sampleRate);
    std::printf("blocks         : %zu\n", s.blocks);
    std::printf("mean per block : %.2f us\n", s.meanUs);
    std::printf("max per block  : %.2f us\n", s.maxUs);
    std::printf("real-time load : %.2f %% of one core\n", 100.0 * s.realTimeFactor());
    std::printf("deadline misses: %zu\n", s.overruns);
}

} // namespace cli
