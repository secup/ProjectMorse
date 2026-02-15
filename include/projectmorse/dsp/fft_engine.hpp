#pragma once

#include <complex>
#include <cstddef>
#include <vector>

namespace projectmorse::dsp {

class FftEngine {
public:
    explicit FftEngine(size_t fft_size);

    size_t size() const { return fft_size_; }

    void computeMagnitudeDb(const float* time_domain, std::vector<float>& out_db);
    // Like computeMagnitudeDb but input is already windowed/zero-padded.
    void computeMagnitudeDbRaw(const float* windowed, std::vector<float>& out_db);

private:
    size_t fft_size_;
    std::vector<float> window_;
    std::vector<std::complex<float>> buffer_;
};

}  // namespace projectmorse::dsp
