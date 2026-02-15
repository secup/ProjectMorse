#include "projectmorse/dsp/fft_engine.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace projectmorse::dsp {

namespace {

constexpr float kPi = 3.14159265358979323846f;

bool isPowerOfTwo(size_t n) {
    return n > 0 && (n & (n - 1)) == 0;
}

}  // namespace

FftEngine::FftEngine(size_t fft_size)
    : fft_size_(fft_size),
      window_(fft_size),
      buffer_(fft_size) {
    if (!isPowerOfTwo(fft_size_)) {
        throw std::runtime_error("FftEngine size must be a power of two");
    }

    for (size_t i = 0; i < fft_size_; ++i) {
        window_[i] = 0.5f - 0.5f * std::cos((2.0f * kPi * static_cast<float>(i)) /
                                            static_cast<float>(fft_size_ - 1));
    }
}

void FftEngine::computeMagnitudeDb(const float* time_domain, std::vector<float>& out_db) {
    for (size_t i = 0; i < fft_size_; ++i) {
        buffer_[i] = std::complex<float>(time_domain[i] * window_[i], 0.0f);
    }

    for (size_t i = 1, j = 0; i < fft_size_; ++i) {
        size_t bit = fft_size_ >> 1;
        while ((j & bit) != 0) {
            j ^= bit;
            bit >>= 1;
        }
        j ^= bit;
        if (i < j) {
            std::swap(buffer_[i], buffer_[j]);
        }
    }

    for (size_t len = 2; len <= fft_size_; len <<= 1) {
        const float angle = -2.0f * kPi / static_cast<float>(len);
        const std::complex<float> wlen(std::cos(angle), std::sin(angle));
        for (size_t i = 0; i < fft_size_; i += len) {
            std::complex<float> w(1.0f, 0.0f);
            for (size_t j = 0; j < len / 2; ++j) {
                const std::complex<float> u = buffer_[i + j];
                const std::complex<float> v = buffer_[i + j + (len / 2)] * w;
                buffer_[i + j] = u + v;
                buffer_[i + j + (len / 2)] = u - v;
                w *= wlen;
            }
        }
    }

    const size_t bins = (fft_size_ / 2) + 1;
    out_db.resize(bins);

    const float scale = 1.0f / static_cast<float>(fft_size_);
    for (size_t i = 0; i < bins; ++i) {
        const float mag = std::abs(buffer_[i]) * scale;
        out_db[i] = 20.0f * std::log10(std::max(mag, 1.0e-9f));
    }
}

void FftEngine::computeMagnitudeDbRaw(const float* windowed, std::vector<float>& out_db) {
    for (size_t i = 0; i < fft_size_; ++i) {
        buffer_[i] = std::complex<float>(windowed[i], 0.0f);
    }

    for (size_t i = 1, j = 0; i < fft_size_; ++i) {
        size_t bit = fft_size_ >> 1;
        while ((j & bit) != 0) {
            j ^= bit;
            bit >>= 1;
        }
        j ^= bit;
        if (i < j) {
            std::swap(buffer_[i], buffer_[j]);
        }
    }

    for (size_t len = 2; len <= fft_size_; len <<= 1) {
        const float angle = -2.0f * kPi / static_cast<float>(len);
        const std::complex<float> wlen(std::cos(angle), std::sin(angle));
        for (size_t i = 0; i < fft_size_; i += len) {
            std::complex<float> w(1.0f, 0.0f);
            for (size_t j = 0; j < len / 2; ++j) {
                const std::complex<float> u = buffer_[i + j];
                const std::complex<float> v = buffer_[i + j + (len / 2)] * w;
                buffer_[i + j] = u + v;
                buffer_[i + j + (len / 2)] = u - v;
                w *= wlen;
            }
        }
    }

    const size_t bins = (fft_size_ / 2) + 1;
    out_db.resize(bins);

    const float scale = 1.0f / static_cast<float>(fft_size_);
    for (size_t i = 0; i < bins; ++i) {
        const float mag = std::abs(buffer_[i]) * scale;
        out_db[i] = 20.0f * std::log10(std::max(mag, 1.0e-9f));
    }
}

}  // namespace projectmorse::dsp
