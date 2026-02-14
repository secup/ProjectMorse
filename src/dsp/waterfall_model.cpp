#include "projectmorse/dsp/waterfall_model.hpp"

#include <algorithm>
#include <cstring>

namespace projectmorse::dsp {

WaterfallModel::WaterfallModel(int width, int height)
    : width_(width),
      height_(height),
      intensities_(static_cast<size_t>(width * height), 0) {}

void WaterfallModel::setRange(float min_db, float max_db) {
    std::lock_guard<std::mutex> lock(mutex_);
    min_db_ = min_db;
    max_db_ = std::max(min_db + 1.0f, max_db);
}

void WaterfallModel::pushRow(const std::vector<float>& row_db) {
    if (static_cast<int>(row_db.size()) != width_) {
        return;
    }

    std::lock_guard<std::mutex> lock(mutex_);

    const size_t row_bytes = static_cast<size_t>(width_);
    if (height_ > 1) {
        std::memmove(intensities_.data() + row_bytes,
                     intensities_.data(),
                     row_bytes * static_cast<size_t>(height_ - 1));
    }

    for (int x = 0; x < width_; ++x) {
        intensities_[static_cast<size_t>(x)] = toIntensity(row_db[static_cast<size_t>(x)]);
    }
}

bool WaterfallModel::copyRgb(std::vector<uint8_t>& out_rgb) const {
    std::lock_guard<std::mutex> lock(mutex_);
    if (intensities_.empty()) {
        return false;
    }

    out_rgb.resize(static_cast<size_t>(width_ * height_ * 3));
    for (int y = 0; y < height_; ++y) {
        for (int x = 0; x < width_; ++x) {
            const uint8_t v = intensities_[static_cast<size_t>(y * width_ + x)];
            uint8_t r = 0;
            uint8_t g = 0;
            uint8_t b = 0;
            colorMap(v, r, g, b);

            const size_t out_idx = static_cast<size_t>((y * width_ + x) * 3);
            out_rgb[out_idx + 0] = r;
            out_rgb[out_idx + 1] = g;
            out_rgb[out_idx + 2] = b;
        }
    }

    return true;
}

uint8_t WaterfallModel::toIntensity(float db) const {
    const float t = (db - min_db_) / (max_db_ - min_db_);
    const float clamped = std::clamp(t, 0.0f, 1.0f);
    return static_cast<uint8_t>(clamped * 255.0f);
}

void WaterfallModel::colorMap(uint8_t v, uint8_t& r, uint8_t& g, uint8_t& b) {
    const float x = static_cast<float>(v) / 255.0f;
    if (x < 0.25f) {
        r = 0;
        g = static_cast<uint8_t>(x * 4.0f * 120.0f);
        b = static_cast<uint8_t>(80.0f + x * 4.0f * 175.0f);
    } else if (x < 0.5f) {
        const float t = (x - 0.25f) * 4.0f;
        r = static_cast<uint8_t>(t * 80.0f);
        g = static_cast<uint8_t>(120.0f + t * 100.0f);
        b = static_cast<uint8_t>(255.0f - t * 140.0f);
    } else if (x < 0.75f) {
        const float t = (x - 0.5f) * 4.0f;
        r = static_cast<uint8_t>(80.0f + t * 140.0f);
        g = static_cast<uint8_t>(220.0f - t * 110.0f);
        b = static_cast<uint8_t>(115.0f - t * 90.0f);
    } else {
        const float t = (x - 0.75f) * 4.0f;
        r = 220;
        g = static_cast<uint8_t>(110.0f - t * 80.0f);
        b = static_cast<uint8_t>(25.0f + t * 30.0f);
    }
}

}  // namespace projectmorse::dsp
