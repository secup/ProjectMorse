#include "projectmorse/dsp/waterfall_model.hpp"

#include <algorithm>
#include <cmath>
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
    const float gamma = std::pow(clamped, 2.0f);
    const float compressed = gamma / (gamma + 0.14f);
    const float scaled = std::clamp((compressed - 0.03f) / 0.86f, 0.0f, 1.0f);
    return static_cast<uint8_t>(scaled * 255.0f);
}

void WaterfallModel::colorMap(uint8_t v, uint8_t& r, uint8_t& g, uint8_t& b) {
    const float x = static_cast<float>(v) / 255.0f;
    if (x < 0.55f) {
        const float t = x / 0.55f;
        r = static_cast<uint8_t>(2.0f + t * 10.0f);
        g = static_cast<uint8_t>(10.0f + t * 162.0f);
        b = static_cast<uint8_t>(24.0f + t * 184.0f);
    } else if (x < 0.85f) {
        const float t = (x - 0.55f) / 0.30f;
        r = static_cast<uint8_t>(12.0f + t * 64.0f);
        g = static_cast<uint8_t>(172.0f + t * 72.0f);
        b = static_cast<uint8_t>(208.0f + t * 32.0f);
    } else {
        const float t = (x - 0.85f) / 0.15f;
        r = static_cast<uint8_t>(52.0f + t * 68.0f);
        g = static_cast<uint8_t>(228.0f + t * 24.0f);
        b = static_cast<uint8_t>(236.0f + t * 19.0f);
    }
}

}  // namespace projectmorse::dsp
