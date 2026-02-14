#pragma once

#include <cstdint>
#include <mutex>
#include <vector>

namespace projectmorse::dsp {

class WaterfallModel {
public:
    WaterfallModel(int width, int height);

    int width() const { return width_; }
    int height() const { return height_; }

    void setRange(float min_db, float max_db);
    void pushRow(const std::vector<float>& row_db);
    bool copyRgb(std::vector<uint8_t>& out_rgb) const;

private:
    static void colorMap(uint8_t v, uint8_t& r, uint8_t& g, uint8_t& b);
    uint8_t toIntensity(float db) const;

    int width_;
    int height_;
    float min_db_ = -110.0f;
    float max_db_ = -20.0f;

    mutable std::mutex mutex_;
    std::vector<uint8_t> intensities_;
};

}  // namespace projectmorse::dsp
