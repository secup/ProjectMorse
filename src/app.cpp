#include "projectmorse/core/app.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <string>
#include <utility>

namespace projectmorse::core {

namespace {

constexpr float kTrackMatchHz = 20.0f;
constexpr int kTrackMaxMissedFrames = 260;
constexpr float kPeakThresholdDb = 8.0f;
constexpr size_t kPeakCap = 64;

constexpr int kHeaderHeight = 60;
constexpr int kOuterPad = 20;
constexpr int kSectionGap = 20;
constexpr int kPreferredPanelWidth = 420;
constexpr int kMinPanelWidth = 220;
constexpr int kMinWaterfallWidth = 360;
constexpr int kMinSectionHeight = 90;

constexpr uint32_t kUiFpsDelayMs = 16;

}  // namespace

App::App()
    : App(Settings{}) {}

App::App(Settings settings)
    : settings_(std::move(settings)),
      audio_ring_(static_cast<size_t>(cfg_.sample_rate * 20)),
      fft_engine_(static_cast<size_t>(cfg_.fft_size)) {
    const float bin_hz = static_cast<float>(cfg_.sample_rate) / static_cast<float>(cfg_.fft_size);
    fft_start_bin_ = std::max(0, static_cast<int>(std::ceil(cfg_.passband_low_hz / bin_hz)));
    fft_end_bin_ = std::max(fft_start_bin_ + 1,
                            static_cast<int>(std::floor(cfg_.passband_high_hz / bin_hz)));

    const int nyquist_bin = (cfg_.fft_size / 2);
    fft_end_bin_ = std::min(fft_end_bin_, nyquist_bin);

    waterfall_width_ = std::max(8, fft_end_bin_ - fft_start_bin_ + 1);
    waterfall_model_ = std::make_unique<dsp::WaterfallModel>(waterfall_width_, cfg_.waterfall_height);
    waterfall_model_->setRange(-120.0f, -20.0f);
}

App::~App() {
    shutdown();
}

bool App::init() {
    if (!initSdl()) {
        return false;
    }

    if (!initTexture()) {
        return false;
    }

    initDecoderPool();

    if (settings_.force_demo_input) {
        using_demo_input_ = true;
        active_input_label_ = "DEMO";
        startDemoThread();
    } else if (!initAudioInput()) {
        using_demo_input_ = true;
        active_input_label_ = "DEMO";
        startDemoThread();
    }

    startDspThread();
    running_.store(true);
    return true;
}

int App::run() {
    if (!running_.load()) {
        return 1;
    }

    while (running_.load()) {
        SDL_Event ev;
        while (SDL_PollEvent(&ev) == 1) {
            if (ev.type == SDL_QUIT) {
                running_.store(false);
            } else if (ev.type == SDL_KEYDOWN && ev.key.keysym.sym == SDLK_ESCAPE) {
                running_.store(false);
            }
        }

        drainDecodeUpdates();
        pruneOldTrackDisplays(SDL_GetTicks());
        render();

        SDL_Delay(kUiFpsDelayMs);
    }

    shutdown();
    return 0;
}

bool App::initSdl() {
    if (SDL_Init(SDL_INIT_VIDEO | SDL_INIT_AUDIO | SDL_INIT_EVENTS) != 0) {
        std::fprintf(stderr, "SDL init failed: %s\n", SDL_GetError());
        return false;
    }

    window_ = SDL_CreateWindow("ProjectMorse - Multi-Threaded CW Decoder",
                               SDL_WINDOWPOS_CENTERED,
                               SDL_WINDOWPOS_CENTERED,
                               cfg_.window_width,
                               cfg_.window_height,
                               SDL_WINDOW_SHOWN | SDL_WINDOW_RESIZABLE);
    if (!window_) {
        std::fprintf(stderr, "SDL window creation failed: %s\n", SDL_GetError());
        return false;
    }

    renderer_ = SDL_CreateRenderer(window_, -1,
                                   SDL_RENDERER_ACCELERATED | SDL_RENDERER_PRESENTVSYNC);
    if (!renderer_) {
        renderer_ = SDL_CreateRenderer(window_, -1, SDL_RENDERER_SOFTWARE);
    }

    if (!renderer_) {
        std::fprintf(stderr, "SDL renderer creation failed: %s\n", SDL_GetError());
        return false;
    }

    return true;
}

bool App::initTexture() {
    waterfall_texture_ = SDL_CreateTexture(renderer_,
                                           SDL_PIXELFORMAT_RGB24,
                                           SDL_TEXTUREACCESS_STREAMING,
                                           waterfall_width_,
                                           cfg_.waterfall_height);
    if (!waterfall_texture_) {
        std::fprintf(stderr, "Waterfall texture creation failed: %s\n", SDL_GetError());
        return false;
    }
    return true;
}

bool App::initAudioInput() {
    audio::AudioCapture::Config audio_cfg;
    audio_cfg.sample_rate = cfg_.sample_rate;
    audio_cfg.channels = 1;
    audio_cfg.frames_per_buffer = cfg_.hop_size;

    if (!settings_.input_device.empty()) {
        audio_cfg.input_device = settings_.input_device;
    } else if (settings_.input_device_index >= 0) {
        const auto devices = audio::AudioCapture::listInputDevices();
        if (static_cast<size_t>(settings_.input_device_index) >= devices.size()) {
            std::fprintf(stderr,
                         "Requested input device index %d is out of range. Available devices: %zu\n",
                         settings_.input_device_index,
                         devices.size());
            return false;
        }
        audio_cfg.input_device = devices[static_cast<size_t>(settings_.input_device_index)];
    }

    active_input_label_ = audio_cfg.input_device.empty() ? "DEFAULT" : audio_cfg.input_device;

    const bool started = audio_capture_.start(audio_cfg,
                                              [this](const float* samples, size_t count) {
                                                  audioSamplesCallback(samples, count);
                                              });
    if (!started) {
        const std::string target = audio_cfg.input_device.empty()
                                       ? "default input device"
                                       : ("input device \"" + audio_cfg.input_device + "\"");
        std::fprintf(stderr,
                     "Audio capture unavailable on %s (%s), switching to demo signal source.\n",
                     target.c_str(),
                     audio_capture_.lastError().c_str());
        return false;
    }

    return true;
}

void App::initDecoderPool() {
    size_t workers = std::thread::hardware_concurrency();
    if (workers == 0) {
        workers = 4;
    }
    workers = std::clamp(workers, static_cast<size_t>(2), static_cast<size_t>(12));

    decoder_pool_.start(workers, [this](const decoder::DecodeUpdate& update) {
        decode_updates_.push(update);
    });
}

void App::shutdown() {
    running_.store(false);

    stopDspThread();
    stopDemoThread();
    audio_capture_.stop();
    decoder_pool_.stop();

    if (waterfall_texture_) {
        SDL_DestroyTexture(waterfall_texture_);
        waterfall_texture_ = nullptr;
    }
    if (renderer_) {
        SDL_DestroyRenderer(renderer_);
        renderer_ = nullptr;
    }
    if (window_) {
        SDL_DestroyWindow(window_);
        window_ = nullptr;
    }

    SDL_Quit();
}

void App::audioSamplesCallback(const float* samples, size_t count) {
    if (!samples || count == 0) {
        return;
    }

    const size_t pushed = audio_ring_.push(samples, count);
    if (pushed < count) {
        dropped_input_samples_.fetch_add(count - pushed);
    }
}

void App::startDspThread() {
    if (dsp_running_.load()) {
        return;
    }
    dsp_running_.store(true);
    dsp_thread_ = std::thread(&App::dspLoop, this);
}

void App::stopDspThread() {
    if (!dsp_running_.load()) {
        return;
    }
    dsp_running_.store(false);
    if (dsp_thread_.joinable()) {
        dsp_thread_.join();
    }
}

void App::dspLoop() {
    std::vector<float> input_chunk(static_cast<size_t>(cfg_.hop_size * 4), 0.0f);
    std::vector<float> pending;
    pending.reserve(static_cast<size_t>(cfg_.fft_size * 4));

    std::vector<float> spectrum_db;
    std::vector<float> band_row(static_cast<size_t>(waterfall_width_), -120.0f);

    std::vector<DspTrack> tracks;
    tracks.reserve(static_cast<size_t>(cfg_.max_tracks));
    int next_track_id = 1;

    uint64_t frame_index = 0;

    while (dsp_running_.load()) {
        const size_t popped = audio_ring_.pop(input_chunk.data(), input_chunk.size());
        if (popped == 0) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
            continue;
        }

        pending.insert(pending.end(), input_chunk.begin(), input_chunk.begin() + static_cast<std::ptrdiff_t>(popped));

        while (pending.size() >= static_cast<size_t>(cfg_.fft_size)) {
            fft_engine_.computeMagnitudeDb(pending.data(), spectrum_db);

            for (int i = fft_start_bin_; i <= fft_end_bin_; ++i) {
                const int out_idx = i - fft_start_bin_;
                band_row[static_cast<size_t>(out_idx)] = spectrum_db[static_cast<size_t>(i)];
            }
            if (waterfall_model_) {
                waterfall_model_->pushRow(band_row);
            }

            const float noise_floor_db = estimateNoiseFloor(band_row);
            const auto peaks = detectPeaks(band_row, noise_floor_db);
            auto observations = updateTrackers(peaks, noise_floor_db, frame_index, tracks, next_track_id);
            decoder_pool_.submit(observations);

            ++frame_index;

            pending.erase(pending.begin(), pending.begin() + static_cast<std::ptrdiff_t>(cfg_.hop_size));
        }
    }
}

void App::startDemoThread() {
    if (demo_running_.load()) {
        return;
    }

    demo_running_.store(true);
    demo_thread_ = std::thread(&App::demoLoop, this);
}

void App::stopDemoThread() {
    if (!demo_running_.load()) {
        return;
    }
    demo_running_.store(false);
    if (demo_thread_.joinable()) {
        demo_thread_.join();
    }
}

void App::demoLoop() {
    constexpr float kPi = 3.14159265358979323846f;

    std::vector<float> chunk(static_cast<size_t>(cfg_.hop_size), 0.0f);

    float phase_a = 0.0f;
    float phase_b = 0.0f;
    float phase_c = 0.0f;

    int frame = 0;

    while (demo_running_.load()) {
        const bool key_a = ((frame / 8) % 2) == 0;
        const bool key_b = ((frame / 20) % 4) < 3;
        const bool key_c = ((frame / 12) % 5) != 4;

        for (int i = 0; i < cfg_.hop_size; ++i) {
            float s = 0.0f;
            if (key_a) {
                s += 0.24f * std::sin(phase_a);
            }
            if (key_b) {
                s += 0.20f * std::sin(phase_b);
            }
            if (key_c) {
                s += 0.16f * std::sin(phase_c);
            }

            s += 0.01f * std::sin(phase_a * 0.21f + 0.7f);
            chunk[static_cast<size_t>(i)] = s;

            phase_a += (2.0f * kPi * 620.0f) / static_cast<float>(cfg_.sample_rate);
            phase_b += (2.0f * kPi * 980.0f) / static_cast<float>(cfg_.sample_rate);
            phase_c += (2.0f * kPi * 1530.0f) / static_cast<float>(cfg_.sample_rate);

            if (phase_a > 2.0f * kPi) phase_a -= 2.0f * kPi;
            if (phase_b > 2.0f * kPi) phase_b -= 2.0f * kPi;
            if (phase_c > 2.0f * kPi) phase_c -= 2.0f * kPi;
        }

        audioSamplesCallback(chunk.data(), chunk.size());
        ++frame;
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
}

float App::estimateNoiseFloor(const std::vector<float>& row_db) const {
    if (row_db.empty()) {
        return -120.0f;
    }

    std::vector<float> scratch = row_db;
    const size_t mid = scratch.size() / 2;
    std::nth_element(scratch.begin(),
                     scratch.begin() + static_cast<std::ptrdiff_t>(mid),
                     scratch.end());
    return scratch[mid];
}

std::vector<App::Peak> App::detectPeaks(const std::vector<float>& row_db, float noise_floor_db) const {
    std::vector<Peak> peaks;
    if (row_db.size() < 3) {
        return peaks;
    }

    const float bin_hz = static_cast<float>(cfg_.sample_rate) / static_cast<float>(cfg_.fft_size);

    for (size_t i = 1; i + 1 < row_db.size(); ++i) {
        const float v = row_db[i];
        if (v < noise_floor_db + kPeakThresholdDb) {
            continue;
        }
        if (v < row_db[i - 1] || v < row_db[i + 1]) {
            continue;
        }

        Peak peak;
        const int fft_bin = fft_start_bin_ + static_cast<int>(i);
        peak.freq_hz = static_cast<float>(fft_bin) * bin_hz;
        peak.snr_db = v - noise_floor_db;
        peaks.push_back(peak);
    }

    std::sort(peaks.begin(), peaks.end(), [](const Peak& a, const Peak& b) {
        return a.snr_db > b.snr_db;
    });

    if (peaks.size() > kPeakCap) {
        peaks.resize(kPeakCap);
    }

    return peaks;
}

std::vector<decoder::CarrierObservation> App::updateTrackers(const std::vector<Peak>& peaks,
                                                             float noise_floor_db,
                                                             uint64_t frame_index,
                                                             std::vector<DspTrack>& tracks,
                                                             int& next_track_id) const {
    for (auto& track : tracks) {
        track.seen = false;
    }

    std::vector<decoder::CarrierObservation> out;
    out.reserve(peaks.size() + tracks.size());

    for (const auto& peak : peaks) {
        int best_idx = -1;
        float best_diff = kTrackMatchHz;

        for (size_t i = 0; i < tracks.size(); ++i) {
            if (tracks[i].seen) {
                continue;
            }
            const float diff = std::fabs(tracks[i].freq_hz - peak.freq_hz);
            if (diff < best_diff) {
                best_diff = diff;
                best_idx = static_cast<int>(i);
            }
        }

        if (best_idx >= 0) {
            auto& t = tracks[static_cast<size_t>(best_idx)];
            t.seen = true;
            t.missed_frames = 0;
            t.freq_hz = 0.85f * t.freq_hz + 0.15f * peak.freq_hz;
            t.snr_db = peak.snr_db;

            out.push_back({t.id, t.freq_hz, t.snr_db, frame_index});
        } else if (static_cast<int>(tracks.size()) < cfg_.max_tracks) {
            DspTrack t;
            t.id = next_track_id++;
            t.freq_hz = peak.freq_hz;
            t.snr_db = peak.snr_db;
            t.seen = true;
            t.missed_frames = 0;
            tracks.push_back(t);

            out.push_back({t.id, t.freq_hz, t.snr_db, frame_index});
        }
    }

    for (auto& t : tracks) {
        if (t.seen) {
            continue;
        }

        t.missed_frames++;
        const float off_snr = noise_floor_db - 10.0f;
        out.push_back({t.id, t.freq_hz, off_snr, frame_index});
    }

    tracks.erase(std::remove_if(tracks.begin(), tracks.end(), [](const DspTrack& t) {
                    return t.missed_frames > kTrackMaxMissedFrames;
                }),
                tracks.end());

    return out;
}

void App::drainDecodeUpdates() {
    decoder::DecodeUpdate update;
    const uint32_t now_ms = SDL_GetTicks();
    while (decode_updates_.tryPop(update)) {
        auto& slot = track_display_[update.track_id];
        slot.freq_hz = update.freq_hz;
        slot.snr_db = update.snr_db;
        slot.wpm = update.wpm;
        slot.text = update.text;
        slot.updated_ms = now_ms;
    }
}

void App::pruneOldTrackDisplays(uint32_t now_ms) {
    constexpr uint32_t kStaleMs = 25000;
    for (auto it = track_display_.begin(); it != track_display_.end();) {
        if (now_ms > it->second.updated_ms && (now_ms - it->second.updated_ms) > kStaleMs) {
            it = track_display_.erase(it);
        } else {
            ++it;
        }
    }
}

App::UiLayout App::computeLayout() const {
    int rw = cfg_.window_width;
    int rh = cfg_.window_height;
    if (renderer_) {
        SDL_GetRendererOutputSize(renderer_, &rw, &rh);
    }

    const int content_x = kOuterPad;
    const int content_y = kHeaderHeight + kOuterPad;
    const int content_w = std::max(160, rw - (2 * kOuterPad));
    const int content_h = std::max(120, rh - content_y - kOuterPad);

    UiLayout layout{};

    const bool stacked = content_w < (kMinWaterfallWidth + kMinPanelWidth + kSectionGap);
    if (stacked) {
        int waterfall_h = (content_h * 3) / 5;
        int panel_h = content_h - waterfall_h - kSectionGap;

        if (panel_h < kMinSectionHeight) {
            panel_h = kMinSectionHeight;
            waterfall_h = std::max(kMinSectionHeight, content_h - panel_h - kSectionGap);
        }
        if (waterfall_h < kMinSectionHeight) {
            waterfall_h = kMinSectionHeight;
            panel_h = std::max(kMinSectionHeight, content_h - waterfall_h - kSectionGap);
        }

        layout.waterfall = SDL_Rect{content_x, content_y, content_w, waterfall_h};
        layout.panel = SDL_Rect{
            content_x,
            layout.waterfall.y + layout.waterfall.h + kSectionGap,
            content_w,
            panel_h
        };
        return layout;
    }

    const int max_panel_w = std::max(kMinPanelWidth, content_w - kMinWaterfallWidth - kSectionGap);
    const int panel_w = std::clamp(kPreferredPanelWidth, kMinPanelWidth, max_panel_w);
    const int waterfall_w = content_w - panel_w - kSectionGap;

    layout.waterfall = SDL_Rect{content_x, content_y, waterfall_w, content_h};
    layout.panel = SDL_Rect{content_x + waterfall_w + kSectionGap, content_y, panel_w, content_h};
    return layout;
}

void App::render() {
    ui_layout_ = computeLayout();

    SDL_SetRenderDrawColor(renderer_, 8, 10, 14, 255);
    SDL_RenderClear(renderer_);

    renderHeader();
    renderWaterfall();
    renderTrackPanel();

    SDL_RenderPresent(renderer_);
}

void App::renderHeader() {
    int rw = cfg_.window_width;
    int rh = cfg_.window_height;
    SDL_GetRendererOutputSize(renderer_, &rw, &rh);

    SDL_Rect bar{0, 0, rw, kHeaderHeight};
    SDL_SetRenderDrawColor(renderer_, 18, 24, 34, 255);
    SDL_RenderFillRect(renderer_, &bar);

    std::string title = "PROJECTMORSE  MULTI-THREAD CW DECODER";
    if (font_.measureTextWidth(title, 2) > (rw - 36)) {
        title = "PROJECTMORSE  CW DECODER";
    }
    if (font_.measureTextWidth(title, 2) > (rw - 36)) {
        title = "PROJECTMORSE";
    }
    font_.drawText(renderer_, 18, 12, title, SDL_Color{210, 230, 255, 255}, 2);

    const uint64_t dropped = dropped_input_samples_.load();
    std::string mode = using_demo_input_ ? "INPUT: DEMO" : ("INPUT: " + active_input_label_);
    mode += "   DROP:" + std::to_string(dropped);
    if (font_.measureTextWidth(mode, 1) > (rw - 36)) {
        mode = using_demo_input_ ? "DEMO   DROP:" : "LIVE   DROP:";
        mode += std::to_string(dropped);
    }
    font_.drawText(renderer_, 18, 34, mode, SDL_Color{120, 180, 250, 255}, 1);
}

void App::renderWaterfall() {
    if (!waterfall_model_) {
        return;
    }
    if (!waterfall_model_->copyRgb(waterfall_rgb_)) {
        return;
    }

    SDL_UpdateTexture(waterfall_texture_, nullptr, waterfall_rgb_.data(), waterfall_width_ * 3);

    SDL_Rect dst = ui_layout_.waterfall;
    SDL_SetRenderDrawColor(renderer_, 24, 30, 42, 255);
    SDL_RenderFillRect(renderer_, &dst);
    SDL_RenderCopy(renderer_, waterfall_texture_, nullptr, &dst);

    SDL_SetRenderDrawColor(renderer_, 60, 76, 102, 255);
    SDL_RenderDrawRect(renderer_, &dst);

    const int label_y = std::max(kHeaderHeight + 4, dst.y - 22);
    font_.drawText(renderer_, dst.x, label_y,
                   "WATERFALL 300-3300 HZ", SDL_Color{175, 220, 255, 255}, 1);
}

void App::renderTrackPanel() {
    SDL_Rect panel = ui_layout_.panel;
    SDL_SetRenderDrawColor(renderer_, 14, 18, 28, 255);
    SDL_RenderFillRect(renderer_, &panel);

    SDL_SetRenderDrawColor(renderer_, 60, 76, 102, 255);
    SDL_RenderDrawRect(renderer_, &panel);

    font_.drawText(renderer_, panel.x + 10, panel.y + 10,
                   "ACTIVE DECODE TRACKS", SDL_Color{255, 223, 140, 255}, 1);

    struct Row {
        int id = 0;
        TrackDisplay display;
    };

    std::vector<Row> rows;
    rows.reserve(track_display_.size());
    for (const auto& [id, d] : track_display_) {
        if (d.text.empty()) {
            continue;
        }
        rows.push_back({id, d});
    }

    std::sort(rows.begin(), rows.end(), [](const Row& a, const Row& b) {
        return a.display.updated_ms > b.display.updated_ms;
    });

    const int max_rows = std::max(1, (panel.h - 56) / 34);
    const int max_chars = std::max(8, (panel.w - 20) / 6);

    int y = panel.y + 34;
    int shown = 0;
    for (const auto& row : rows) {
        if (shown >= max_rows || y > (panel.y + panel.h - 26)) {
            break;
        }

        char line[256];
        std::snprintf(line, sizeof(line),
                      "T%02d  %5.0fHZ  SNR %4.1F  %4.1FWPM",
                      row.id,
                      row.display.freq_hz,
                      row.display.snr_db,
                      row.display.wpm);
        std::string meta = line;
        if (static_cast<int>(meta.size()) > max_chars) {
            meta = meta.substr(0, static_cast<size_t>(max_chars));
        }
        font_.drawText(renderer_, panel.x + 10, y, meta, SDL_Color{125, 205, 255, 255}, 1);
        y += 14;

        std::string text = row.display.text;
        if (static_cast<int>(text.size()) > max_chars) {
            text = text.substr(text.size() - static_cast<size_t>(max_chars));
        }
        font_.drawText(renderer_, panel.x + 10, y, text, SDL_Color{235, 240, 245, 255}, 1);
        y += 18;
        shown++;
    }

    if (shown == 0) {
        font_.drawText(renderer_, panel.x + 10, panel.y + 40,
                       "NO DECODED TEXT YET", SDL_Color{130, 140, 160, 255}, 1);
    }
}

}  // namespace projectmorse::core
