#include "projectmorse/core/app.hpp"

#include <algorithm>
#include <chrono>
#include <cctype>
#include <cstdarg>
#include <cstdlib>
#include <cmath>
#include <cstdio>
#include <fstream>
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
constexpr int kHotkeyBarHeight = 28;
constexpr int kSettingsWindowPad = 18;
constexpr int kSettingsWindowMaxWidth = 760;
constexpr int kSettingsWindowMinWidth = 380;
constexpr int kSettingsWindowMaxHeight = 420;
constexpr int kSettingsWindowMinHeight = 250;
constexpr float kWaterfallMinDb = -120.0f;
constexpr float kWaterfallMaxDb = -20.0f;
constexpr float kWaterfallGainMinDb = -120.0f;
constexpr float kWaterfallGainMaxDb = 80.0f;
constexpr float kWaterfallGainStepDb = 2.0f;

constexpr uint32_t kUiFpsDelayMs = 16;

std::string trim(std::string value) {
    auto not_space = [](unsigned char ch) { return !std::isspace(ch); };
    value.erase(value.begin(), std::find_if(value.begin(), value.end(), not_space));
    value.erase(std::find_if(value.rbegin(), value.rend(), not_space).base(), value.end());
    return value;
}

bool parseBoolSetting(std::string value) {
    value = trim(std::move(value));
    std::transform(value.begin(), value.end(), value.begin(), [](unsigned char ch) {
        return static_cast<char>(std::tolower(ch));
    });
    return value == "1" || value == "true" || value == "yes" || value == "on";
}

bool parseFloatSetting(const std::string& text, float* out) {
    if (!out) {
        return false;
    }

    char* end = nullptr;
    const float value = std::strtof(text.c_str(), &end);
    if (end == text.c_str() || *end != '\0') {
        return false;
    }
    *out = value;
    return true;
}

bool pointInRect(int x, int y, const SDL_Rect& rect) {
    return x >= rect.x && y >= rect.y && x < (rect.x + rect.w) && y < (rect.y + rect.h);
}

uint64_t monotonicMs() {
    const auto now = std::chrono::steady_clock::now().time_since_epoch();
    return static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::milliseconds>(now).count());
}

void logInputEvent(const char* fmt, ...) {
    std::fprintf(stderr, "[ProjectMorse/Input] ");
    va_list args;
    va_start(args, fmt);
    std::vfprintf(stderr, fmt, args);
    va_end(args);
    std::fputc('\n', stderr);
}

}  // namespace

App::App()
    : App(Settings{}) {}

App::App(Settings settings)
    : settings_(std::move(settings)),
      audio_ring_(static_cast<size_t>(cfg_.sample_rate * 20)),
      fft_engine_(static_cast<size_t>(cfg_.fft_size)) {
    cli_input_override_ = !settings_.input_device.empty() || settings_.input_device_index >= 0;
    cli_demo_override_ = settings_.force_demo_input;
    selected_input_name_ = settings_.input_device;

    const float bin_hz = static_cast<float>(cfg_.sample_rate) / static_cast<float>(cfg_.fft_size);
    fft_start_bin_ = std::max(0, static_cast<int>(std::ceil(cfg_.passband_low_hz / bin_hz)));
    fft_end_bin_ = std::max(fft_start_bin_ + 1,
                            static_cast<int>(std::floor(cfg_.passband_high_hz / bin_hz)));

    const int nyquist_bin = (cfg_.fft_size / 2);
    fft_end_bin_ = std::min(fft_end_bin_, nyquist_bin);

    waterfall_width_ = std::max(8, fft_end_bin_ - fft_start_bin_ + 1);
    waterfall_model_ = std::make_unique<dsp::WaterfallModel>(waterfall_width_, cfg_.waterfall_height);
    applyWaterfallDisplayRange();
}

App::~App() {
    shutdown();
}

bool App::init() {
    if (!initSdl()) {
        return false;
    }

    loadPersistedSettings();
    settings_.waterfall_gain_db = std::clamp(settings_.waterfall_gain_db,
                                             kWaterfallGainMinDb,
                                             kWaterfallGainMaxDb);
    applyWaterfallDisplayRange();
    refreshInputDevices();

    if (settings_.input_device.empty() && settings_.input_device_index >= 0) {
        if (static_cast<size_t>(settings_.input_device_index) < input_devices_.size()) {
            settings_.input_device = input_devices_[static_cast<size_t>(settings_.input_device_index)];
        } else {
            std::fprintf(stderr,
                         "Requested input device index %d is out of range. Available devices: %zu\n",
                         settings_.input_device_index,
                         input_devices_.size());
            settings_.input_device_index = -1;
        }
    }
    selected_input_name_ = settings_.input_device;

    if (!initTexture()) {
        return false;
    }

    initDecoderPool();

    if (settings_.force_demo_input) {
        using_demo_input_ = true;
        active_input_label_ = "DEMO";
        logInputEvent("Startup in forced demo mode.");
        startDemoThread();
    } else if (!initAudioInput()) {
        using_demo_input_ = true;
        active_input_label_ = "DEMO";
        logInputEvent("Startup live input failed. Falling back to demo mode.");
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
            } else if (ev.type == SDL_KEYDOWN) {
                if (ev.key.keysym.sym == SDLK_ESCAPE) {
                    if (settings_window_open_) {
                        settings_window_open_ = false;
                        setSettingsStatus("SETTINGS CLOSED");
                    } else {
                        running_.store(false);
                    }
                } else {
                    handleKeyDown(ev.key.keysym.sym);
                }
            } else if (ev.type == SDL_MOUSEBUTTONDOWN) {
                handleMouseDown(ev.button.x, ev.button.y, ev.button.button);
            }
        }

        monitorLiveInput();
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

    char* pref_path = SDL_GetPrefPath("ProjectMorse", "ProjectMorse");
    if (pref_path) {
        settings_file_path_ = std::string(pref_path) + "settings.ini";
        SDL_free(pref_path);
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

bool App::resetAudioSubsystem() {
    audio_capture_.stop();

    if ((SDL_WasInit(SDL_INIT_AUDIO) & SDL_INIT_AUDIO) != 0) {
        SDL_QuitSubSystem(SDL_INIT_AUDIO);
    }
    if (SDL_InitSubSystem(SDL_INIT_AUDIO) != 0) {
        logInputEvent("SDL_InitSubSystem(SDL_INIT_AUDIO) failed: %s", SDL_GetError());
        return false;
    }

    logInputEvent("SDL audio subsystem reinitialized.");
    return true;
}

bool App::initAudioInput() {
    audio::AudioCapture::Config audio_cfg;
    audio_cfg.sample_rate = cfg_.sample_rate;
    audio_cfg.channels = 1;
    audio_cfg.frames_per_buffer = cfg_.hop_size;
    audio_cfg.input_device = selected_input_name_;

    active_input_label_ = selectedInputLabel();
    logInputEvent("Opening live input '%s' (rate=%d, frames=%d).",
                  active_input_label_.c_str(),
                  audio_cfg.sample_rate,
                  audio_cfg.frames_per_buffer);

    const bool started = audio_capture_.start(audio_cfg,
                                              [this](const float* samples, size_t count) {
                                                  audioSamplesCallback(samples, count);
                                              });
    if (!started) {
        const std::string target = audio_cfg.input_device.empty()
                                       ? "default input device"
                                       : ("input device \"" + selectedInputLabel() + "\"");
        std::fprintf(stderr,
                     "Audio capture unavailable on %s (%s).\n",
                     target.c_str(),
                     audio_capture_.lastError().c_str());
        logInputEvent("Open failed for '%s': %s",
                      selectedInputLabel().c_str(),
                      audio_capture_.lastError().c_str());
        return false;
    }

    const uint64_t now_ms = monotonicMs();
    live_switch_started_ms_ = now_ms;
    last_audio_callback_ms_.store(now_ms);
    waiting_for_live_callbacks_ = true;
    logInputEvent("Opened live input '%s'. Waiting for callbacks...",
                  selectedInputLabel().c_str());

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

    if (!settings_file_path_.empty()) {
        savePersistedSettings();
    }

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

    const bool first_after_open = waiting_for_live_callbacks_;
    last_audio_callback_ms_.store(monotonicMs());
    waiting_for_live_callbacks_ = false;
    if (first_after_open) {
        logInputEvent("Received first callback for '%s'.", active_input_label_.c_str());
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

void App::monitorLiveInput() {
    if (using_demo_input_ || !waiting_for_live_callbacks_) {
        return;
    }

    const uint64_t now = monotonicMs();
    if (now <= live_switch_started_ms_ || (now - live_switch_started_ms_) <= 1800) {
        return;
    }

    waiting_for_live_callbacks_ = false;
    logInputEvent("No callbacks received for '%s' within timeout.",
                  active_input_label_.c_str());

    if (restore_previous_live_on_timeout_) {
        logInputEvent("Attempting auto-restore to previous live input '%s'.",
                      previous_live_device_before_apply_.empty()
                          ? "DEFAULT"
                          : previous_live_device_before_apply_.c_str());
        if (!resetAudioSubsystem()) {
            active_input_label_ = "NO INPUT";
            setSettingsStatus("RESTORE FAILED - AUDIO RESET ERROR", 5000);
            logInputEvent("Auto-restore aborted: audio subsystem reset failed.");
            restore_previous_live_on_timeout_ = false;
            previous_live_device_before_apply_.clear();
            return;
        }
        selected_input_name_ = previous_live_device_before_apply_;
        settings_.input_device = selected_input_name_;
        settings_.input_device_index = -1;

        if (initAudioInput()) {
            using_demo_input_ = false;
            settings_.force_demo_input = false;
            setSettingsStatus("NEW INPUT STALLED - RESTORED PREVIOUS", 5000);
            logInputEvent("Restore succeeded.");
        } else {
            active_input_label_ = "NO INPUT";
            setSettingsStatus("NEW INPUT STALLED - RESTORE FAILED", 5000);
            logInputEvent("Restore failed.");
        }
    } else {
        setSettingsStatus("LIVE INPUT HAS NO AUDIO CALLBACKS", 5000);
        logInputEvent("No restore candidate available.");
    }

    restore_previous_live_on_timeout_ = false;
    previous_live_device_before_apply_.clear();
}

void App::loadPersistedSettings() {
    if (settings_file_path_.empty()) {
        return;
    }

    std::ifstream input(settings_file_path_);
    if (!input.is_open()) {
        return;
    }

    std::string line;
    while (std::getline(input, line)) {
        const auto comment_pos = line.find('#');
        if (comment_pos != std::string::npos) {
            line.erase(comment_pos);
        }

        line = trim(std::move(line));
        if (line.empty()) {
            continue;
        }

        const auto eq_pos = line.find('=');
        if (eq_pos == std::string::npos) {
            continue;
        }

        const std::string key = trim(line.substr(0, eq_pos));
        const std::string value = trim(line.substr(eq_pos + 1));
        if (key == "input_device" && !cli_input_override_) {
            settings_.input_device = value;
            settings_.input_device_index = -1;
        } else if ((key == "prefer_demo" || key == "force_demo") && !cli_demo_override_) {
            settings_.force_demo_input = parseBoolSetting(value);
        } else if (key == "waterfall_gain_db") {
            float gain_db = settings_.waterfall_gain_db;
            if (parseFloatSetting(value, &gain_db)) {
                settings_.waterfall_gain_db = std::clamp(gain_db,
                                                         kWaterfallGainMinDb,
                                                         kWaterfallGainMaxDb);
            }
        }
    }
}

bool App::savePersistedSettings() {
    if (settings_file_path_.empty()) {
        return false;
    }

    std::ofstream output(settings_file_path_, std::ios::trunc);
    if (!output.is_open()) {
        return false;
    }

    output << "# ProjectMorse runtime settings\n";
    output << "input_device=" << selected_input_name_ << "\n";
    output << "prefer_demo=" << (settings_.force_demo_input ? 1 : 0) << "\n";
    output << "waterfall_gain_db=" << settings_.waterfall_gain_db << "\n";
    return output.good();
}

void App::refreshInputDevices() {
    input_devices_ = audio::AudioCapture::listInputDevices();
    logInputEvent("Refreshed input devices: %zu found.", input_devices_.size());
    for (size_t i = 0; i < input_devices_.size(); ++i) {
        logInputEvent("  [%zu] %s", i, input_devices_[i].c_str());
    }
}

void App::cycleSelectedInput(int delta) {
    if (delta == 0) {
        return;
    }

    std::vector<std::string> options;
    options.reserve(input_devices_.size() + 1);
    options.emplace_back("");
    options.insert(options.end(), input_devices_.begin(), input_devices_.end());

    int current = 0;
    for (size_t i = 0; i < options.size(); ++i) {
        if (options[i] == selected_input_name_) {
            current = static_cast<int>(i);
            break;
        }
    }

    const int count = static_cast<int>(options.size());
    int next = (current + (delta % count) + count) % count;
    selected_input_name_ = options[static_cast<size_t>(next)];
    settings_.input_device = selected_input_name_;
    settings_.input_device_index = selected_input_name_.empty() ? -1 : (next - 1);

    setSettingsStatus("SELECTED: " + selectedInputLabel());
    logInputEvent("Selected input changed to '%s'.", selectedInputLabel().c_str());
}

bool App::applySelectedInput() {
    const bool was_demo = using_demo_input_;
    const bool had_previous_live = !was_demo && active_input_label_ != "NO INPUT";
    const std::string previous_live = (!had_previous_live || active_input_label_ == "DEFAULT")
                                          ? std::string{}
                                          : active_input_label_;
    const std::string previous_live_display = had_previous_live
                                                  ? (previous_live.empty() ? "DEFAULT" : previous_live)
                                                  : "NONE";

    if (!was_demo && previous_live == selected_input_name_) {
        setSettingsStatus("INPUT ALREADY ACTIVE");
        logInputEvent("Apply skipped: '%s' already active.", selectedInputLabel().c_str());
        return true;
    }

    logInputEvent("Apply requested. selected='%s', was_demo=%d, previous_live='%s'",
                  selectedInputLabel().c_str(),
                  was_demo ? 1 : 0,
                  previous_live_display.c_str());

    stopDemoThread();
    waiting_for_live_callbacks_ = false;
    restore_previous_live_on_timeout_ = false;
    previous_live_device_before_apply_.clear();
    if (!resetAudioSubsystem()) {
        setSettingsStatus("AUDIO BACKEND RESET FAILED", 5000);
        logInputEvent("Apply aborted: audio subsystem reset failed.");
        return false;
    }

    if (initAudioInput()) {
        using_demo_input_ = false;
        settings_.force_demo_input = false;
        if (had_previous_live) {
            restore_previous_live_on_timeout_ = true;
            previous_live_device_before_apply_ = previous_live;
        }
        setSettingsStatus("LIVE INPUT: " + selectedInputLabel());
        logInputEvent("Apply succeeded: live input '%s'.", selectedInputLabel().c_str());
        return true;
    }

    logInputEvent("Apply failed for selected input '%s'.", selectedInputLabel().c_str());

    if (had_previous_live) {
        selected_input_name_ = previous_live;
        settings_.input_device = selected_input_name_;
        settings_.input_device_index = -1;
        logInputEvent("Attempting immediate restore to previous input '%s'.",
                      previous_live.empty() ? "DEFAULT" : previous_live.c_str());
        if (!resetAudioSubsystem()) {
            setSettingsStatus("RESTORE FAILED - AUDIO RESET ERROR", 5000);
            logInputEvent("Immediate restore aborted: audio subsystem reset failed.");
            return false;
        }
        if (initAudioInput()) {
            using_demo_input_ = false;
            settings_.force_demo_input = false;
            setSettingsStatus("APPLY FAILED - RESTORED PREVIOUS INPUT", 5000);
            logInputEvent("Immediate restore succeeded.");
            return false;
        }
        logInputEvent("Immediate restore failed.");
    }

    if (was_demo) {
        using_demo_input_ = true;
        settings_.force_demo_input = true;
        active_input_label_ = "DEMO";
        startDemoThread();
        setSettingsStatus("LIVE APPLY FAILED - STILL DEMO", 5000);
        logInputEvent("Staying in demo mode after failed live apply.");
    } else {
        using_demo_input_ = false;
        settings_.force_demo_input = false;
        active_input_label_ = "NO INPUT";
        setSettingsStatus("LIVE APPLY FAILED - NO ACTIVE INPUT", 5000);
        logInputEvent("No active input after failed apply.");
    }
    return false;
}

void App::applyWaterfallDisplayRange() {
    if (!waterfall_model_) {
        return;
    }

    const float min_db = kWaterfallMinDb + settings_.waterfall_gain_db;
    const float max_db = kWaterfallMaxDb + settings_.waterfall_gain_db;
    waterfall_model_->setRange(min_db, max_db);
}

void App::adjustWaterfallGain(float delta_db) {
    settings_.waterfall_gain_db = std::clamp(settings_.waterfall_gain_db + delta_db,
                                             kWaterfallGainMinDb,
                                             kWaterfallGainMaxDb);
    applyWaterfallDisplayRange();

    char msg[64];
    std::snprintf(msg, sizeof(msg), "WF GAIN: %+0.1f DB", settings_.waterfall_gain_db);
    setSettingsStatus(msg);
}

std::string App::selectedInputLabel() const {
    return selected_input_name_.empty() ? "DEFAULT" : selected_input_name_;
}

void App::setSettingsStatus(std::string text, uint32_t ttl_ms) {
    settings_status_ = std::move(text);
    settings_status_until_ms_ = SDL_GetTicks() + ttl_ms;
}

void App::toggleDemoMode() {
    if (using_demo_input_) {
        settings_.force_demo_input = false;
        logInputEvent("Toggle demo -> attempting live apply.");
        applySelectedInput();
    } else {
        audio_capture_.stop();
        waiting_for_live_callbacks_ = false;
        restore_previous_live_on_timeout_ = false;
        previous_live_device_before_apply_.clear();
        using_demo_input_ = true;
        settings_.force_demo_input = true;
        active_input_label_ = "DEMO";
        startDemoThread();
        setSettingsStatus("MODE: DEMO");
        logInputEvent("Switched to demo mode.");
    }
}

App::SettingsUiLayout App::computeSettingsUiLayout(int rw, int rh) const {
    SettingsUiLayout ui{};

    const int dialog_w = std::clamp(rw - 120, kSettingsWindowMinWidth, kSettingsWindowMaxWidth);
    const int dialog_h = std::clamp(rh - 180, kSettingsWindowMinHeight, kSettingsWindowMaxHeight);
    ui.panel = SDL_Rect{
        (rw - dialog_w) / 2,
        std::max(kHeaderHeight + 8, (rh - dialog_h) / 2),
        dialog_w,
        dialog_h
    };

    const int pad = kSettingsWindowPad;
    const int content_x = ui.panel.x + pad;
    const int content_w = std::max(120, ui.panel.w - (2 * pad));
    const int button_h = 24;

    ui.close_button = SDL_Rect{
        ui.panel.x + ui.panel.w - pad - 72,
        ui.panel.y + pad - 2,
        72,
        button_h
    };

    int row_y = ui.panel.y + pad + 34;
    ui.device_prev_button = SDL_Rect{content_x, row_y, 24, button_h};
    ui.device_next_button = SDL_Rect{content_x + content_w - 24, row_y, 24, button_h};
    ui.apply_button = SDL_Rect{ui.device_next_button.x - 8 - 72, row_y, 72, button_h};

    row_y += 36;
    ui.mode_toggle_button = SDL_Rect{content_x + content_w - 118, row_y, 118, button_h};

    row_y += 34;
    ui.gain_down_button = SDL_Rect{content_x + content_w - 68, row_y, 30, button_h};
    ui.gain_up_button = SDL_Rect{content_x + content_w - 30, row_y, 30, button_h};

    const int bottom_y = ui.panel.y + ui.panel.h - pad - button_h;
    ui.save_button = SDL_Rect{content_x + content_w - 86, bottom_y, 86, button_h};
    ui.refresh_button = SDL_Rect{ui.save_button.x - 8 - 104, bottom_y, 104, button_h};
    if (ui.refresh_button.x < content_x) {
        ui.refresh_button.x = content_x;
        ui.refresh_button.w = std::max(72, ui.save_button.x - content_x - 8);
    }

    return ui;
}

bool App::handleSettingsWindowClick(int x, int y) {
    int rw = cfg_.window_width;
    int rh = cfg_.window_height;
    SDL_GetRendererOutputSize(renderer_, &rw, &rh);
    const SettingsUiLayout ui = computeSettingsUiLayout(rw, rh);

    if (!pointInRect(x, y, ui.panel)) {
        settings_window_open_ = false;
        setSettingsStatus("SETTINGS CLOSED");
        return true;
    }
    if (pointInRect(x, y, ui.close_button)) {
        settings_window_open_ = false;
        setSettingsStatus("SETTINGS CLOSED");
        return true;
    }
    if (pointInRect(x, y, ui.device_prev_button)) {
        cycleSelectedInput(-1);
        return true;
    }
    if (pointInRect(x, y, ui.device_next_button)) {
        cycleSelectedInput(1);
        return true;
    }
    if (pointInRect(x, y, ui.apply_button)) {
        applySelectedInput();
        return true;
    }
    if (pointInRect(x, y, ui.mode_toggle_button)) {
        toggleDemoMode();
        return true;
    }
    if (pointInRect(x, y, ui.gain_down_button)) {
        adjustWaterfallGain(-kWaterfallGainStepDb);
        return true;
    }
    if (pointInRect(x, y, ui.gain_up_button)) {
        adjustWaterfallGain(kWaterfallGainStepDb);
        return true;
    }
    if (pointInRect(x, y, ui.refresh_button)) {
        refreshInputDevices();
        setSettingsStatus("DEVICE LIST REFRESHED");
        return true;
    }
    if (pointInRect(x, y, ui.save_button)) {
        if (savePersistedSettings()) {
            setSettingsStatus("SETTINGS SAVED");
        } else {
            setSettingsStatus("SAVE FAILED");
        }
        return true;
    }

    return true;
}

void App::handleMouseDown(int x, int y, uint8_t button) {
    if (button != SDL_BUTTON_LEFT) {
        return;
    }

    if (settings_window_open_) {
        handleSettingsWindowClick(x, y);
        return;
    }

    if (pointInRect(x, y, hotkey_settings_button_)) {
        settings_window_open_ = true;
        refreshInputDevices();
        setSettingsStatus("SETTINGS OPEN");
    }
}

void App::handleKeyDown(SDL_Keycode key) {
    if (key == SDLK_F1) {
        settings_window_open_ = !settings_window_open_;
        if (settings_window_open_) {
            refreshInputDevices();
        }
        setSettingsStatus(settings_window_open_ ? "SETTINGS OPEN" : "SETTINGS CLOSED");
        return;
    }

    if (!settings_window_open_) {
        return;
    }

    switch (key) {
        case SDLK_LEFT:
            cycleSelectedInput(-1);
            break;
        case SDLK_RIGHT:
            cycleSelectedInput(1);
            break;
        case SDLK_RETURN:
        case SDLK_KP_ENTER:
            applySelectedInput();
            break;
        case SDLK_d:
            toggleDemoMode();
            break;
        case SDLK_r:
            refreshInputDevices();
            setSettingsStatus("DEVICE LIST REFRESHED");
            break;
        case SDLK_s:
            if (savePersistedSettings()) {
                setSettingsStatus("SETTINGS SAVED");
            } else {
                setSettingsStatus("SAVE FAILED");
            }
            break;
        case SDLK_LEFTBRACKET:
        case SDLK_MINUS:
            adjustWaterfallGain(-kWaterfallGainStepDb);
            break;
        case SDLK_RIGHTBRACKET:
        case SDLK_EQUALS:
            adjustWaterfallGain(kWaterfallGainStepDb);
            break;
        default:
            break;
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
    const int content_h = std::max(120,
                                   rh - content_y - kOuterPad - kHotkeyBarHeight - kSectionGap);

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
    renderHotkeyBar();
    if (settings_window_open_) {
        renderSettingsWindow();
    }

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

void App::renderHotkeyBar() {
    int rw = cfg_.window_width;
    int rh = cfg_.window_height;
    SDL_GetRendererOutputSize(renderer_, &rw, &rh);

    SDL_Rect bar{0, rh - kHotkeyBarHeight, rw, kHotkeyBarHeight};
    SDL_SetRenderDrawColor(renderer_, 16, 22, 32, 255);
    SDL_RenderFillRect(renderer_, &bar);

    SDL_SetRenderDrawColor(renderer_, 64, 80, 108, 255);
    SDL_RenderDrawLine(renderer_, 0, bar.y, rw, bar.y);

    const std::string button_label = settings_window_open_ ? "CLOSE SETTINGS" : "OPEN SETTINGS";
    const int button_w = std::max(94, font_.measureTextWidth(button_label, 1) + 12);
    const int button_h = 20;
    hotkey_settings_button_ = SDL_Rect{8, bar.y + 4, button_w, button_h};

    SDL_SetRenderDrawColor(renderer_,
                           settings_window_open_ ? 82 : 52,
                           settings_window_open_ ? 108 : 72,
                           settings_window_open_ ? 148 : 104,
                           255);
    SDL_RenderFillRect(renderer_, &hotkey_settings_button_);
    SDL_SetRenderDrawColor(renderer_, 104, 132, 172, 255);
    SDL_RenderDrawRect(renderer_, &hotkey_settings_button_);
    font_.drawText(renderer_,
                   hotkey_settings_button_.x + 6,
                   hotkey_settings_button_.y + 7,
                   button_label,
                   SDL_Color{220, 235, 250, 255},
                   1);

    std::string hint = settings_window_open_
                           ? "MOUSE: DEVICE < > APPLY  MODE TOGGLE  GAIN +/-  REFRESH SAVE  ESC CLOSE"
                           : "CLICK OPEN SETTINGS (OR PRESS F1). ESC QUITS.";

    const int hint_x = hotkey_settings_button_.x + hotkey_settings_button_.w + 10;
    int max_chars = std::max(4, (rw - hint_x - 8) / 6);
    if (static_cast<int>(hint.size()) > max_chars) {
        hint = hint.substr(0, static_cast<size_t>(max_chars));
    }
    font_.drawText(renderer_, hint_x, bar.y + 9, hint, SDL_Color{150, 180, 220, 255}, 1);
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

    const int rows_top = panel.y + 34;
    const int rows_bottom = panel.y + panel.h - 12;
    const int available_h = std::max(0, rows_bottom - rows_top);
    const int max_rows = std::max(1, available_h / 34);
    const int max_chars = std::max(8, (panel.w - 20) / 6);

    int y = rows_top;
    int shown = 0;
    for (const auto& row : rows) {
        if (shown >= max_rows || y > rows_bottom) {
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

void App::renderSettingsWindow() {
    int rw = cfg_.window_width;
    int rh = cfg_.window_height;
    SDL_GetRendererOutputSize(renderer_, &rw, &rh);

    SDL_SetRenderDrawBlendMode(renderer_, SDL_BLENDMODE_BLEND);
    SDL_SetRenderDrawColor(renderer_, 3, 6, 10, 170);
    SDL_Rect overlay{0, 0, rw, rh};
    SDL_RenderFillRect(renderer_, &overlay);

    const SettingsUiLayout ui = computeSettingsUiLayout(rw, rh);
    const SDL_Rect panel = ui.panel;

    SDL_SetRenderDrawColor(renderer_, 18, 25, 38, 250);
    SDL_RenderFillRect(renderer_, &panel);
    SDL_SetRenderDrawColor(renderer_, 90, 120, 160, 255);
    SDL_RenderDrawRect(renderer_, &panel);

    const auto drawButton = [&](const SDL_Rect& rect, const std::string& label, bool accent) {
        SDL_SetRenderDrawColor(renderer_,
                               accent ? 84 : 42,
                               accent ? 112 : 58,
                               accent ? 150 : 86,
                               255);
        SDL_RenderFillRect(renderer_, &rect);
        SDL_SetRenderDrawColor(renderer_, 110, 140, 184, 255);
        SDL_RenderDrawRect(renderer_, &rect);

        const int tx = rect.x + std::max(3, (rect.w - font_.measureTextWidth(label, 1)) / 2);
        const int ty = rect.y + 7;
        font_.drawText(renderer_, tx, ty, label, SDL_Color{225, 238, 252, 255}, 1);
    };

    const int max_chars = std::max(10, (panel.w - (2 * kSettingsWindowPad)) / 6);
    const auto fit = [max_chars](std::string text) {
        if (static_cast<int>(text.size()) <= max_chars) {
            return text;
        }
        if (max_chars <= 3) {
            return text.substr(0, static_cast<size_t>(max_chars));
        }
        return text.substr(0, static_cast<size_t>(max_chars - 3)) + "...";
    };

    const int x = panel.x + kSettingsWindowPad;

    font_.drawText(renderer_, x, panel.y + kSettingsWindowPad, "SETTINGS WINDOW", SDL_Color{255, 218, 158, 255}, 1);
    drawButton(ui.close_button, "CLOSE", false);

    const int device_label_y = ui.device_prev_button.y - 12;
    font_.drawText(renderer_, x, device_label_y, "INPUT DEVICE", SDL_Color{132, 171, 214, 255}, 1);
    drawButton(ui.device_prev_button, "<", false);
    drawButton(ui.device_next_button, ">", false);
    drawButton(ui.apply_button, "APPLY", true);

    std::string device_text = selectedInputLabel();
    const int device_text_x = ui.device_prev_button.x + ui.device_prev_button.w + 8;
    const int device_text_max_px = std::max(10, ui.apply_button.x - 8 - device_text_x);
    while (!device_text.empty() && font_.measureTextWidth(device_text, 1) > device_text_max_px) {
        if (device_text.size() <= 3) {
            break;
        }
        device_text = device_text.substr(0, device_text.size() - 1);
    }
    if (font_.measureTextWidth(device_text, 1) > device_text_max_px && !device_text.empty()) {
        device_text = device_text.substr(0, std::max<size_t>(1, device_text.size() - 1));
    }
    font_.drawText(renderer_, device_text_x, ui.device_prev_button.y + 7, device_text, SDL_Color{222, 230, 238, 255}, 1);

    const std::string mode = using_demo_input_ ? "INPUT MODE: DEMO" : "INPUT MODE: LIVE";
    font_.drawText(renderer_,
                   x,
                   ui.mode_toggle_button.y + 7,
                   mode,
                   SDL_Color{222, 230, 238, 255},
                   1);
    drawButton(ui.mode_toggle_button, using_demo_input_ ? "SWITCH LIVE" : "SWITCH DEMO", false);

    char gain_line[96];
    std::snprintf(gain_line, sizeof(gain_line), "WATERFALL GAIN: %+0.1f DB", settings_.waterfall_gain_db);
    font_.drawText(renderer_, x, ui.gain_down_button.y + 7, gain_line, SDL_Color{222, 230, 238, 255}, 1);
    drawButton(ui.gain_down_button, "-", false);
    drawButton(ui.gain_up_button, "+", false);

    const int help_y = ui.gain_down_button.y + 34;
    font_.drawText(renderer_,
                   x,
                   help_y,
                   fit("CLICK BUTTONS OR USE KEYS: LEFT/RIGHT ENTER [ ] D R S"),
                   SDL_Color{132, 171, 214, 255},
                   1);

    const uint32_t now_ms = SDL_GetTicks();
    std::string status;
    if (!settings_status_.empty() && now_ms <= settings_status_until_ms_) {
        status = "STATUS: " + settings_status_;
    } else {
        std::string file_name = settings_file_path_;
        const auto slash = file_name.find_last_of("/\\");
        if (slash != std::string::npos) {
            file_name = file_name.substr(slash + 1);
        }
        status = "CONFIG FILE: " + file_name;
    }
    const int status_y = ui.refresh_button.y - 14;
    font_.drawText(renderer_, x, status_y, fit(status), SDL_Color{112, 136, 165, 255}, 1);

    drawButton(ui.refresh_button, "REFRESH", false);
    drawButton(ui.save_button, "SAVE", true);

    SDL_SetRenderDrawBlendMode(renderer_, SDL_BLENDMODE_NONE);
}

}  // namespace projectmorse::core
