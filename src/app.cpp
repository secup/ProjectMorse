#include "projectmorse/core/app.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cctype>
#include <cstdarg>
#include <cstdlib>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <string>
#include <utility>

namespace projectmorse::core {

namespace {

constexpr float kTrackMatchHz = 32.0f;
constexpr int kTrackMaxMissedFrames = 420;
constexpr int kTrackOffObsMaxMissedFrames = 96;
constexpr float kTrackSpawnSnrDb = 12.0f;
constexpr float kPeakThresholdDb = 9.8f;
constexpr float kPeakLocalProminenceDb = 3.6f;
constexpr float kPeakMinSeparationHz = 36.0f;
constexpr float kPeakSpawnMaxWidthHz = 120.0f;
constexpr float kTrackSpawnImmediateSnrDb = 21.0f;
constexpr float kTrackSpawnImmediateMaxWidthHz = 84.0f;
constexpr float kTrackSpawnWarmupSnrDb = 16.0f;
constexpr uint64_t kTrackSpawnWarmupFrames = 700;
constexpr float kTrackSpawnGuardHz = 72.0f;
constexpr float kTrackSpawnSuppressWindowHz = 120.0f;
constexpr float kTrackSpawnSuppressSnrGapDb = 9.0f;
constexpr float kTrackSpawnSuppressDominantSnrDb = 20.0f;
constexpr float kChannelLockTrackAssignHz = 90.0f;
constexpr float kChannelLockSpawnWindowHz = 120.0f;
constexpr float kChannelLockToggleWindowHz = 32.0f;
constexpr float kTrackDemodNoiseOffsetHz = 180.0f;
constexpr float kTrackDemodSignalAlpha = 0.35f;
constexpr float kTrackDemodNoiseAlpha = 0.06f;
constexpr float kTrackDemodIQLpAlpha = 0.045f;
constexpr float kTrackChannelizerStepHz = 8.0f;
constexpr int kTrackChannelizerHalfBins = 2;
constexpr float kTrackChannelizerRetuneAlpha = 0.08f;
constexpr int kPendingSpawnMinHits = 2;
constexpr float kPendingSpawnMatchHz = 34.0f;
constexpr uint64_t kPendingSpawnMaxGapFrames = 4;
constexpr size_t kPendingSpawnMaxEntries = 96;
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
constexpr float kWaterfallDisplayNoiseBelowDb = 14.0f;
constexpr float kWaterfallDisplaySpanDb = 50.0f;
constexpr float kWaterfallTransientRiseAlpha = 1.0f;
constexpr float kWaterfallTransientFallAlpha = 1.0f;
constexpr float kDetectorTransientRiseCapDb = 8.0f;
constexpr float kDetectorTransientFallAlpha = 0.72f;
constexpr uint64_t kLiveCallbackTimeoutMs = 3400;
constexpr uint32_t kStartupCallbackProbeMs = 320;
constexpr uint64_t kLiveReopenSettleMs = 260;
constexpr int kNoCallbackNudgeMaxAttempts = 2;
constexpr uint32_t kNoCallbackNudgeSettleMs = 120;
constexpr int kNoCallbackColdReopenMaxAttempts = 2;
constexpr uint32_t kDecodedTrackActiveMs = 6000;
constexpr int kWaterfallOverlayTrackCap = 24;
constexpr int kWaterfallOverlayMissedFrames = 84;
constexpr int kWaterfallLabelMissedFrames = 72;
constexpr uint32_t kWaterfallTextStaleMs = 25000;
constexpr uint64_t kDspSummaryLogIntervalMs = 1200;
constexpr size_t kDecodeLogMinChars = 4;
constexpr size_t kDecodeLogGrowthChars = 2;
constexpr uint32_t kDecodeLogMinIntervalMs = 1200;
constexpr size_t kDecodeLogTailChars = 48;
constexpr size_t kTrackFullTextMaxChars = 4096;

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

void logDetectEvent(const char* fmt, ...) {
    std::fprintf(stderr, "[ProjectMorse/Detect] ");
    va_list args;
    va_start(args, fmt);
    std::vfprintf(stderr, fmt, args);
    va_end(args);
    std::fputc('\n', stderr);
}

void SDLCALL silenceOutputCallback(void* userdata, Uint8* stream, int len) {
    (void)userdata;
    if (!stream || len <= 0) {
        return;
    }
    SDL_memset(stream, 0, static_cast<size_t>(len));
}

std::string normalizeInputName(const std::string& value) {
    if (value == "DEFAULT") {
        return {};
    }
    return value;
}

std::string resolveInputName(const std::string& value, const std::vector<std::string>& available_inputs) {
    (void)available_inputs;
    const std::string normalized = normalizeInputName(value);
    if (!normalized.empty()) {
        return normalized;
    }
    return {};
}

std::string inputNameLabel(const std::string& value) {
    return value.empty() ? "DEFAULT" : value;
}

struct LikelyCwScore {
    float score = 0.0f;
    int matched_patterns = 0;
    bool has_strong_keyword = false;
    std::string normalized_text;
    std::string match_tags;
};

std::string normalizeDecodedText(std::string text) {
    std::string out;
    out.reserve(text.size());

    bool last_space = true;
    for (char ch : text) {
        const unsigned char uch = static_cast<unsigned char>(ch);
        const char up = static_cast<char>(std::toupper(uch));
        if (std::isalnum(static_cast<unsigned char>(up)) || up == '?') {
            out.push_back(up);
            last_space = false;
        } else if (!last_space) {
            out.push_back(' ');
            last_space = true;
        }
    }

    while (!out.empty() && out.back() == ' ') {
        out.pop_back();
    }
    return out;
}

std::string compactDecodedText(const std::string& text, size_t max_chars) {
    const std::string normalized = normalizeDecodedText(text);
    if (normalized.empty()) {
        return {};
    }

    std::string compact;
    compact.reserve(normalized.size());
    for (char ch : normalized) {
        if (ch == ' ') {
            continue;
        }
        compact.push_back(ch);
    }

    if (compact.empty()) {
        return {};
    }
    if (compact.size() > max_chars) {
        compact = compact.substr(compact.size() - max_chars);
    }
    return compact;
}

std::vector<std::string> wrapMonospaceText(const std::string& text,
                                           size_t max_cols,
                                           size_t max_lines) {
    std::vector<std::string> lines;
    if (text.empty() || max_cols == 0 || max_lines == 0) {
        return lines;
    }

    size_t pos = 0;
    const size_t n = text.size();
    while (pos < n && lines.size() < max_lines) {
        while (pos < n && text[pos] == ' ') {
            ++pos;
        }
        if (pos >= n) {
            break;
        }
        if (text[pos] == '\n') {
            ++pos;
            continue;
        }

        const size_t max_end = std::min(pos + max_cols, n);
        const size_t newline = text.find('\n', pos);
        if (newline != std::string::npos && newline <= max_end) {
            if (newline > pos) {
                lines.emplace_back(text.substr(pos, newline - pos));
            }
            pos = newline + 1;
            continue;
        }

        size_t break_pos = std::string::npos;
        if (max_end < n) {
            for (size_t i = max_end; i > pos; --i) {
                if (text[i - 1] == ' ') {
                    break_pos = i - 1;
                    break;
                }
            }
        }

        size_t end = (break_pos != std::string::npos) ? break_pos : max_end;
        while (end > pos && text[end - 1] == ' ') {
            --end;
        }
        if (end <= pos) {
            end = max_end;
        }

        lines.emplace_back(text.substr(pos, end - pos));
        pos = (break_pos != std::string::npos) ? (break_pos + 1) : end;
    }

    return lines;
}

bool containsToken(const std::string& normalized_text, const std::string& token) {
    if (token.empty() || normalized_text.empty()) {
        return false;
    }

    if (normalized_text == token) {
        return true;
    }

    const std::string padded_haystack = " " + normalized_text + " ";
    const std::string padded_needle = " " + token + " ";
    if (padded_haystack.find(padded_needle) != std::string::npos) {
        return true;
    }

    if (token.size() <= 1) {
        return false;
    }

    return normalized_text.find(token) != std::string::npos;
}

LikelyCwScore scoreLikelyCwText(const std::string& raw_text, float snr_db, float wpm) {
    LikelyCwScore out;
    out.normalized_text = normalizeDecodedText(raw_text);
    if (out.normalized_text.empty()) {
        return out;
    }

    struct Pattern {
        const char* token = nullptr;
        float weight = 0.0f;
        bool strong = false;
    };
    constexpr std::array<Pattern, 17> kPatterns{{
        {"CQ", 3.8f, true},
        {"TEST", 4.4f, true},
        {"599", 4.2f, true},
        {"5NN", 4.2f, true},
        {"TU", 2.2f, false},
        {"DE", 2.0f, false},
        {"QRZ", 2.8f, true},
        {"QRL", 2.6f, true},
        {"QTH", 2.4f, true},
        {"QSL", 2.4f, true},
        {"QSO", 2.2f, true},
        {"QRS", 2.0f, false},
        {"RST", 2.4f, false},
        {"73", 1.8f, false},
        {"BK", 1.6f, false},
        {"SK", 1.4f, false},
        {"KN", 1.4f, false},
    }};

    std::vector<std::string> hit_tokens;
    hit_tokens.reserve(kPatterns.size());
    for (const auto& pattern : kPatterns) {
        if (!pattern.token) {
            continue;
        }
        if (containsToken(out.normalized_text, pattern.token)) {
            out.score += pattern.weight;
            out.has_strong_keyword = out.has_strong_keyword || pattern.strong;
            hit_tokens.emplace_back(pattern.token);
        }
    }

    // Detect RST reports: any 3-digit number starting with 5 (e.g. 579, 559, 519)
    for (size_t i = 0; i + 2 < out.normalized_text.size(); ++i) {
        if (out.normalized_text[i] == '5' &&
            out.normalized_text[i + 1] >= '1' && out.normalized_text[i + 1] <= '9' &&
            out.normalized_text[i + 2] >= '1' && out.normalized_text[i + 2] <= '9') {
            bool at_boundary = (i == 0 || out.normalized_text[i - 1] == ' ');
            bool end_boundary = (i + 3 >= out.normalized_text.size() || out.normalized_text[i + 3] == ' ');
            if (at_boundary && end_boundary) {
                out.score += 3.6f;
                out.has_strong_keyword = true;
                hit_tokens.emplace_back(out.normalized_text.substr(i, 3));
                break;
            }
        }
    }

    // A "?" is a valid CW exchange (QRL? shorthand or query)
    // Give a moderate bonus that offsets the per-? penalty for 1-2 occurrences
    if (out.normalized_text.find('?') != std::string::npos) {
        out.score += 1.8f;
        hit_tokens.emplace_back("?");
    }

    out.matched_patterns = static_cast<int>(hit_tokens.size());

    int token_count = 0;
    int single_noise_tokens = 0;
    int long_tokens = 0;
    std::string token;
    for (char ch : out.normalized_text) {
        if (ch == ' ') {
            if (!token.empty()) {
                ++token_count;
                if (token == "E" || token == "T" || token == "I") {
                    ++single_noise_tokens;
                }
                if (token.size() >= 2) {
                    ++long_tokens;
                }
                token.clear();
            }
            continue;
        }
        token.push_back(ch);
    }
    if (!token.empty()) {
        ++token_count;
        if (token == "E" || token == "T" || token == "I") {
            ++single_noise_tokens;
        }
        if (token.size() >= 2) {
            ++long_tokens;
        }
    }

    const int q_count = static_cast<int>(std::count(out.normalized_text.begin(),
                                                    out.normalized_text.end(),
                                                    '?'));

    if (token_count >= 2) {
        out.score += 1.0f;
    }
    if (token_count >= 4) {
        out.score += 0.8f;
    }

    if (token_count > 0) {
        const float quality_ratio = static_cast<float>(long_tokens) / static_cast<float>(token_count);
        const float noise_ratio = static_cast<float>(single_noise_tokens) / static_cast<float>(token_count);
        out.score += quality_ratio * 3.2f;
        out.score -= noise_ratio * 2.2f;
    }

    if (token_count >= 4 && (single_noise_tokens * 100) >= (token_count * 60)) {
        out.score -= 4.0f;
    }
    if (long_tokens == 0) {
        out.score -= 2.5f;
    }
    out.score -= static_cast<float>(std::min(4, q_count));

    std::array<bool, 36> symbol_seen{};
    int unique_symbols = 0;
    int non_space_symbols = 0;
    for (char ch : out.normalized_text) {
        if (ch == ' ') {
            continue;
        }
        ++non_space_symbols;

        int idx = -1;
        if (ch >= 'A' && ch <= 'Z') {
            idx = ch - 'A';
        } else if (ch >= '0' && ch <= '9') {
            idx = 26 + (ch - '0');
        }
        if (idx >= 0 && !symbol_seen[static_cast<size_t>(idx)]) {
            symbol_seen[static_cast<size_t>(idx)] = true;
            ++unique_symbols;
        }
    }
    if (non_space_symbols >= 10 && unique_symbols <= 3) {
        out.score -= 2.0f;
    }
    if (unique_symbols >= 5) {
        out.score += 0.8f;
    }
    if (unique_symbols >= 8) {
        out.score += 0.8f;
    }

    out.score += std::clamp(snr_db, 0.0f, 16.0f) * 0.12f;
    if (wpm >= 10.0f && wpm <= 40.0f) {
        out.score += 1.0f;
    } else if (wpm > 55.0f || wpm < 7.0f) {
        out.score -= 1.2f;
    }

    out.score = std::max(0.0f, out.score);

    for (size_t i = 0; i < hit_tokens.size(); ++i) {
        out.match_tags += (i == 0 ? "" : ",");
        out.match_tags += hit_tokens[i];
    }
    return out;
}

}  // namespace

App::App()
    : App(Settings{}) {}

App::App(Settings settings)
    : settings_(std::move(settings)),
      audio_ring_(static_cast<size_t>(cfg_.sample_rate * 20)),
      record_ring_(static_cast<size_t>(cfg_.sample_rate * 90)),
      fft_engine_(static_cast<size_t>(cfg_.fft_size)),
      waterfall_fft_engine_(static_cast<size_t>(waterfall_fft_size_)) {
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
    const float wf_bin_hz = static_cast<float>(cfg_.sample_rate) / static_cast<float>(waterfall_fft_size_);
    waterfall_fft_start_bin_ = std::max(0, static_cast<int>(std::ceil(cfg_.passband_low_hz / wf_bin_hz)));
    waterfall_fft_end_bin_ = std::max(waterfall_fft_start_bin_ + 1,
                                      static_cast<int>(std::floor(cfg_.passband_high_hz / wf_bin_hz)));
    waterfall_fft_end_bin_ = std::min(waterfall_fft_end_bin_, (waterfall_fft_size_ / 2));
    const int wf_local_max_bin = std::max(1, waterfall_fft_end_bin_ - waterfall_fft_start_bin_);
    waterfall_fft_index_map_.resize(static_cast<size_t>(waterfall_width_), 0.0f);
    for (int x = 0; x < waterfall_width_; ++x) {
        const int detector_bin = fft_start_bin_ + x;
        const float freq_hz = static_cast<float>(detector_bin) * bin_hz;
        const float wf_local_bin = (freq_hz / wf_bin_hz) - static_cast<float>(waterfall_fft_start_bin_);
        waterfall_fft_index_map_[static_cast<size_t>(x)] =
            std::clamp(wf_local_bin, 0.0f, static_cast<float>(wf_local_max_bin));
    }

    // Pre-compute 4-term Blackman-Harris window for the waterfall FFT.
    // Sidelobes at -92 dB (vs Hann's -31.5 dB) so CW tones appear as
    // thin lines instead of wide halos.
    const size_t wfs = static_cast<size_t>(waterfall_fft_size_);
    waterfall_bh_window_.resize(wfs);
    for (size_t i = 0; i < wfs; ++i) {
        const float x = static_cast<float>(i) / static_cast<float>(wfs - 1);
        const float pi2 = 2.0f * static_cast<float>(M_PI);
        waterfall_bh_window_[i] = 0.35875f
            - 0.48829f * std::cos(pi2 * x)
            + 0.14128f * std::cos(2.0f * pi2 * x)
            - 0.01168f * std::cos(3.0f * pi2 * x);
    }
    waterfall_windowed_.resize(wfs, 0.0f);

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
    if (!selected_input_name_.empty()) {
        const auto match = std::find(input_devices_.begin(), input_devices_.end(), selected_input_name_);
        if (match == input_devices_.end()) {
            logInputEvent("Selected input '%s' is not in current device list.",
                          selected_input_name_.c_str());
        }
    }

    if (!initTexture()) {
        return false;
    }

    startInputRecorder();

    initDecoderPool();

    auto waitForStartupCallback = [this](uint32_t timeout_ms) {
        const uint64_t deadline = monotonicMs() + timeout_ms;
        while (monotonicMs() < deadline) {
            if (!waiting_for_live_callbacks_.load()) {
                return true;
            }
            SDL_Delay(20);
        }
        return !waiting_for_live_callbacks_.load();
    };

    bool dsp_started = false;
    if (!settings_.replay_input_path.empty()) {
        using_replay_input_ = true;
        using_demo_input_ = false;
        settings_.force_demo_input = false;
        waiting_for_live_callbacks_.store(false);
        const std::filesystem::path replay_path(settings_.replay_input_path);
        if (!std::filesystem::exists(replay_path)) {
            std::fprintf(stderr, "Replay file does not exist: %s\n",
                         settings_.replay_input_path.c_str());
            return false;
        }
        active_input_label_ = "REPLAY: " + replay_path.filename().string();
        startDspThread();
        dsp_started = true;
        if (!startReplayThread()) {
            stopDspThread();
            std::fprintf(stderr, "Replay input initialization failed for '%s'.\n",
                         settings_.replay_input_path.c_str());
            return false;
        }
        setSettingsStatus("REPLAY INPUT: " + replay_path.filename().string(), 5000);
        logInputEvent("Startup in replay mode from '%s'%s.",
                      settings_.replay_input_path.c_str(),
                      settings_.replay_loop ? " (loop enabled)" : "");
    } else if (settings_.force_demo_input) {
        using_replay_input_ = false;
        using_demo_input_ = true;
        active_input_label_ = "DEMO";
        logInputEvent("Startup in forced demo mode.");
        startDemoThread();
    } else {
        using_replay_input_ = false;
        using_demo_input_ = false;
        settings_.force_demo_input = false;

        bool live_ready = false;
        input_force_queue_mode_ = false;
        capture_clock_prime_attempted_ = false;
        if (initAudioInput()) {
            live_ready = true;
            if (waitForStartupCallback(kStartupCallbackProbeMs)) {
                logInputEvent("Startup callback probe succeeded for '%s' (backend=%s).",
                              active_input_label_.c_str(),
                              audio_capture_.isQueueMode() ? "queue" : "callback");
            } else {
                logInputEvent("Startup selected input '%s' opened; callbacks pending, continuing startup.",
                              active_input_label_.c_str());
#ifndef _WIN32
                if (ensureCaptureClockPrimed()) {
                    capture_clock_prime_attempted_ = true;
                    setSettingsStatus("STARTUP: WAITING FOR CALLBACKS (CLOCK PRIMED)", 3500);
                } else {
                    setSettingsStatus("STARTUP: WAITING FOR CALLBACKS", 3500);
                }
#else
                setSettingsStatus("STARTUP: WAITING FOR CALLBACKS", 3500);
#endif
            }
        } else {
            logInputEvent("Startup open failed for selected input '%s'.", selectedInputLabel().c_str());
            input_force_queue_mode_ = true;
            logInputEvent("Startup retry opening selected input '%s' with queued capture backend.",
                          selectedInputLabel().c_str());
            if (initAudioInput()) {
                live_ready = true;
                if (waitForStartupCallback(kStartupCallbackProbeMs)) {
                    logInputEvent("Startup callback probe succeeded for '%s' (backend=queue).",
                                  active_input_label_.c_str());
                } else {
                    logInputEvent("Startup selected input '%s' opened in queue mode; callbacks pending.",
                                  active_input_label_.c_str());
#ifndef _WIN32
                    if (ensureCaptureClockPrimed()) {
                        capture_clock_prime_attempted_ = true;
                        setSettingsStatus("STARTUP: WAITING FOR QUEUE CALLBACKS (CLOCK PRIMED)", 3500);
                    } else {
                        setSettingsStatus("STARTUP: WAITING FOR QUEUE CALLBACKS", 3500);
                    }
#else
                    setSettingsStatus("STARTUP: WAITING FOR QUEUE CALLBACKS", 3500);
#endif
                }
            } else {
                logInputEvent("Startup queued-backend open failed for selected input '%s'.",
                              selectedInputLabel().c_str());
            }
        }

        if (!live_ready) {
            active_input_label_ = "NO INPUT";
            audio_capture_.stop();
            waiting_for_live_callbacks_.store(false);
            const std::string failed_label = selectedInputLabel();
            setSettingsStatus("SELECTED INPUT FAILED: " + failed_label, 7000);
            logInputEvent("Selected input '%s' failed at startup. No automatic fallback performed.",
                          failed_label.c_str());
        }
    }

    if (!dsp_started) {
        startDspThread();
    }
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
            } else if (ev.type == SDL_MOUSEWHEEL && !settings_window_open_) {
                int mx, my;
                SDL_GetMouseState(&mx, &my);
                if (pointInRect(mx, my, tracks_viewport_)) {
                    int delta = ev.wheel.y;
                    if (ev.wheel.direction == SDL_MOUSEWHEEL_FLIPPED) delta = -delta;
                    tracks_scroll_offset_ -= delta * 32;
                    tracks_scroll_offset_ = std::max(0, tracks_scroll_offset_);
                }
            }
        }

        if (using_replay_input_ && !replay_running_.load() && !replay_finished_notified_) {
            replay_finished_notified_ = true;
            if (settings_.replay_loop) {
                setSettingsStatus("REPLAY LOOP STOPPED", 5000);
                logInputEvent("Replay loop thread stopped.");
            } else {
                setSettingsStatus("REPLAY FINISHED", 5000);
                logInputEvent("Replay file reached EOF.");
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
    SDL_SetHint(SDL_HINT_RENDER_SCALE_QUALITY, "0");
    logInputEvent("SDL initialized (audio driver=%s).",
                  SDL_GetCurrentAudioDriver() ? SDL_GetCurrentAudioDriver() : "none");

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

    SDL_AudioQuit();
    SDL_Delay(static_cast<Uint32>(kLiveReopenSettleMs));
    if (SDL_AudioInit(nullptr) != 0) {
        logInputEvent("SDL_AudioInit failed: %s", SDL_GetError());
        return false;
    }

    logInputEvent("SDL audio subsystem reinitialized (driver=%s).",
                  SDL_GetCurrentAudioDriver() ? SDL_GetCurrentAudioDriver() : "none");
    return true;
}

bool App::initAudioInput() {
    audio::AudioCapture::Config audio_cfg;
    audio_cfg.sample_rate = cfg_.sample_rate;
    audio_cfg.channels = 1;
    audio_cfg.frames_per_buffer = cfg_.hop_size;
    audio_cfg.prefer_queue_capture = input_force_queue_mode_;
    const std::string resolved_input = resolveInputName(selected_input_name_, input_devices_);
    audio_cfg.input_device = resolved_input;
    const std::string resolved_label = inputNameLabel(resolved_input);
    const char* backend_label = audio_cfg.prefer_queue_capture ? "queue" : "callback";

    const uint64_t now_ms = monotonicMs();
    live_switch_started_ms_ = now_ms;
    last_audio_callback_ms_.store(now_ms);
    waiting_for_live_callbacks_.store(true);
    no_callback_nudge_attempts_ = 0;

    active_input_label_ = resolved_label;
    logInputEvent("Opening live input '%s' (rate=%d, frames=%d, backend=%s).",
                  active_input_label_.c_str(),
                  audio_cfg.sample_rate,
                  audio_cfg.frames_per_buffer,
                  backend_label);

    const bool started = audio_capture_.start(audio_cfg,
                                              [this](const float* samples, size_t count) {
                                                  audioSamplesCallback(samples, count);
                                              });
    if (!started) {
        const std::string target = audio_cfg.input_device.empty()
                                       ? "default input device"
                                       : ("input device \"" + resolved_label + "\"");
        std::fprintf(stderr,
                     "Audio capture unavailable on %s (%s).\n",
                     target.c_str(),
                     audio_capture_.lastError().c_str());
        logInputEvent("Open failed for '%s': %s",
                      resolved_label.c_str(),
                      audio_capture_.lastError().c_str());
        waiting_for_live_callbacks_.store(false);
        return false;
    }

    logInputEvent("Opened live input '%s' (backend=%s). Waiting for callbacks...",
                  resolved_label.c_str(),
                  audio_capture_.isQueueMode() ? "queue" : "callback");

    return true;
}

bool App::ensureCaptureClockPrimed() {
    if (capture_clock_prime_output_device_ != 0) {
        return true;
    }

    SDL_AudioSpec want{};
    want.freq = cfg_.sample_rate;
    want.format = AUDIO_F32SYS;
    want.channels = 1;
    want.samples = static_cast<Uint16>(cfg_.hop_size);
    want.callback = silenceOutputCallback;
    want.userdata = nullptr;

    SDL_AudioSpec have{};
    capture_clock_prime_output_label_.clear();

    auto tryOpenOutput = [&](const char* device_name, const char* label) -> bool {
        const SDL_AudioDeviceID dev = SDL_OpenAudioDevice(device_name, SDL_FALSE, &want, &have, 0);
        if (dev == 0) {
            return false;
        }
        capture_clock_prime_output_device_ = dev;
        capture_clock_prime_output_label_ = label ? label : "DEFAULT";
        SDL_PauseAudioDevice(capture_clock_prime_output_device_, 0);
        logInputEvent("Capture clock prime output opened '%s' (id=%u, rate=%d).",
                      capture_clock_prime_output_label_.c_str(),
                      static_cast<unsigned>(capture_clock_prime_output_device_),
                      have.freq);
        return true;
    };

    if (tryOpenOutput(nullptr, "DEFAULT")) {
        return true;
    }

    const int out_count = SDL_GetNumAudioDevices(SDL_FALSE);
    for (int i = 0; i < out_count; ++i) {
        const char* name = SDL_GetAudioDeviceName(i, SDL_FALSE);
        if (!name || !name[0]) {
            continue;
        }
        if (tryOpenOutput(name, name)) {
            return true;
        }
    }

    logInputEvent("Capture clock prime output open failed: %s", SDL_GetError());
    return false;
}

void App::releaseCaptureClockPrime() {
    if (capture_clock_prime_output_device_ != 0) {
        logInputEvent("Capture clock prime output closing '%s' (id=%u).",
                      capture_clock_prime_output_label_.empty() ? "DEFAULT" : capture_clock_prime_output_label_.c_str(),
                      static_cast<unsigned>(capture_clock_prime_output_device_));
        SDL_PauseAudioDevice(capture_clock_prime_output_device_, 1);
        SDL_CloseAudioDevice(capture_clock_prime_output_device_);
        capture_clock_prime_output_device_ = 0;
    }
    capture_clock_prime_output_label_.clear();
}

void App::initDecoderPool() {
    size_t workers = std::thread::hardware_concurrency();
    if (workers == 0) {
        workers = 4;
    }
    if (!settings_.replay_input_path.empty()) {
        workers = 1;
    }
    workers = std::clamp(workers, static_cast<size_t>(1), static_cast<size_t>(12));

    decoder_pool_.start(workers, [this](const decoder::DecodeUpdate& update) {
        decode_updates_.push(update);
    });
    logInputEvent("Decoder backend active: bayes_seq_v1 (workers=%zu).", workers);
}

void App::shutdown() {
    running_.store(false);

    if (!settings_file_path_.empty()) {
        savePersistedSettings();
    }

    stopDspThread();
    stopDemoThread();
    stopReplayThread();
    audio_capture_.stop();
    releaseCaptureClockPrime();
    stopInputRecorder();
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

    const bool first_after_open = waiting_for_live_callbacks_.exchange(false);
    const uint64_t now_ms = monotonicMs();
    last_audio_callback_ms_.store(now_ms);
    if (first_after_open) {
        const uint64_t elapsed_ms = (now_ms > live_switch_started_ms_)
                                        ? (now_ms - live_switch_started_ms_)
                                        : 0;
        no_callback_nudge_attempts_ = 0;
        no_callback_cold_reopen_attempts_ = 0;
        logInputEvent("Received first callback for '%s' after %llums (backend=%s).",
                      active_input_label_.c_str(),
                      static_cast<unsigned long long>(elapsed_ms),
                      audio_capture_.isQueueMode() ? "queue" : "callback");
    }

    const size_t pushed = audio_ring_.push(samples, count);
    if (pushed < count) {
        dropped_input_samples_.fetch_add(count - pushed);
    }

    if (recording_enabled_ && record_running_.load()) {
        const size_t rec_pushed = record_ring_.push(samples, count);
        if (rec_pushed < count) {
            dropped_record_samples_.fetch_add(count - rec_pushed);
        }
    }
}

void App::startInputRecorder() {
    recording_enabled_ = false;
    record_running_.store(false);
    dropped_record_samples_.store(0);
    written_record_samples_.store(0);
    record_output_path_.clear();
    record_ring_.clear();

    if (!settings_.record_input_samples) {
        return;
    }

    std::filesystem::path out_path = settings_.record_output_path;
    if (out_path.empty()) {
        out_path = "projectmorse_capture.f32";
    }

    std::error_code ec;
    if (!out_path.parent_path().empty()) {
        std::filesystem::create_directories(out_path.parent_path(), ec);
    }

    record_stream_.open(out_path, std::ios::binary | std::ios::trunc);
    if (!record_stream_.is_open()) {
        setSettingsStatus("REC FAILED: CANNOT OPEN FILE", 6000);
        logInputEvent("Input recorder failed to open '%s'.", out_path.string().c_str());
        return;
    }

    record_output_path_ = out_path.string();
    record_running_.store(true);
    recording_enabled_ = true;
    record_thread_ = std::thread(&App::inputRecorderLoop, this);
    logInputEvent("Input recorder armed: writing float32 samples to '%s'.",
                  record_output_path_.c_str());
    setSettingsStatus("REC ON: " + record_output_path_, 3500);
}

void App::stopInputRecorder() {
    record_running_.store(false);
    if (record_thread_.joinable()) {
        record_thread_.join();
    }

    if (record_stream_.is_open()) {
        record_stream_.flush();
        record_stream_.close();
    }

    if (recording_enabled_) {
        logInputEvent("Input recorder stopped: file='%s' samples=%llu dropped=%llu",
                      record_output_path_.c_str(),
                      static_cast<unsigned long long>(written_record_samples_.load()),
                      static_cast<unsigned long long>(dropped_record_samples_.load()));
    }

    recording_enabled_ = false;
}

void App::inputRecorderLoop() {
    std::vector<float> chunk(8192, 0.0f);

    while (record_running_.load() || record_ring_.size() > 0) {
        const size_t popped = record_ring_.pop(chunk.data(), chunk.size());
        if (popped == 0) {
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
            continue;
        }

        record_stream_.write(reinterpret_cast<const char*>(chunk.data()),
                             static_cast<std::streamsize>(popped * sizeof(float)));
        if (!record_stream_.good()) {
            logInputEvent("Input recorder write failed for '%s'.",
                          record_output_path_.c_str());
            record_running_.store(false);
            break;
        }
        written_record_samples_.fetch_add(static_cast<uint64_t>(popped));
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
    std::vector<float> detector_row(static_cast<size_t>(waterfall_width_), -120.0f);
    std::vector<float> detector_row_smoothed(static_cast<size_t>(waterfall_width_), -120.0f);
    std::vector<float> waterfall_spectrum_db;
    std::vector<float> display_raw_row(static_cast<size_t>(waterfall_width_), -120.0f);
    bool detector_row_ready = false;

    std::vector<DspTrack> tracks;
    tracks.reserve(static_cast<size_t>(cfg_.max_tracks));
    std::vector<PendingSpawn> pending_spawns;
    pending_spawns.reserve(static_cast<size_t>(cfg_.max_tracks * 3));
    int next_track_id = 1;

    uint64_t frame_index = 0;
    uint64_t last_dsp_summary_ms = 0;

    while (dsp_running_.load()) {
        if (replay_reset_requested_.exchange(false)) {
            logInputEvent("Replay loop boundary: resetting DSP/decoder state.");
            pending.clear();
            tracks.clear();
            pending_spawns.clear();
            next_track_id = 1;
            frame_index = 0;

            detector_row_ready = false;
            std::fill(detector_row.begin(), detector_row.end(), -120.0f);
            std::fill(detector_row_smoothed.begin(), detector_row_smoothed.end(), -120.0f);
            std::fill(display_raw_row.begin(), display_raw_row.end(), -120.0f);

            audio_ring_.clear();
            decode_updates_.clear();
            decoder_pool_.stop();
            initDecoderPool();

            {
                std::lock_guard<std::mutex> lock(carrier_visual_mutex_);
                carrier_visuals_.clear();
            }
            dsp_peak_count_.store(0);
            dsp_track_count_.store(0);
            dsp_observation_count_.store(0);
            tracks_scroll_offset_ = 0;
        }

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

            if (!detector_row_ready) {
                detector_row = band_row;
                detector_row_ready = true;
            } else {
                for (size_t i = 0; i < band_row.size(); ++i) {
                    const float prev = detector_row[i];
                    const float current = band_row[i];
                    if (current >= prev) {
                        detector_row[i] = std::min(current, prev + kDetectorTransientRiseCapDb);
                    } else {
                        detector_row[i] = prev + (kDetectorTransientFallAlpha * (current - prev));
                    }
                }
            }

            if (detector_row.size() >= 3) {
                detector_row_smoothed[0] = detector_row[0];
                for (size_t i = 1; i + 1 < detector_row.size(); ++i) {
                    detector_row_smoothed[i] = (0.20f * detector_row[i - 1]) +
                                               (0.60f * detector_row[i]) +
                                               (0.20f * detector_row[i + 1]);
                }
                detector_row_smoothed[detector_row.size() - 1] = detector_row[detector_row.size() - 1];
            } else {
                detector_row_smoothed = detector_row;
            }

            const float detector_noise_floor_db = estimateNoiseFloor(detector_row_smoothed);
            if (waterfall_model_) {
                if (pending.size() >= static_cast<size_t>(waterfall_fft_size_)) {
                    const size_t wfs = static_cast<size_t>(waterfall_fft_size_);
                    for (size_t i = 0; i < wfs; ++i) {
                        waterfall_windowed_[i] = pending[i] * waterfall_bh_window_[i];
                    }
                    waterfall_fft_engine_.computeMagnitudeDbRaw(waterfall_windowed_.data(), waterfall_spectrum_db);

                    const int wf_local_max_bin = std::max(1, waterfall_fft_end_bin_ - waterfall_fft_start_bin_);
                    for (size_t i = 0; i < display_raw_row.size(); ++i) {
                        const float idx_f = waterfall_fft_index_map_[i];
                        const int idx_lo = std::clamp(static_cast<int>(std::floor(idx_f)), 0, wf_local_max_bin);
                        const int idx_hi = std::clamp(idx_lo + 1, 0, wf_local_max_bin);
                        const float frac = std::clamp(idx_f - static_cast<float>(idx_lo), 0.0f, 1.0f);

                        const int bin_lo = waterfall_fft_start_bin_ + idx_lo;
                        const int bin_hi = waterfall_fft_start_bin_ + idx_hi;
                        const float v_lo = waterfall_spectrum_db[static_cast<size_t>(bin_lo)];
                        const float v_hi = waterfall_spectrum_db[static_cast<size_t>(bin_hi)];
                        display_raw_row[i] = v_lo + (frac * (v_hi - v_lo));
                    }
                } else {
                    display_raw_row = band_row;
                }

                const float display_noise_floor_db = estimateNoiseFloor(display_raw_row);
                const float display_gain_db = waterfall_gain_db_runtime_.load();
                const float display_min_db = display_noise_floor_db - kWaterfallDisplayNoiseBelowDb + display_gain_db;
                const float display_max_db = display_min_db + kWaterfallDisplaySpanDb;
                waterfall_model_->setRange(display_min_db, display_max_db);
                waterfall_model_->pushRow(display_raw_row);
            }
            const auto peaks = detectPeaks(detector_row_smoothed, detector_noise_floor_db);
            auto observations = updateTrackers(peaks,
                                               detector_noise_floor_db,
                                               frame_index,
                                               tracks,
                                               pending_spawns,
                                               next_track_id);

            // Per-track narrowband envelope demod on the latest hop window.
            const size_t hop = static_cast<size_t>(cfg_.hop_size);
            if (!observations.empty() &&
                pending.size() >= hop &&
                cfg_.sample_rate > 0) {
                const float* hop_samples = pending.data() + (static_cast<size_t>(cfg_.fft_size) - hop);
                const float sample_rate_f = static_cast<float>(cfg_.sample_rate);
                const float two_pi = 2.0f * static_cast<float>(M_PI);
                const auto toneEnvelope = [&](float freq_hz) -> float {
                    if (freq_hz < 40.0f || freq_hz > (sample_rate_f * 0.5f - 40.0f)) {
                        return 1e-12f;
                    }

                    const float omega = two_pi * (freq_hz / sample_rate_f);
                    const float cos_step = std::cos(omega);
                    const float sin_step = std::sin(omega);
                    float c = 1.0f;
                    float s = 0.0f;
                    float acc_i = 0.0f;
                    float acc_q = 0.0f;
                    for (size_t i = 0; i < hop; ++i) {
                        const float x = hop_samples[i];
                        acc_i += x * c;
                        acc_q += x * s;

                        const float next_c = c * cos_step - s * sin_step;
                        const float next_s = s * cos_step + c * sin_step;
                        c = next_c;
                        s = next_s;
                    }

                    const float mag = std::sqrt(acc_i * acc_i + acc_q * acc_q) / static_cast<float>(hop);
                    if (!std::isfinite(mag) || mag <= 0.0f) {
                        return 1e-12f;
                    }
                    return mag;
                };

                for (auto& t : tracks) {
                    float tuned_freq_hz = t.freq_hz;
                    float best_env = toneEnvelope(tuned_freq_hz);
                    if (t.snr_db >= 10.0f) {
                        for (int bin_off = -kTrackChannelizerHalfBins;
                             bin_off <= kTrackChannelizerHalfBins;
                             ++bin_off) {
                            if (bin_off == 0) {
                                continue;
                            }
                            const float candidate_hz =
                                std::clamp(t.freq_hz + (static_cast<float>(bin_off) * kTrackChannelizerStepHz),
                                           cfg_.passband_low_hz,
                                           cfg_.passband_high_hz);
                            const float env = toneEnvelope(candidate_hz);
                            if (env > best_env) {
                                best_env = env;
                                tuned_freq_hz = candidate_hz;
                            }
                        }
                    }
                    const float demod_freq_hz =
                        ((1.0f - kTrackChannelizerRetuneAlpha) * t.freq_hz) +
                        (kTrackChannelizerRetuneAlpha * tuned_freq_hz);
                    const float omega = two_pi * (demod_freq_hz / sample_rate_f);
                    const float cos_step = std::cos(omega);
                    const float sin_step = std::sin(omega);
                    float phase = t.demod_phase;
                    float c = std::cos(phase);
                    float s = std::sin(phase);
                    float i_lp = t.demod_i_lp;
                    float q_lp = t.demod_q_lp;
                    float env_sum = 0.0f;
                    for (size_t i = 0; i < hop; ++i) {
                        const float x = hop_samples[i];
                        const float i_mix = x * c;
                        const float q_mix = -x * s;
                        i_lp += kTrackDemodIQLpAlpha * (i_mix - i_lp);
                        q_lp += kTrackDemodIQLpAlpha * (q_mix - q_lp);
                        env_sum += std::sqrt(i_lp * i_lp + q_lp * q_lp);

                        const float next_c = c * cos_step - s * sin_step;
                        const float next_s = s * cos_step + c * sin_step;
                        c = next_c;
                        s = next_s;
                    }
                    phase = std::fmod(phase + (omega * static_cast<float>(hop)), two_pi);
                    if (phase < 0.0f) {
                        phase += two_pi;
                    }
                    t.demod_phase = phase;
                    t.demod_i_lp = i_lp;
                    t.demod_q_lp = q_lp;
                    const float iq_env = std::max(1e-12f, env_sum / static_cast<float>(hop));
                    const float signal_env = std::max(1e-12f, (0.90f * iq_env) + (0.10f * best_env));

                    const float noise_l_env = toneEnvelope(demod_freq_hz - kTrackDemodNoiseOffsetHz);
                    const float noise_h_env = toneEnvelope(demod_freq_hz + kTrackDemodNoiseOffsetHz);
                    const float noise_env = std::max(1e-12f, 0.5f * (noise_l_env + noise_h_env));

                    if (t.demod_signal_ema <= 0.0f) {
                        t.demod_signal_ema = signal_env;
                    } else {
                        t.demod_signal_ema = ((1.0f - kTrackDemodSignalAlpha) * t.demod_signal_ema) +
                                             (kTrackDemodSignalAlpha * signal_env);
                    }
                    if (t.demod_noise_ema <= 0.0f) {
                        t.demod_noise_ema = noise_env;
                    } else {
                        t.demod_noise_ema = ((1.0f - kTrackDemodNoiseAlpha) * t.demod_noise_ema) +
                                            (kTrackDemodNoiseAlpha * noise_env);
                    }

                    const float safe_noise = std::max(1e-12f, t.demod_noise_ema);
                    float refined_snr_db = 20.0f * std::log10(std::max(1e-12f, t.demod_signal_ema / safe_noise));
                    if (!std::isfinite(refined_snr_db)) {
                        refined_snr_db = t.snr_db;
                    } else {
                        refined_snr_db = std::clamp(refined_snr_db, -20.0f, 50.0f);
                    }
                    t.snr_db = refined_snr_db;

                    // Per-hop instantaneous SNR (no signal EMA) for keying decisions.
                    // The demod EMA decays too slowly to resolve inter-element gaps
                    // at typical CW speeds; the Bayes decoder provides its own
                    // temporal smoothing via the posterior update.
                    float instant = 20.0f * std::log10(std::max(1e-12f, signal_env / safe_noise));
                    if (!std::isfinite(instant)) {
                        instant = refined_snr_db;
                    } else {
                        instant = std::clamp(instant, -20.0f, 50.0f);
                    }
                    t.instant_snr_db = instant;
                }

                for (auto& obs : observations) {
                    for (const auto& t : tracks) {
                        if (t.id == obs.track_id) {
                            // Feed decoder with instantaneous per-hop SNR so that
                            // key-off transitions are detected within 1-2 frames
                            // instead of being smeared by the demod signal EMA.
                            obs.snr_db = t.instant_snr_db;
                            break;
                        }
                    }
                }
            }
            decoder_pool_.submit(observations);

            std::vector<CarrierVisual> overlay;
            overlay.reserve(tracks.size());
            for (const auto& t : tracks) {
                if (t.missed_frames > kWaterfallOverlayMissedFrames) {
                    continue;
                }
                overlay.push_back(CarrierVisual{
                    t.id,
                    t.freq_hz,
                    t.snr_db,
                    t.missed_frames
                });
            }
            {
                std::lock_guard<std::mutex> lock(carrier_visual_mutex_);
                carrier_visuals_ = std::move(overlay);
            }
            dsp_peak_count_.store(static_cast<int>(peaks.size()));
            dsp_track_count_.store(static_cast<int>(tracks.size()));
            dsp_observation_count_.store(static_cast<int>(observations.size()));

            const uint64_t now_ms = monotonicMs();
            if (last_dsp_summary_ms == 0 || (now_ms - last_dsp_summary_ms) >= kDspSummaryLogIntervalMs) {
                std::string top_peaks = "none";
                if (!peaks.empty()) {
                    top_peaks.clear();
                    const size_t top_n = std::min<size_t>(3, peaks.size());
                    for (size_t i = 0; i < top_n; ++i) {
                        char token[72];
                        std::snprintf(token,
                                      sizeof(token),
                                      "%s%.0fHz/%0.1fdB",
                                      i == 0 ? "" : " | ",
                                      peaks[i].freq_hz,
                                      peaks[i].snr_db);
                        top_peaks += token;
                    }
                }

                logDetectEvent("DSP frame=%llu noise=%0.1fdB peaks=%zu tracks=%zu obs=%zu top=%s",
                               static_cast<unsigned long long>(frame_index),
                               detector_noise_floor_db,
                               peaks.size(),
                               tracks.size(),
                               observations.size(),
                               top_peaks.c_str());
                last_dsp_summary_ms = now_ms;
            }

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

bool App::startReplayThread() {
    if (replay_running_.load()) {
        return true;
    }
    if (settings_.replay_input_path.empty()) {
        logInputEvent("Replay start requested with empty input path.");
        return false;
    }

    std::ifstream probe(settings_.replay_input_path, std::ios::binary);
    if (!probe.is_open()) {
        logInputEvent("Replay file open failed: '%s'.",
                      settings_.replay_input_path.c_str());
        return false;
    }
    probe.seekg(0, std::ios::end);
    const std::streamoff bytes = probe.tellg();
    if (bytes <= 0) {
        logInputEvent("Replay file '%s' is empty.", settings_.replay_input_path.c_str());
        return false;
    }

    replay_finished_notified_ = false;
    replay_running_.store(true);
    replay_thread_ = std::thread(&App::replayLoop, this);
    return true;
}

void App::stopReplayThread() {
    replay_running_.store(false);
    if (replay_thread_.joinable()) {
        replay_thread_.join();
    }
}

void App::replayLoop() {
    std::ifstream input(settings_.replay_input_path, std::ios::binary);
    if (!input.is_open()) {
        logInputEvent("Replay thread failed to open '%s'.", settings_.replay_input_path.c_str());
        replay_running_.store(false);
        return;
    }

    const size_t chunk_samples = static_cast<size_t>(std::max(64, cfg_.hop_size));
    std::vector<float> chunk(chunk_samples, 0.0f);
    auto next_tick = std::chrono::steady_clock::now();
    replay_reset_requested_.store(false);

    while (replay_running_.load()) {
        input.read(reinterpret_cast<char*>(chunk.data()),
                   static_cast<std::streamsize>(chunk.size() * sizeof(float)));
        const std::streamsize got_bytes = input.gcount();
        const size_t got_samples = got_bytes > 0
                                       ? static_cast<size_t>(got_bytes) / sizeof(float)
                                       : 0;

        if (got_samples == 0) {
            if (settings_.replay_loop) {
                input.clear();
                input.seekg(0, std::ios::beg);
                if (!input.good()) {
                    logInputEvent("Replay loop seek failed for '%s'.",
                                  settings_.replay_input_path.c_str());
                    break;
                }
                replay_reset_requested_.store(true);
                const uint64_t wait_deadline_ms = monotonicMs() + 1200;
                while (replay_running_.load() &&
                       replay_reset_requested_.load() &&
                       monotonicMs() < wait_deadline_ms) {
                    std::this_thread::sleep_for(std::chrono::milliseconds(1));
                }
                if (replay_reset_requested_.load()) {
                    logInputEvent("Replay loop reset wait timed out; continuing.");
                }
                next_tick = std::chrono::steady_clock::now();
                continue;
            }
            break;
        }

        audioSamplesCallback(chunk.data(), got_samples);

        const auto delta = std::chrono::microseconds(
            static_cast<int64_t>((static_cast<uint64_t>(got_samples) * 1000000ULL) /
                                 static_cast<uint64_t>(cfg_.sample_rate)));
        next_tick += delta;
        std::this_thread::sleep_until(next_tick);
    }

    replay_running_.store(false);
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
    if (row_db.size() < 5) {
        return peaks;
    }

    const float bin_hz = static_cast<float>(cfg_.sample_rate) / static_cast<float>(cfg_.fft_size);

    for (size_t i = 2; i + 2 < row_db.size(); ++i) {
        const float v = row_db[i];
        if (v < noise_floor_db + kPeakThresholdDb) {
            continue;
        }
        if (v < row_db[i - 1] || v < row_db[i + 1]) {
            continue;
        }
        const float shoulder_db = std::max(row_db[i - 2], row_db[i + 2]);
        if ((v - shoulder_db) < kPeakLocalProminenceDb) {
            continue;
        }

        Peak peak;
        const int fft_bin = fft_start_bin_ + static_cast<int>(i);
        peak.freq_hz = static_cast<float>(fft_bin) * bin_hz;
        peak.snr_db = v - noise_floor_db;

        const float width_floor_db = std::max(noise_floor_db + (kPeakThresholdDb * 0.55f), v - 10.0f);
        size_t left = i;
        while (left > 0 && row_db[left - 1] >= width_floor_db) {
            --left;
        }
        size_t right = i;
        while ((right + 1) < row_db.size() && row_db[right + 1] >= width_floor_db) {
            ++right;
        }
        const float width_bins = static_cast<float>((right - left) + 1);
        peak.width_hz = width_bins * bin_hz;
        peaks.push_back(peak);
    }

    std::sort(peaks.begin(), peaks.end(), [](const Peak& a, const Peak& b) {
        return a.snr_db > b.snr_db;
    });

    std::vector<Peak> filtered;
    filtered.reserve(std::min(kPeakCap, peaks.size()));
    for (const auto& peak : peaks) {
        bool too_close = false;
        for (const auto& kept : filtered) {
            if (std::fabs(kept.freq_hz - peak.freq_hz) < kPeakMinSeparationHz) {
                too_close = true;
                break;
            }
        }
        if (too_close) {
            continue;
        }
        filtered.push_back(peak);
        if (filtered.size() >= kPeakCap) {
            break;
        }
    }

    return filtered;
}

std::vector<decoder::CarrierObservation> App::updateTrackers(const std::vector<Peak>& peaks,
                                                             float noise_floor_db,
                                                             uint64_t frame_index,
                                                             std::vector<DspTrack>& tracks,
                                                             std::vector<PendingSpawn>& pending_spawns,
                                                             int& next_track_id) {
    (void)noise_floor_db;
    for (auto& track : tracks) {
        track.seen = false;
    }
    for (auto& pending : pending_spawns) {
        pending.seen_this_frame = false;
    }

    const bool lock_enabled = channel_lock_enabled_.load();
    const float lock_hz = channel_lock_hz_.load();
    int lock_track_id = channel_lock_track_id_.load();

    std::vector<decoder::CarrierObservation> out;
    out.reserve(peaks.size() + tracks.size());

    const auto spawn_track_from_peak = [&](const Peak& peak, int confirm_hits, bool immediate) {
        DspTrack t;
        t.id = next_track_id++;
        t.freq_hz = peak.freq_hz;
        t.snr_db = peak.snr_db;
        t.seen = true;
        t.missed_frames = 0;
        tracks.push_back(t);

        logDetectEvent("TRACK_NEW id=%d freq=%0.1fHz snr=%0.1fdB width=%0.1fHz confirm=%d immediate=%d frame=%llu",
                       t.id,
                       t.freq_hz,
                       t.snr_db,
                       peak.width_hz,
                       confirm_hits,
                       immediate ? 1 : 0,
                       static_cast<unsigned long long>(frame_index));

        out.push_back({t.id, t.freq_hz, t.snr_db, frame_index});
    };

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
        } else if (peak.snr_db >= kTrackSpawnSnrDb && static_cast<int>(tracks.size()) < cfg_.max_tracks) {
            if (peak.width_hz > kPeakSpawnMaxWidthHz) {
                continue;
            }
            if (lock_enabled && std::fabs(peak.freq_hz - lock_hz) > kChannelLockSpawnWindowHz) {
                continue;
            }
            bool shadowed_by_dominant = false;
            for (const auto& existing : tracks) {
                if (existing.missed_frames > kTrackOffObsMaxMissedFrames) {
                    continue;
                }
                const float diff = std::fabs(existing.freq_hz - peak.freq_hz);
                if (diff < kTrackSpawnGuardHz) {
                    shadowed_by_dominant = true;
                    break;
                }
                if (diff > kTrackSpawnSuppressWindowHz) {
                    continue;
                }
                if (existing.snr_db < kTrackSpawnSuppressDominantSnrDb) {
                    continue;
                }
                if ((existing.snr_db - peak.snr_db) >= kTrackSpawnSuppressSnrGapDb) {
                    shadowed_by_dominant = true;
                    break;
                }
            }
            if (shadowed_by_dominant) {
                continue;
            }

            const bool strong_narrow_immediate =
                (peak.snr_db >= kTrackSpawnImmediateSnrDb) &&
                (peak.width_hz <= kTrackSpawnImmediateMaxWidthHz);
            const bool warmup_immediate =
                (frame_index <= kTrackSpawnWarmupFrames) &&
                (peak.snr_db >= kTrackSpawnWarmupSnrDb) &&
                (peak.width_hz <= kPeakSpawnMaxWidthHz);
            if (strong_narrow_immediate || warmup_immediate) {
                spawn_track_from_peak(peak, 1, true);
                continue;
            }

            int pending_idx = -1;
            float pending_best_diff = kPendingSpawnMatchHz;
            for (size_t i = 0; i < pending_spawns.size(); ++i) {
                if (pending_spawns[i].seen_this_frame) {
                    continue;
                }
                const float diff = std::fabs(pending_spawns[i].freq_hz - peak.freq_hz);
                if (diff < pending_best_diff) {
                    pending_best_diff = diff;
                    pending_idx = static_cast<int>(i);
                }
            }

            if (pending_idx >= 0) {
                auto& pending_track = pending_spawns[static_cast<size_t>(pending_idx)];
                pending_track.seen_this_frame = true;
                pending_track.last_frame = frame_index;
                pending_track.hits = std::min(pending_track.hits + 1, 255);
                pending_track.freq_hz = (0.72f * pending_track.freq_hz) + (0.28f * peak.freq_hz);
                pending_track.snr_db = (0.72f * pending_track.snr_db) + (0.28f * peak.snr_db);

                if (pending_track.hits >= kPendingSpawnMinHits &&
                    static_cast<int>(tracks.size()) < cfg_.max_tracks) {
                    Peak promoted = peak;
                    promoted.freq_hz = pending_track.freq_hz;
                    promoted.snr_db = pending_track.snr_db;
                    spawn_track_from_peak(promoted, pending_track.hits, false);
                    pending_spawns.erase(pending_spawns.begin() + static_cast<std::ptrdiff_t>(pending_idx));
                }
            } else if (pending_spawns.size() < kPendingSpawnMaxEntries) {
                PendingSpawn pending_track;
                pending_track.freq_hz = peak.freq_hz;
                pending_track.snr_db = peak.snr_db;
                pending_track.hits = 1;
                pending_track.last_frame = frame_index;
                pending_track.seen_this_frame = true;
                pending_spawns.push_back(pending_track);
            }
        }
    }

    for (auto it = pending_spawns.begin(); it != pending_spawns.end();) {
        const uint64_t age_frames = (frame_index >= it->last_frame) ? (frame_index - it->last_frame) : 0;
        if (age_frames > kPendingSpawnMaxGapFrames) {
            it = pending_spawns.erase(it);
        } else {
            ++it;
        }
    }

    for (auto& t : tracks) {
        if (t.seen) {
            continue;
        }

        t.missed_frames++;
        if (t.missed_frames <= kTrackOffObsMaxMissedFrames) {
            out.push_back({t.id, t.freq_hz, -120.0f, frame_index});
        }
    }

    if (lock_enabled) {
        int best_id = 0;
        float best_diff = kChannelLockTrackAssignHz;
        for (const auto& t : tracks) {
            const float diff = std::fabs(t.freq_hz - lock_hz);
            if (diff < best_diff) {
                best_diff = diff;
                best_id = t.id;
            }
        }
        lock_track_id = best_id;
        channel_lock_track_id_.store(lock_track_id);
    } else if (lock_track_id != 0) {
        channel_lock_track_id_.store(0);
        lock_track_id = 0;
    }

    if (lock_enabled) {
        if (lock_track_id == 0) {
            out.clear();
        } else {
            out.erase(std::remove_if(out.begin(),
                                     out.end(),
                                     [lock_track_id](const decoder::CarrierObservation& obs) {
                                         return obs.track_id != lock_track_id;
                                     }),
                      out.end());
        }
    }

    for (auto it = tracks.begin(); it != tracks.end();) {
        if (it->missed_frames > kTrackMaxMissedFrames) {
            logDetectEvent("TRACK_DROP id=%d freq=%0.1fHz last_snr=%0.1fdB missed=%d frame=%llu",
                           it->id,
                           it->freq_hz,
                           it->snr_db,
                           it->missed_frames,
                           static_cast<unsigned long long>(frame_index));
            it = tracks.erase(it);
        } else {
            ++it;
        }
    }

    return out;
}

void App::drainDecodeUpdates() {
    decoder::DecodeUpdate update;
    const uint32_t now_ms = SDL_GetTicks();
    while (decode_updates_.tryPop(update)) {
        auto& slot = track_display_[update.track_id];
        const std::string previous_text = slot.text;
        slot.freq_hz = update.freq_hz;
        slot.snr_db = update.snr_db;
        slot.wpm = update.wpm;
        slot.confidence = std::clamp(update.confidence, 0.0f, 1.0f);
        slot.text = update.text;
        slot.full_text = update.text;
        if (slot.full_text.size() > kTrackFullTextMaxChars) {
            slot.full_text.erase(0, slot.full_text.size() - kTrackFullTextMaxChars);
        }
        slot.updated_ms = now_ms;

        if (update.text.empty() || update.text == previous_text) {
            continue;
        }

        const size_t text_len = update.text.size();
        if (text_len < kDecodeLogMinChars) {
            continue;
        }

        size_t last_len = 0;
        if (const auto it = decode_log_last_len_.find(update.track_id); it != decode_log_last_len_.end()) {
            last_len = it->second;
        }
        uint32_t last_ms = 0;
        if (const auto it = decode_log_last_ms_.find(update.track_id); it != decode_log_last_ms_.end()) {
            last_ms = it->second;
        }

        const bool grew = text_len >= (last_len + kDecodeLogGrowthChars);
        const bool timed_out = (last_ms == 0) || ((now_ms - last_ms) >= kDecodeLogMinIntervalMs);
        if (!grew && !timed_out) {
            continue;
        }

        std::string tail = update.text;
        if (tail.size() > kDecodeLogTailChars) {
            tail = tail.substr(tail.size() - kDecodeLogTailChars);
        }

        logDetectEvent("DECODE id=%d freq=%0.1fHz snr=%0.1fdB wpm=%0.1f conf=%0.2f text='%s'",
                       update.track_id,
                       update.freq_hz,
                       update.snr_db,
                       update.wpm,
                       slot.confidence,
                       tail.c_str());
        decode_log_last_len_[update.track_id] = text_len;
        decode_log_last_ms_[update.track_id] = now_ms;
    }
}

void App::pruneOldTrackDisplays(uint32_t now_ms) {
    constexpr uint32_t kStaleMs = 25000;
    for (auto it = track_display_.begin(); it != track_display_.end();) {
        if (now_ms > it->second.updated_ms && (now_ms - it->second.updated_ms) > kStaleMs) {
            decode_log_last_ms_.erase(it->first);
            decode_log_last_len_.erase(it->first);
            it = track_display_.erase(it);
        } else {
            ++it;
        }
    }
}

void App::monitorLiveInput() {
    if (using_demo_input_ || using_replay_input_ || !waiting_for_live_callbacks_.load()) {
        return;
    }

    const uint64_t now = monotonicMs();
    if (now <= live_switch_started_ms_ || (now - live_switch_started_ms_) <= kLiveCallbackTimeoutMs) {
        return;
    }

    waiting_for_live_callbacks_.store(false);
    if (last_audio_callback_ms_.load() > live_switch_started_ms_) {
        logInputEvent("Callback arrived during timeout handling for '%s'; keeping stream active.",
                      active_input_label_.c_str());
        return;
    }
    logInputEvent("No callbacks received for '%s' within timeout.",
                  active_input_label_.c_str());

    const int device_status = audio_capture_.deviceStatus();
    const uint32_t queued_bytes = audio_capture_.queuedAudioBytes();
    logInputEvent("Timeout diagnostics: status=%d queued_bytes=%u",
                  device_status,
                  static_cast<unsigned>(queued_bytes));

    if (no_callback_nudge_attempts_ < kNoCallbackNudgeMaxAttempts) {
        ++no_callback_nudge_attempts_;
        if (audio_capture_.nudge(kNoCallbackNudgeSettleMs)) {
            const uint64_t retry_start_ms = monotonicMs();
            live_switch_started_ms_ = retry_start_ms;
            last_audio_callback_ms_.store(retry_start_ms);
            waiting_for_live_callbacks_.store(true);
            setSettingsStatus("NO CALLBACKS - RETRYING STREAM", 3500);
            logInputEvent("Applied stream nudge %d/%d and re-armed callback wait.",
                          no_callback_nudge_attempts_,
                          kNoCallbackNudgeMaxAttempts);
            return;
        }
        logInputEvent("Stream nudge %d/%d failed: %s",
                      no_callback_nudge_attempts_,
                      kNoCallbackNudgeMaxAttempts,
                      audio_capture_.lastError().c_str());
    }

    if (!input_force_queue_mode_) {
        input_force_queue_mode_ = true;
        no_callback_nudge_attempts_ = 0;
        no_callback_cold_reopen_attempts_ = 0;
        logInputEvent("Selected input '%s' produced no callbacks in callback mode; retrying queued capture backend.",
                      selectedInputLabel().c_str());
        audio_capture_.stop();
        if (initAudioInput()) {
            setSettingsStatus("NO CALLBACKS - SWITCHED TO QUEUE BACKEND", 4500);
            logInputEvent("Queued capture backend retry applied for selected input '%s'.",
                          selectedInputLabel().c_str());
            return;
        }
        logInputEvent("Queued capture backend retry failed for selected input '%s'.",
                      selectedInputLabel().c_str());
    }

#ifndef _WIN32
    if (!capture_clock_prime_attempted_) {
        capture_clock_prime_attempted_ = true;
        logInputEvent("Selected input '%s' still stalled. Trying duplex clock prime output.",
                      selectedInputLabel().c_str());
        if (ensureCaptureClockPrimed()) {
            audio_capture_.stop();
            if (initAudioInput()) {
                setSettingsStatus("NO CALLBACKS - CLOCK PRIME RETRY", 4500);
                logInputEvent("Clock-prime retry applied for selected input '%s'.",
                              selectedInputLabel().c_str());
                return;
            }
            logInputEvent("Clock-prime retry failed to reopen selected input '%s'.",
                          selectedInputLabel().c_str());
        }
    }
#endif

    if (no_callback_cold_reopen_attempts_ < kNoCallbackColdReopenMaxAttempts) {
        ++no_callback_cold_reopen_attempts_;
        logInputEvent("Selected input '%s' stalled. Attempting cold reopen %d/%d.",
                      selectedInputLabel().c_str(),
                      no_callback_cold_reopen_attempts_,
                      kNoCallbackColdReopenMaxAttempts);
        audio_capture_.stop();
        if (initAudioInput()) {
            setSettingsStatus("NO CALLBACKS - RETRYING SELECTED INPUT", 4000);
            logInputEvent("Cold reopen applied for selected input.");
            return;
        }
        audio_capture_.stop();
        if (initAudioInput()) {
            setSettingsStatus("NO CALLBACKS - RETRYING SELECTED INPUT", 4000);
            logInputEvent("Cold reopen retry applied for selected input.");
            return;
        }
        logInputEvent("Cold reopen %d/%d failed for selected input '%s'.",
                      no_callback_cold_reopen_attempts_,
                      kNoCallbackColdReopenMaxAttempts,
                      selectedInputLabel().c_str());
    }

    audio_capture_.stop();
    active_input_label_ = "NO INPUT";
    setSettingsStatus("SELECTED INPUT STALLED: " + selectedInputLabel(), 7000);
    logInputEvent("Selected input '%s' stalled (no callbacks); no automatic failover performed.",
                  selectedInputLabel().c_str());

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
    if (using_replay_input_) {
        setSettingsStatus("REPLAY MODE ACTIVE - LIVE APPLY DISABLED", 4500);
        logInputEvent("Apply ignored while replay input is active.");
        return false;
    }

    const bool was_demo = using_demo_input_;
    const std::string selected_canonical = resolveInputName(selected_input_name_, input_devices_);
    const std::string selected_canonical_label = inputNameLabel(selected_canonical);

    logInputEvent("Apply requested. selected='%s' (resolved='%s'), was_demo=%d",
                  selectedInputLabel().c_str(),
                  selected_canonical_label.c_str(),
                  was_demo ? 1 : 0);

    stopDemoThread();
    waiting_for_live_callbacks_.store(false);
    restore_previous_live_on_timeout_ = false;
    previous_live_device_before_apply_.clear();
    no_callback_cold_reopen_attempts_ = 0;
    input_force_queue_mode_ = false;
    capture_clock_prime_attempted_ = false;

    audio_capture_.stop();
    bool apply_opened = initAudioInput();
    if (!apply_opened) {
        logInputEvent("Apply reopen failed on first attempt. Retrying once.");
        audio_capture_.stop();
        apply_opened = initAudioInput();
    }
    if (!apply_opened && !input_force_queue_mode_) {
        input_force_queue_mode_ = true;
        logInputEvent("Apply retry for selected input '%s' with queued capture backend.",
                      selectedInputLabel().c_str());
        audio_capture_.stop();
        apply_opened = initAudioInput();
        if (!apply_opened) {
            logInputEvent("Apply queued-backend reopen failed on first attempt. Retrying once.");
            audio_capture_.stop();
            apply_opened = initAudioInput();
        }
    }

#ifndef _WIN32
    if (!apply_opened && !capture_clock_prime_attempted_) {
        capture_clock_prime_attempted_ = true;
        logInputEvent("Apply selected input '%s' still failed. Trying duplex clock prime output.",
                      selectedInputLabel().c_str());
        if (ensureCaptureClockPrimed()) {
            audio_capture_.stop();
            apply_opened = initAudioInput();
            if (!apply_opened) {
                logInputEvent("Apply retry after clock prime failed once; retrying open once more.");
                audio_capture_.stop();
                apply_opened = initAudioInput();
            }
        }
    }
#endif

    if (apply_opened) {
        using_demo_input_ = false;
        settings_.force_demo_input = false;
        setSettingsStatus("LIVE INPUT: " + active_input_label_);
        logInputEvent("Apply succeeded: live input '%s'.", active_input_label_.c_str());
        return true;
    }

    logInputEvent("Apply failed for selected input '%s'.", selectedInputLabel().c_str());
    (void)was_demo;

    audio_capture_.stop();
    using_demo_input_ = false;
    settings_.force_demo_input = false;
    active_input_label_ = "NO INPUT";
    setSettingsStatus("SELECTED INPUT FAILED: " + selectedInputLabel(), 7000);
    logInputEvent("Selected input '%s' failed; no automatic failover performed.",
                  selectedInputLabel().c_str());
    return false;
}

void App::applyWaterfallDisplayRange() {
    waterfall_gain_db_runtime_.store(settings_.waterfall_gain_db);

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
    return inputNameLabel(normalizeInputName(selected_input_name_));
}

void App::setSettingsStatus(std::string text, uint32_t ttl_ms) {
    settings_status_ = std::move(text);
    settings_status_until_ms_ = SDL_GetTicks() + ttl_ms;
}

void App::toggleDemoMode() {
    if (using_replay_input_) {
        setSettingsStatus("REPLAY MODE ACTIVE - DEMO TOGGLE DISABLED", 4500);
        logInputEvent("Demo toggle ignored while replay input is active.");
        return;
    }

    if (using_demo_input_) {
        settings_.force_demo_input = false;
        logInputEvent("Toggle demo -> attempting live apply.");
        applySelectedInput();
    } else {
        audio_capture_.stop();
        waiting_for_live_callbacks_.store(false);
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

void App::setChannelLock(float freq_hz) {
    const float clamped = std::clamp(freq_hz, cfg_.passband_low_hz, cfg_.passband_high_hz);
    channel_lock_enabled_.store(true);
    channel_lock_hz_.store(clamped);
    channel_lock_track_id_.store(0);

    char msg[96];
    std::snprintf(msg, sizeof(msg), "LOCKED CHANNEL: %0.1F HZ (CLICK AGAIN TO CLEAR)", clamped);
    setSettingsStatus(msg, 4500);
}

void App::clearChannelLock() {
    channel_lock_enabled_.store(false);
    channel_lock_track_id_.store(0);
    setSettingsStatus("CHANNEL LOCK CLEARED", 3500);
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
        return;
    }

    if (channel_lock_enabled_.load() && pointInRect(x, y, panel_clear_lock_button_)) {
        clearChannelLock();
        return;
    }

    if (pointInRect(x, y, ui_layout_.waterfall)) {
        const SDL_Rect wf = ui_layout_.waterfall;
        if (wf.w <= 1) {
            return;
        }

        const float frac = std::clamp(static_cast<float>(x - wf.x) /
                                          static_cast<float>(std::max(1, wf.w - 1)),
                                      0.0f,
                                      1.0f);
        const float freq_hz =
            cfg_.passband_low_hz + frac * (cfg_.passband_high_hz - cfg_.passband_low_hz);

        const bool was_locked = channel_lock_enabled_.load();
        const float prev_hz = channel_lock_hz_.load();
        if (was_locked && std::fabs(prev_hz - freq_hz) <= kChannelLockToggleWindowHz) {
            clearChannelLock();
        } else {
            setChannelLock(freq_hz);
        }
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
    const uint32_t now_ms = SDL_GetTicks();
    int decoded_active = 0;
    float decoded_conf_sum = 0.0f;
    for (const auto& [id, d] : track_display_) {
        (void)id;
        if (d.text.empty()) {
            continue;
        }
        if (now_ms >= d.updated_ms && (now_ms - d.updated_ms) <= kDecodedTrackActiveMs) {
            decoded_active++;
            decoded_conf_sum += std::clamp(d.confidence, 0.0f, 1.0f);
        }
    }
    const int decoded_conf_pct = (decoded_active > 0)
                                     ? static_cast<int>(std::lround((decoded_conf_sum / static_cast<float>(decoded_active)) * 100.0f))
                                     : 0;

    std::string mode = using_demo_input_ ? "INPUT: DEMO" : ("INPUT: " + active_input_label_);
    mode += "   DROP:" + std::to_string(dropped);
    mode += "   DEC:BAYES";
    if (channel_lock_enabled_.load()) {
        char lock_buf[40];
        std::snprintf(lock_buf, sizeof(lock_buf), "   LOCK:%0.0FHZ", channel_lock_hz_.load());
        mode += lock_buf;
    }
    if (font_.measureTextWidth(mode, 1) > (rw - 36)) {
        mode = using_demo_input_ ? "DEMO   DROP:" : "LIVE   DROP:";
        mode += std::to_string(dropped);
        mode += " D:B";
        if (channel_lock_enabled_.load()) {
            char lock_buf[24];
            std::snprintf(lock_buf, sizeof(lock_buf), " L:%0.0F", channel_lock_hz_.load());
            mode += lock_buf;
        }
    }
    font_.drawText(renderer_, 18, 34, mode, SDL_Color{120, 180, 250, 255}, 1);

    std::string stats = "PEAKS:" + std::to_string(std::max(0, dsp_peak_count_.load()));
    stats += "  TRACKS:" + std::to_string(std::max(0, dsp_track_count_.load()));
    stats += "  OBS:" + std::to_string(std::max(0, dsp_observation_count_.load()));
    stats += "  DECODERS:" + std::to_string(decoded_active);
    stats += "  CONF:" + std::to_string(decoded_conf_pct);
    const int stats_w = font_.measureTextWidth(stats, 1);
    if (stats_w < (rw / 2)) {
        font_.drawText(renderer_, rw - 18 - stats_w, 34, stats, SDL_Color{146, 230, 186, 255}, 1);
    } else {
        std::string compact = "T:" + std::to_string(std::max(0, dsp_track_count_.load()));
        compact += " O:" + std::to_string(std::max(0, dsp_observation_count_.load()));
        compact += " D:" + std::to_string(decoded_active);
        compact += " C:" + std::to_string(decoded_conf_pct);
        compact += " P:" + std::to_string(std::max(0, dsp_peak_count_.load()));
        const int compact_w = font_.measureTextWidth(compact, 1);
        font_.drawText(renderer_, rw - 18 - compact_w, 34, compact, SDL_Color{146, 230, 186, 255}, 1);
    }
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
                           : "CLICK WATERFALL TO LOCK. USE CLEAR LOCK BUTTON TO RESUME ALL. CLICK SETTINGS (OR F1). ESC QUITS.";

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

    std::vector<CarrierVisual> overlay;
    {
        std::lock_guard<std::mutex> lock(carrier_visual_mutex_);
        overlay = carrier_visuals_;
    }
    std::sort(overlay.begin(), overlay.end(), [](const CarrierVisual& a, const CarrierVisual& b) {
        return a.snr_db > b.snr_db;
    });
    if (static_cast<int>(overlay.size()) > kWaterfallOverlayTrackCap) {
        overlay.resize(static_cast<size_t>(kWaterfallOverlayTrackCap));
    }

    int mouse_x = 0;
    int mouse_y = 0;
    SDL_GetMouseState(&mouse_x, &mouse_y);
    const bool mouse_inside_waterfall = pointInRect(mouse_x, mouse_y, dst);
    int hovered_marker_id = 0;
    float hovered_marker_freq_hz = 0.0f;
    int hovered_marker_x = 0;
    const std::string* hovered_marker_text = nullptr;
    int hovered_marker_dx = 9999;

    const float passband_span_hz = std::max(1.0f, cfg_.passband_high_hz - cfg_.passband_low_hz);
    const uint32_t now_ms = SDL_GetTicks();
    int vertical_labels_drawn = 0;
    constexpr int kMaxVerticalLabels = 14;
    constexpr int kVerticalGlyphScale = 2;
    constexpr int kVerticalGlyphStep = 13;
    constexpr int kVerticalTextChars = 14;
    for (const auto& marker : overlay) {
        float frac = (marker.freq_hz - cfg_.passband_low_hz) / passband_span_hz;
        frac = std::clamp(frac, 0.0f, 1.0f);
        const int x = dst.x + static_cast<int>(std::lround(frac * static_cast<float>(std::max(1, dst.w - 1))));

        const float age = std::clamp(static_cast<float>(marker.missed_frames) /
                                         static_cast<float>(kWaterfallOverlayMissedFrames),
                                     0.0f,
                                     1.0f);
        const uint8_t r = static_cast<uint8_t>(82.0f - (age * 22.0f));
        const uint8_t g = static_cast<uint8_t>(236.0f - (age * 62.0f));
        const uint8_t b = static_cast<uint8_t>(164.0f - (age * 54.0f));
        const uint8_t a = static_cast<uint8_t>(232.0f - (age * 128.0f));
        SDL_SetRenderDrawColor(renderer_, r, g, b, a);
        SDL_RenderDrawLine(renderer_, x, dst.y + 1, x, dst.y + dst.h - 2);
        if (dst.w > 320) {
            SDL_RenderDrawLine(renderer_, x - 1, dst.y + 1, x - 1, dst.y + dst.h - 2);
            SDL_RenderDrawLine(renderer_, x + 1, dst.y + 1, x + 1, dst.y + dst.h - 2);
        }

        SDL_Rect cap{x - 3, dst.y + 1, 7, 7};
        SDL_RenderFillRect(renderer_, &cap);

        if (mouse_inside_waterfall) {
            const int dx = std::abs(mouse_x - x);
            if (dx <= 5 && dx < hovered_marker_dx) {
                hovered_marker_dx = dx;
                hovered_marker_id = marker.id;
                hovered_marker_freq_hz = marker.freq_hz;
                hovered_marker_x = x;
                hovered_marker_text = nullptr;
                const auto track_it = track_display_.find(marker.id);
                if (track_it != track_display_.end()) {
                    const TrackDisplay& track = track_it->second;
                    if (!track.full_text.empty()) {
                        hovered_marker_text = &track.full_text;
                    } else if (!track.text.empty()) {
                        hovered_marker_text = &track.text;
                    }
                }
            }
        }

        if (dst.w > 260 && marker.missed_frames <= kWaterfallLabelMissedFrames) {
            char label[16];
            std::snprintf(label, sizeof(label), "T%02d", marker.id);
            font_.drawText(renderer_, x + 5, dst.y + 3, label, SDL_Color{178, 250, 210, 255}, 1);

            if (vertical_labels_drawn < kMaxVerticalLabels) {
                const auto track_it = track_display_.find(marker.id);
                if (track_it != track_display_.end()) {
                    const TrackDisplay& track = track_it->second;
                    if (!track.text.empty() &&
                        now_ms >= track.updated_ms &&
                        (now_ms - track.updated_ms) <= kWaterfallTextStaleMs) {
                        const std::string vertical_text = compactDecodedText(track.text, kVerticalTextChars);
                        if (!vertical_text.empty()) {
                            const int x_text = std::clamp(x + 6, dst.x + 4, dst.x + dst.w - 20);
                            int y_text = dst.y + 16 + ((vertical_labels_drawn % 3) * 8);
                            for (char ch : vertical_text) {
                                if (y_text > (dst.y + dst.h - 14)) {
                                    break;
                                }
                                const std::string glyph(1, ch);
                                font_.drawText(renderer_,
                                               x_text,
                                               y_text,
                                               glyph,
                                               SDL_Color{216, 250, 198, static_cast<uint8_t>(235 - (age * 120.0f))},
                                               kVerticalGlyphScale);
                                y_text += kVerticalGlyphStep;
                            }
                            vertical_labels_drawn++;
                        }
                    }
                }
            }
        }
    }

    if (channel_lock_enabled_.load()) {
        const float lock_hz = std::clamp(channel_lock_hz_.load(), cfg_.passband_low_hz, cfg_.passband_high_hz);
        float frac = (lock_hz - cfg_.passband_low_hz) / passband_span_hz;
        frac = std::clamp(frac, 0.0f, 1.0f);
        const int x_lock = dst.x + static_cast<int>(std::lround(frac * static_cast<float>(std::max(1, dst.w - 1))));

        SDL_SetRenderDrawColor(renderer_, 255, 226, 108, 255);
        SDL_RenderDrawLine(renderer_, x_lock, dst.y + 1, x_lock, dst.y + dst.h - 2);
        SDL_SetRenderDrawColor(renderer_, 255, 174, 66, 255);
        SDL_RenderDrawLine(renderer_, x_lock - 1, dst.y + 1, x_lock - 1, dst.y + dst.h - 2);
        SDL_RenderDrawLine(renderer_, x_lock + 1, dst.y + 1, x_lock + 1, dst.y + dst.h - 2);
        char lock_label[24];
        std::snprintf(lock_label, sizeof(lock_label), "LOCK %0.0FHZ", lock_hz);
        font_.drawText(renderer_, std::clamp(x_lock + 6, dst.x + 4, dst.x + dst.w - 86),
                       dst.y + dst.h - 18,
                       lock_label,
                       SDL_Color{255, 231, 142, 255},
                       1);
    }

    if (hovered_marker_id > 0) {
        SDL_SetRenderDrawColor(renderer_, 255, 243, 156, 255);
        SDL_RenderDrawLine(renderer_, hovered_marker_x, dst.y + 1, hovered_marker_x, dst.y + dst.h - 2);

        if (hovered_marker_text && !hovered_marker_text->empty()) {
            constexpr int kTipPad = 6;
            constexpr int kTipTitleH = 14;
            constexpr int kTipLineH = 12;
            constexpr size_t kTipMaxLines = 7;
            const int tip_w = std::clamp(dst.w / 2, 220, 460);
            const size_t tip_cols = static_cast<size_t>(std::max(24, (tip_w - (kTipPad * 2)) / 6));

            std::string hover_text = normalizeDecodedText(*hovered_marker_text);
            if (hover_text.empty()) {
                hover_text = *hovered_marker_text;
            }
            std::vector<std::string> wrapped =
                wrapMonospaceText(hover_text, tip_cols, kTipMaxLines + 1);
            bool truncated = false;
            if (wrapped.size() > kTipMaxLines) {
                wrapped.resize(kTipMaxLines);
                truncated = true;
            }
            if (wrapped.empty()) {
                wrapped.emplace_back("(NO DECODED TEXT)");
            }

            const int tip_h =
                (kTipPad * 2) + kTipTitleH + (static_cast<int>(wrapped.size()) * kTipLineH) + (truncated ? kTipLineH : 0);
            int tip_x = mouse_x + 12;
            int tip_y = mouse_y + 12;
            if (tip_x + tip_w > dst.x + dst.w - 4) {
                tip_x = mouse_x - tip_w - 12;
            }
            if (tip_y + tip_h > dst.y + dst.h - 4) {
                tip_y = mouse_y - tip_h - 12;
            }
            tip_x = std::clamp(tip_x, dst.x + 4, dst.x + dst.w - tip_w - 4);
            tip_y = std::clamp(tip_y, dst.y + 4, dst.y + dst.h - tip_h - 4);

            SDL_Rect tip_rect{tip_x, tip_y, tip_w, tip_h};
            SDL_SetRenderDrawBlendMode(renderer_, SDL_BLENDMODE_BLEND);
            SDL_SetRenderDrawColor(renderer_, 6, 10, 16, 238);
            SDL_RenderFillRect(renderer_, &tip_rect);
            SDL_SetRenderDrawColor(renderer_, 90, 146, 208, 255);
            SDL_RenderDrawRect(renderer_, &tip_rect);

            char tip_title[96];
            std::snprintf(tip_title,
                          sizeof(tip_title),
                          "TRACK T%02d %4.0FHZ",
                          hovered_marker_id,
                          hovered_marker_freq_hz);
            font_.drawText(renderer_, tip_rect.x + kTipPad, tip_rect.y + kTipPad, tip_title, SDL_Color{160, 228, 255, 255}, 1);

            int ty = tip_rect.y + kTipPad + kTipTitleH;
            for (const auto& line : wrapped) {
                font_.drawText(renderer_, tip_rect.x + kTipPad, ty, line, SDL_Color{235, 240, 245, 255}, 1);
                ty += kTipLineH;
            }
            if (truncated) {
                font_.drawText(renderer_, tip_rect.x + kTipPad, ty, "...", SDL_Color{172, 186, 204, 255}, 1);
            }
        }
    }

    const int label_y = std::max(kHeaderHeight + 4, dst.y - 22);
    std::string wf_label = "WATERFALL 300-3300 HZ  |  CW DETECTORS: ";
    wf_label += std::to_string(std::max(0, dsp_track_count_.load()));
    font_.drawText(renderer_, dst.x, label_y, wf_label, SDL_Color{175, 220, 255, 255}, 1);
}

void App::renderTrackPanel() {
    SDL_Rect panel = ui_layout_.panel;
    SDL_SetRenderDrawColor(renderer_, 14, 18, 28, 255);
    SDL_RenderFillRect(renderer_, &panel);

    SDL_SetRenderDrawColor(renderer_, 60, 76, 102, 255);
    SDL_RenderDrawRect(renderer_, &panel);

    font_.drawText(renderer_, panel.x + 10, panel.y + 10,
                   "CW TRACKS + LIKELIHOOD", SDL_Color{255, 223, 140, 255}, 1);
    const bool lock_enabled = channel_lock_enabled_.load();
    if (lock_enabled) {
        const std::string clear_lock_label = "CLEAR LOCK";
        const int button_w = std::max(88, font_.measureTextWidth(clear_lock_label, 1) + 14);
        panel_clear_lock_button_ = SDL_Rect{
            panel.x + panel.w - button_w - 10,
            panel.y + 8,
            button_w,
            20
        };
        SDL_SetRenderDrawColor(renderer_, 88, 126, 176, 255);
        SDL_RenderFillRect(renderer_, &panel_clear_lock_button_);
        SDL_SetRenderDrawColor(renderer_, 118, 164, 220, 255);
        SDL_RenderDrawRect(renderer_, &panel_clear_lock_button_);
        font_.drawText(renderer_,
                       panel_clear_lock_button_.x + 7,
                       panel_clear_lock_button_.y + 7,
                       clear_lock_label,
                       SDL_Color{234, 245, 255, 255},
                       1);

        char lock_line[96];
        const int lock_track = channel_lock_track_id_.load();
        char track_label[12];
        if (lock_track > 0) {
            std::snprintf(track_label, sizeof(track_label), "%d", lock_track);
        } else {
            std::snprintf(track_label, sizeof(track_label), "--");
        }
        std::snprintf(lock_line,
                      sizeof(lock_line),
                      "LOCKED: %0.0FHZ  TRACK:%s",
                      channel_lock_hz_.load(),
                      track_label);
        font_.drawText(renderer_, panel.x + 10, panel.y + 20, lock_line, SDL_Color{255, 231, 142, 255}, 1);
    } else {
        panel_clear_lock_button_ = SDL_Rect{0, 0, 0, 0};
    }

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

    struct LikelyRow {
        int id = 0;
        float score = 0.0f;
        std::string tags;
        std::string text;
        std::string full_text;
        TrackDisplay display;
    };

    std::vector<LikelyRow> likely_rows;
    likely_rows.reserve(rows.size());
    for (const auto& row : rows) {
        const std::string& source_text = row.display.full_text.empty() ? row.display.text : row.display.full_text;
        LikelyCwScore score = scoreLikelyCwText(source_text, row.display.snr_db, row.display.wpm);
        const float confidence = std::clamp(row.display.confidence, 0.0f, 1.0f);
        const bool has_keyword_hit = score.matched_patterns > 0;
        const bool strong_generic = score.score >= 7.0f &&
                                    row.display.snr_db >= 8.5f &&
                                    score.normalized_text.size() >= 8 &&
                                    confidence >= 0.55f;
        if (has_keyword_hit && confidence < 0.30f) {
            continue;
        }
        if (!has_keyword_hit && !strong_generic) {
            continue;
        }
        if (has_keyword_hit && score.has_strong_keyword && score.score < 4.6f) {
            continue;
        }
        if (has_keyword_hit && !score.has_strong_keyword && score.score < 6.6f) {
            continue;
        }
        if (!has_keyword_hit && score.score < 7.0f) {
            continue;
        }
        if (score.match_tags.empty()) {
            score.match_tags = "GEN";
        }
        likely_rows.push_back(LikelyRow{
            row.id,
            score.score,
            score.match_tags,
            score.normalized_text,
            score.normalized_text,
            row.display
        });
    }

    std::sort(likely_rows.begin(), likely_rows.end(), [](const LikelyRow& a, const LikelyRow& b) {
        if (a.score != b.score) {
            return a.score > b.score;
        }
        return a.display.updated_ms > b.display.updated_ms;
    });

    const int content_top = panel.y + (lock_enabled ? 46 : 34);
    const int content_bottom = panel.y + panel.h - 12;
    const int content_h = std::max(0, content_bottom - content_top);
    int likely_h = std::clamp(content_h / 4, 56, 100);
    if (content_h < 210) {
        likely_h = std::max(56, content_h / 2);
    }
    const int likely_top = content_top;
    const int min_likely_bottom = std::min(content_bottom, likely_top + 40);
    const int max_likely_bottom = std::max(min_likely_bottom, content_bottom - 44);
    const int likely_bottom = std::clamp(likely_top + likely_h, min_likely_bottom, max_likely_bottom);

    const int max_chars = std::max(8, (panel.w - 20) / 6);
    const auto fitRight = [max_chars](const std::string& text) {
        if (static_cast<int>(text.size()) <= max_chars) {
            return text;
        }
        return text.substr(text.size() - static_cast<size_t>(max_chars));
    };
    const auto fitLeft = [max_chars](const std::string& text) {
        if (static_cast<int>(text.size()) <= max_chars) {
            return text;
        }
        return text.substr(0, static_cast<size_t>(max_chars));
    };

    int mouse_x = 0;
    int mouse_y = 0;
    SDL_GetMouseState(&mouse_x, &mouse_y);
    const bool mouse_inside_panel = pointInRect(mouse_x, mouse_y, panel);
    int hovered_track_id = 0;
    const std::string* hovered_full_text = nullptr;
    SDL_Rect hovered_row_rect{0, 0, 0, 0};

    font_.drawText(renderer_, panel.x + 10, likely_top, "LIKELY VALID CW", SDL_Color{146, 230, 186, 255}, 1);
    int y = likely_top + 14;
    const int likely_row_h = 28;
    const int max_likely_rows = std::max(1, (likely_bottom - y) / likely_row_h);
    int likely_shown = 0;
    for (const auto& row : likely_rows) {
        if (likely_shown >= max_likely_rows) {
            break;
        }

        const SDL_Rect row_rect{panel.x + 8, y - 1, panel.w - 16, likely_row_h - 1};
        const bool row_hovered = mouse_inside_panel && pointInRect(mouse_x, mouse_y, row_rect);
        if (row_hovered) {
            hovered_track_id = row.id;
            hovered_full_text = &row.full_text;
            hovered_row_rect = row_rect;
            SDL_SetRenderDrawBlendMode(renderer_, SDL_BLENDMODE_BLEND);
            SDL_SetRenderDrawColor(renderer_, 48, 74, 108, 155);
            SDL_RenderFillRect(renderer_, &row_rect);
            SDL_SetRenderDrawColor(renderer_, 84, 128, 184, 210);
            SDL_RenderDrawRect(renderer_, &row_rect);
        }

        char meta_line[192];
        std::snprintf(meta_line,
                      sizeof(meta_line),
                      "T%02d SC%0.1f CF%02d %4.0fHZ HIT:%s",
                      row.id,
                      row.score,
                      static_cast<int>(std::lround(std::clamp(row.display.confidence, 0.0f, 1.0f) * 99.0f)),
                      row.display.freq_hz,
                      row.tags.c_str());
        font_.drawText(renderer_,
                       panel.x + 10,
                       y,
                       fitLeft(meta_line),
                       row_hovered ? SDL_Color{168, 228, 255, 255} : SDL_Color{118, 204, 244, 255},
                       1);
        y += 14;

        font_.drawText(renderer_,
                       panel.x + 10,
                       y,
                       fitRight(row.text),
                       row_hovered ? SDL_Color{255, 252, 225, 255} : SDL_Color{232, 238, 244, 255},
                       1);
        y += 14;
        likely_shown++;
    }
    if (likely_shown == 0) {
        std::vector<CarrierVisual> carriers;
        {
            std::lock_guard<std::mutex> lock(carrier_visual_mutex_);
            carriers = carrier_visuals_;
        }
        std::sort(carriers.begin(), carriers.end(), [](const CarrierVisual& a, const CarrierVisual& b) {
            return a.snr_db > b.snr_db;
        });

        int fy = likely_top + 16;
        int shown_raw = 0;
        for (const auto& c : carriers) {
            if (shown_raw >= 3) {
                break;
            }
            if (c.missed_frames > 2) {
                continue;
            }
            char line[128];
            std::snprintf(line,
                          sizeof(line),
                          "T%02d RAW %4.0fHZ SNR %0.1f (NO TEXT)",
                          c.id,
                          c.freq_hz,
                          c.snr_db);
            font_.drawText(renderer_, panel.x + 10, fy, fitLeft(line), SDL_Color{118, 204, 244, 255}, 1);
            fy += 14;
            shown_raw++;
        }

        if (shown_raw == 0) {
            font_.drawText(renderer_, panel.x + 10, likely_top + 16,
                           "NO STRONG CW CANDIDATES YET",
                           SDL_Color{118, 128, 142, 255},
                           1);
        }
    }

    SDL_SetRenderDrawColor(renderer_, 52, 68, 96, 255);
    SDL_RenderDrawLine(renderer_,
                       panel.x + 8,
                       likely_bottom,
                       panel.x + panel.w - 8,
                       likely_bottom);

    const int tracks_top = likely_bottom + 8;
    font_.drawText(renderer_, panel.x + 10, tracks_top, "ALL ACTIVE TRACKS", SDL_Color{255, 223, 140, 255}, 1);
    const int track_row_h = 32;

    tracks_viewport_ = {panel.x, tracks_top + 14, panel.w, content_bottom - (tracks_top + 14)};
    SDL_RenderSetClipRect(renderer_, &tracks_viewport_);

    y = tracks_top + 14 - tracks_scroll_offset_;

    int shown = 0;
    for (const auto& row : rows) {
        const int row_bottom = y + track_row_h;
        if (row_bottom < tracks_viewport_.y) {
            y += track_row_h;
            shown++;
            continue;
        }
        if (y > tracks_viewport_.y + tracks_viewport_.h) {
            y += track_row_h;
            shown++;
            continue;
        }

        const SDL_Rect row_rect{panel.x + 8, y - 1, panel.w - 16, track_row_h - 1};
        const bool row_hovered = mouse_inside_panel && pointInRect(mouse_x, mouse_y, row_rect)
                                 && pointInRect(mouse_x, mouse_y, tracks_viewport_);
        if (row_hovered) {
            hovered_track_id = row.id;
            hovered_full_text = row.display.full_text.empty() ? &row.display.text : &row.display.full_text;
            hovered_row_rect = row_rect;
            SDL_SetRenderDrawBlendMode(renderer_, SDL_BLENDMODE_BLEND);
            SDL_SetRenderDrawColor(renderer_, 48, 74, 108, 155);
            SDL_RenderFillRect(renderer_, &row_rect);
            SDL_SetRenderDrawColor(renderer_, 84, 128, 184, 210);
            SDL_RenderDrawRect(renderer_, &row_rect);
        }

        char line[256];
        std::snprintf(line, sizeof(line),
                      "T%02d  %5.0fHZ  SNR %4.1F  %4.1FWPM  CF%02d",
                      row.id,
                      row.display.freq_hz,
                      row.display.snr_db,
                      row.display.wpm,
                      static_cast<int>(std::lround(std::clamp(row.display.confidence, 0.0f, 1.0f) * 99.0f)));
        font_.drawText(renderer_,
                       panel.x + 10,
                       y,
                       fitLeft(line),
                       row_hovered ? SDL_Color{168, 228, 255, 255} : SDL_Color{125, 205, 255, 255},
                       1);
        y += 14;

        const std::string& source_text = row.display.full_text.empty() ? row.display.text : row.display.full_text;
        std::string text = normalizeDecodedText(source_text);
        if (text.empty()) {
            text = source_text;
        }
        text = fitRight(text);
        font_.drawText(renderer_,
                       panel.x + 10,
                       y,
                       text,
                       row_hovered ? SDL_Color{255, 252, 225, 255} : SDL_Color{235, 240, 245, 255},
                       1);
        y += 18;
        shown++;
    }

    SDL_RenderSetClipRect(renderer_, nullptr);

    const int total_tracks_height = static_cast<int>(rows.size()) * track_row_h;
    const int visible_height = tracks_viewport_.h;
    tracks_scroll_offset_ = std::clamp(tracks_scroll_offset_, 0, std::max(0, total_tracks_height - visible_height));

    if (hovered_full_text && !hovered_full_text->empty()) {
        constexpr int kTipPad = 6;
        constexpr int kTipTitleH = 14;
        constexpr int kTipLineH = 12;
        constexpr size_t kTipMaxLines = 8;
        const int tip_w = std::max(160, panel.w - 16);
        const size_t tip_cols = static_cast<size_t>(std::max(20, (tip_w - (kTipPad * 2)) / 6));

        std::vector<std::string> wrapped =
            wrapMonospaceText(*hovered_full_text, tip_cols, kTipMaxLines + 1);
        bool truncated = false;
        if (wrapped.size() > kTipMaxLines) {
            wrapped.resize(kTipMaxLines);
            truncated = true;
        }
        if (wrapped.empty()) {
            wrapped.emplace_back("(NO DECODED TEXT)");
        }

        const int tip_h =
            (kTipPad * 2) + kTipTitleH + (static_cast<int>(wrapped.size()) * kTipLineH) + (truncated ? kTipLineH : 0);
        const int tip_x = panel.x + 8;
        int tip_y = hovered_row_rect.y + hovered_row_rect.h + 4;
        if (tip_y + tip_h > panel.y + panel.h - 8) {
            tip_y = hovered_row_rect.y - tip_h - 4;
        }
        tip_y = std::clamp(tip_y, panel.y + 28, panel.y + panel.h - tip_h - 8);

        SDL_Rect tip_rect{tip_x, tip_y, tip_w, tip_h};
        SDL_SetRenderDrawBlendMode(renderer_, SDL_BLENDMODE_BLEND);
        SDL_SetRenderDrawColor(renderer_, 6, 10, 16, 238);
        SDL_RenderFillRect(renderer_, &tip_rect);
        SDL_SetRenderDrawColor(renderer_, 90, 146, 208, 255);
        SDL_RenderDrawRect(renderer_, &tip_rect);

        char tip_title[96];
        std::snprintf(tip_title, sizeof(tip_title), "TRACK T%02d FULL CW TEXT", hovered_track_id);
        font_.drawText(renderer_,
                       tip_rect.x + kTipPad,
                       tip_rect.y + kTipPad,
                       tip_title,
                       SDL_Color{160, 228, 255, 255},
                       1);

        int ty = tip_rect.y + kTipPad + kTipTitleH;
        for (const auto& line_text : wrapped) {
            font_.drawText(renderer_, tip_rect.x + kTipPad, ty, line_text, SDL_Color{235, 240, 245, 255}, 1);
            ty += kTipLineH;
        }
        if (truncated) {
            font_.drawText(renderer_, tip_rect.x + kTipPad, ty, "...", SDL_Color{172, 186, 204, 255}, 1);
        }
    }

    if (shown == 0) {
        font_.drawText(renderer_, panel.x + 10, tracks_top + 18,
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

    font_.drawText(renderer_,
                   x,
                   ui.gain_down_button.y - 10,
                   "DECODER BACKEND: BAYES",
                   SDL_Color{132, 171, 214, 255},
                   1);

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
