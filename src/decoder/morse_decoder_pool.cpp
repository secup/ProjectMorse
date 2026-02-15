#include "projectmorse/decoder/morse_decoder_pool.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <utility>

namespace projectmorse::decoder {

namespace {

constexpr float kMinPulseSnrDb = 9.8f;
constexpr int kMinPulseFrames = 3;
constexpr float kSnrEmaAlpha = 0.18f;
constexpr float kFramesPerSecond = 100.0f;  // 10 ms hop.

constexpr float kAdaptiveMinSpreadDb = 8.0f;
constexpr float kSnrFloorRiseAlpha = 0.025f;
constexpr float kSnrPeakFallAlpha = 0.008f;
constexpr int kKeyOnDebounceFrames = 1;
constexpr int kKeyOffDebounceFrames = 1;
// Matched filter bypassed: the Bayes posterior with instantaneous per-hop SNR
// already provides temporal smoothing via its transition model.  Any causal
// lookback here delays key-off detection and causes inter-element gaps to
// merge at typical CW speeds (≥15 WPM).
constexpr std::array<float, 5> kMatchedPulseTaps{{0.0f, 0.0f, 0.0f, 0.0f, 1.0f}};
constexpr float kMatchedPulseTapNorm = 1.0f;
constexpr size_t kBeamWidth = 4;
constexpr size_t kBeamMaxSymbolLen = 6;
constexpr float kBeamBranchFloor = 0.05f;
constexpr float kCharConfidenceMargin = 0.22f;
constexpr float kCharFallbackScoreFloor = 0.30f;
constexpr float kConfidenceEmaAlpha = 0.28f;
constexpr float kConfidenceNoSignalDecay = 0.985f;
constexpr float kBayesObsMid = 0.42f;
constexpr float kBayesObsSlope = 7.5f;
constexpr float kBayesEnterProb = 0.60f;
constexpr float kBayesExitProb = 0.40f;
constexpr float kBayesMinTransitionProb = 0.008f;
constexpr float kBayesMaxTransitionProb = 0.22f;
constexpr float kBayesNoSignalObsOn = 0.05f;
constexpr float kScoreTieEpsilon = 1e-4f;

const std::unordered_map<std::string, char>& morseMap() {
    static const std::unordered_map<std::string, char> kMap = {
        {".-", 'A'},    {"-...", 'B'},  {"-.-.", 'C'},  {"-..", 'D'},
        {".", 'E'},     {"..-.", 'F'},  {"--.", 'G'},   {"....", 'H'},
        {"..", 'I'},    {".---", 'J'},  {"-.-", 'K'},   {".-..", 'L'},
        {"--", 'M'},    {"-.", 'N'},    {"---", 'O'},   {".--.", 'P'},
        {"--.-", 'Q'},  {".-.", 'R'},   {"...", 'S'},   {"-", 'T'},
        {"..-", 'U'},   {"...-", 'V'},  {".--", 'W'},   {"-..-", 'X'},
        {"-.--", 'Y'},  {"--..", 'Z'},
        {"-----", '0'}, {".----", '1'}, {"..---", '2'}, {"...--", '3'},
        {"....-", '4'}, {".....", '5'}, {"-....", '6'}, {"--...", '7'},
        {"---..", '8'}, {"----.", '9'},
        {".-.-.-", '.'},{"--..--", ','},{"..--..", '?'},{"-..-.", '/'},
        {"-....-", '-'}, {".-..-.", '"'}, {"-.--.", '('}, {"-.--.-", ')'},
        {".-.-.", '+'}, {"-...-", '='}, {"---...", ':'}
    };
    return kMap;
}

bool bayesTraceEnabled() {
    static const bool kEnabled = []() {
        const char* env = std::getenv("PM_BAYES_TRACE");
        if (!env || env[0] == '\0') {
            return false;
        }
        return env[0] != '0';
    }();
    return kEnabled;
}

int bayesTraceTrackId() {
    static const int kTrackId = []() {
        const char* env = std::getenv("PM_BAYES_TRACE_TRACK");
        if (!env || env[0] == '\0') {
            return 0;
        }
        return std::atoi(env);
    }();
    return kTrackId;
}

bool shouldTraceTrack(int track_id) {
    if (!bayesTraceEnabled()) {
        return false;
    }
    const int trace_track = bayesTraceTrackId();
    return trace_track == 0 || trace_track == track_id;
}

}  // namespace

MorseDecoderPool::~MorseDecoderPool() {
    stop();
}

void MorseDecoderPool::start(size_t worker_count, UpdateCallback callback) {
    stop();

    if (worker_count == 0) {
        worker_count = 1;
    }

    callback_ = std::move(callback);
    workers_.clear();
    workers_.resize(worker_count);

    running_.store(true);
    for (size_t i = 0; i < workers_.size(); ++i) {
        workers_[i] = std::make_unique<Worker>();
        workers_[i]->thread = std::thread(&MorseDecoderPool::workerLoop, this, i);
    }
}

void MorseDecoderPool::stop() {
    running_.store(false);

    for (auto& worker_ptr : workers_) {
        if (!worker_ptr) {
            continue;
        }
        worker_ptr->cv.notify_all();
    }

    for (auto& worker_ptr : workers_) {
        if (!worker_ptr) {
            continue;
        }
        if (worker_ptr->thread.joinable()) {
            worker_ptr->thread.join();
        }
        std::lock_guard<std::mutex> lock(worker_ptr->mutex);
        worker_ptr->queue.clear();
        worker_ptr->states.clear();
    }

    workers_.clear();
    callback_ = {};
}

void MorseDecoderPool::submit(const std::vector<CarrierObservation>& observations) {
    if (!running_.load() || workers_.empty()) {
        return;
    }

    for (const auto& obs : observations) {
        const size_t idx = static_cast<size_t>(std::abs(obs.track_id)) % workers_.size();
        auto& worker = *workers_[idx];
        {
            std::lock_guard<std::mutex> lock(worker.mutex);
            worker.queue.push_back(obs);
        }
        worker.cv.notify_one();
    }
}

void MorseDecoderPool::workerLoop(size_t worker_index) {
    auto& worker = *workers_[worker_index];

    while (running_.load()) {
        CarrierObservation obs;
        {
            std::unique_lock<std::mutex> lock(worker.mutex);
            worker.cv.wait(lock, [this, &worker] {
                return !running_.load() || !worker.queue.empty();
            });

            if (!running_.load() && worker.queue.empty()) {
                return;
            }

            if (worker.queue.empty()) {
                continue;
            }

            obs = worker.queue.front();
            worker.queue.pop_front();
        }

        processObservation(worker_index, obs);
    }
}

void MorseDecoderPool::processObservation(size_t worker_index, const CarrierObservation& obs) {
    auto& state = workers_[worker_index]->states[obs.track_id];
    const bool trace = shouldTraceTrack(obs.track_id);
    const bool prev_key_down = state.key_down;

    if (state.last_frame > 0 && obs.frame_index > state.last_frame + 1) {
        const uint64_t missing = obs.frame_index - state.last_frame - 1;
        if (state.key_down) {
            state.on_frames += static_cast<int>(missing);
        } else {
            state.off_frames += static_cast<int>(missing);
        }
    }

    const bool has_valid_snr = obs.snr_db > -100.0f;
    if (has_valid_snr) {
        if (state.snr_ema_db < -100.0f) {
            state.snr_ema_db = obs.snr_db;
        } else {
            state.snr_ema_db = ((1.0f - kSnrEmaAlpha) * state.snr_ema_db) + (kSnrEmaAlpha * obs.snr_db);
        }

        if (state.snr_floor_db < -100.0f) {
            // The first observation arrives during key-on (track was born
            // from a detected peak).  Setting the floor to the signal level
            // would zero the residual and make the entire first dit
            // invisible to the keying detector.  Offset by the minimum
            // spread so the first element is immediately detectable.
            state.snr_floor_db = obs.snr_db - kAdaptiveMinSpreadDb;
        } else if (obs.snr_db < state.snr_floor_db) {
            state.snr_floor_db = obs.snr_db;
        } else {
            state.snr_floor_db += kSnrFloorRiseAlpha * (obs.snr_db - state.snr_floor_db);
        }

        if (state.snr_peak_db < -100.0f) {
            state.snr_peak_db = obs.snr_db;
        } else if (obs.snr_db > state.snr_peak_db) {
            state.snr_peak_db = obs.snr_db;
        } else {
            state.snr_peak_db += kSnrPeakFallAlpha * (obs.snr_db - state.snr_peak_db);
        }

        if (state.snr_peak_db < (state.snr_floor_db + 1.0f)) {
            state.snr_peak_db = state.snr_floor_db + 1.0f;
        }
    } else {
        state.decode_confidence *= kConfidenceNoSignalDecay;
    }

    const float floor_db = (state.snr_floor_db > -100.0f)
                               ? state.snr_floor_db
                               : std::max(0.0f, state.snr_ema_db - kAdaptiveMinSpreadDb);
    const float peak_db = (state.snr_peak_db > -100.0f)
                              ? state.snr_peak_db
                              : std::max(floor_db + kAdaptiveMinSpreadDb, state.snr_ema_db);
    const float spread_db = std::max(kAdaptiveMinSpreadDb, peak_db - floor_db);

    if (has_valid_snr) {
        // Drive keying from near-instantaneous per-track SNR so key up/down
        // transitions are not stretched by long EMA tails.
        const float residual = std::max(0.0f, obs.snr_db - floor_db);
        state.matched_hist[static_cast<size_t>(state.matched_hist_pos)] = residual;
        state.matched_hist_pos = (state.matched_hist_pos + 1) % static_cast<int>(state.matched_hist.size());
        state.matched_hist_count =
            std::min(static_cast<int>(state.matched_hist.size()), state.matched_hist_count + 1);

        float matched_residual = residual;
        if (state.matched_hist_count == static_cast<int>(state.matched_hist.size())) {
            matched_residual = 0.0f;
            const int oldest = state.matched_hist_pos;
            for (size_t i = 0; i < kMatchedPulseTaps.size(); ++i) {
                const int idx = (oldest + static_cast<int>(i)) % static_cast<int>(state.matched_hist.size());
                matched_residual += state.matched_hist[static_cast<size_t>(idx)] * kMatchedPulseTaps[i];
            }
            matched_residual /= kMatchedPulseTapNorm;
        }
        state.matched_metric_db = floor_db + matched_residual;
    } else if (state.matched_metric_db > -100.0f) {
        state.matched_metric_db -= 1.6f;
    }

    if (state.matched_metric_db < -120.0f) {
        state.matched_metric_db = -120.0f;
    }
    const float snr_for_keying = has_valid_snr ? state.matched_metric_db : -120.0f;

    const float residual_db = std::max(0.0f, snr_for_keying - floor_db);
    const float residual_norm = std::clamp(residual_db / spread_db, 0.0f, 1.6f);
    const float obs_x = (residual_norm - kBayesObsMid) * kBayesObsSlope;
    float p_obs_on = 1.0f / (1.0f + std::exp(-obs_x));
    if (!has_valid_snr) {
        p_obs_on = kBayesNoSignalObsOn;
    }
    p_obs_on = std::clamp(p_obs_on, 0.001f, 0.999f);

    const float dot = std::max(2.0f, state.dot_frames);
    const float p_on_to_off = std::clamp(1.0f / (3.0f * dot),
                                         kBayesMinTransitionProb,
                                         kBayesMaxTransitionProb);
    const float p_off_to_on = std::clamp(1.0f / (3.8f * dot),
                                         kBayesMinTransitionProb,
                                         kBayesMaxTransitionProb);

    const float prev_on = std::clamp(state.bayes_p_on, 0.001f, 0.999f);
    const float pred_on = std::clamp((prev_on * (1.0f - p_on_to_off)) +
                                         ((1.0f - prev_on) * p_off_to_on),
                                     0.001f,
                                     0.999f);
    const float likelihood_on = p_obs_on;
    const float likelihood_off = 1.0f - p_obs_on;
    const float post_num = pred_on * likelihood_on;
    const float post_den = post_num + ((1.0f - pred_on) * likelihood_off);
    const float post_on = (post_den > 1e-9f) ? (post_num / post_den) : pred_on;
    state.bayes_p_on = std::clamp(post_on, 0.001f, 0.999f);

    const bool wants_key_down = state.key_down
                                    ? (state.bayes_p_on >= kBayesExitProb)
                                    : (state.bayes_p_on >= kBayesEnterProb);

    DecodeUpdate pending_update;
    bool emit = false;
    if (state.key_down) {
        if (wants_key_down) {
            state.key_off_streak = 0;
            state.key_on_streak = 0;
            state.on_frames++;
            state.off_frames = 0;
            state.pulse_peak_snr_db = std::max(state.pulse_peak_snr_db, snr_for_keying);
        } else {
            state.key_off_streak++;
            if (state.key_off_streak >= kKeyOffDebounceFrames) {
                addSymbolFromPulse(state, state.pulse_peak_snr_db);
                state.key_down = false;
                state.off_frames = 1;
                state.on_frames = 0;
                state.pulse_peak_snr_db = -120.0f;
                state.char_committed_this_gap = false;
                state.word_committed_this_gap = false;
                state.key_off_streak = 0;
                state.key_on_streak = 0;
            } else {
                // Hold key-down state across short posterior dips.
                state.on_frames++;
            }
        }
    } else {
        if (wants_key_down) {
            state.key_on_streak++;
            state.key_off_streak = 0;
            if (state.key_on_streak >= kKeyOnDebounceFrames) {
                maybeFinalizeGap(state, obs, emit ? nullptr : &pending_update);
                if (!pending_update.text.empty()) {
                    emit = true;
                }

                state.key_down = true;
                state.on_frames = 1;
                state.off_frames = 0;
                state.pulse_peak_snr_db = snr_for_keying;
                state.char_committed_this_gap = false;
                state.word_committed_this_gap = false;
                state.key_on_streak = 0;
            } else {
                state.off_frames++;
            }
        } else {
            state.key_on_streak = 0;
            state.off_frames++;
        }

        DecodeUpdate update{};
        maybeFinalizeGap(state, obs, &update);
        if (!update.text.empty()) {
            pending_update = std::move(update);
            emit = true;
        }
    }

    state.last_frame = obs.frame_index;
    state.last_freq_hz = obs.freq_hz;
    state.last_snr_db = obs.snr_db;

    if (emit && callback_) {
        pending_update.track_id = obs.track_id;
        pending_update.freq_hz = obs.freq_hz;
        pending_update.snr_db = obs.snr_db;
        pending_update.wpm = estimateWpm(state.dot_frames);
        pending_update.confidence = std::clamp(state.decode_confidence, 0.0f, 1.0f);
        callback_(pending_update);
    }

    if (trace) {
        const bool key_toggled = prev_key_down != state.key_down;
        const bool periodic = (obs.frame_index % 16ULL) == 0ULL;
        if (key_toggled || emit || periodic) {
            std::fprintf(stderr,
                         "[ProjectMorse/Bayes] id=%d frame=%llu snr=%0.1f floor=%0.1f peak=%0.1f "
                         "obs_on=%0.2f p_on=%0.2f key=%d on=%d off=%d dot=%0.1f dah=%0.1f text='%s'\n",
                         obs.track_id,
                         static_cast<unsigned long long>(obs.frame_index),
                         obs.snr_db,
                         floor_db,
                         peak_db,
                         p_obs_on,
                         state.bayes_p_on,
                         state.key_down ? 1 : 0,
                         state.on_frames,
                         state.off_frames,
                         state.dot_frames,
                         state.dah_frames,
                         state.text.c_str());
        }
    }
}

void MorseDecoderPool::maybeFinalizeGap(CarrierState& state,
                                        const CarrierObservation& obs,
                                        DecodeUpdate* out) {
    if (!out) {
        return;
    }

    const float dot = std::max(2.0f, state.dot_frames);
    const int char_gap = std::max(2, static_cast<int>(std::lround(2.2f * dot)));
    const int word_gap = std::max(5, static_cast<int>(std::lround(5.2f * dot)));

    if (!state.beam.empty() && !state.char_committed_this_gap && state.off_frames >= char_gap) {
        char best_char = '?';
        std::string best_symbol;
        float best_score = -1e9f;
        float second_score = -1e9f;

        for (const auto& hyp : state.beam) {
            if (hyp.symbol.empty()) {
                continue;
            }
            const char ch = decodeSymbol(hyp.symbol);
            if (ch == '?') {
                continue;
            }
            const bool better_score = hyp.score > (best_score + kScoreTieEpsilon);
            const bool tie_break =
                std::fabs(hyp.score - best_score) <= kScoreTieEpsilon &&
                (best_symbol.empty() || hyp.symbol < best_symbol);
            if (better_score || tie_break) {
                second_score = best_score;
                best_score = hyp.score;
                best_char = ch;
                best_symbol = hyp.symbol;
            } else if (hyp.score > second_score) {
                second_score = hyp.score;
            }
        }

        const float margin = best_score - second_score;
        const bool has_symbol = (best_char != '?');
        const bool confident = has_symbol &&
                               (second_score <= -1e8f || margin >= kCharConfidenceMargin);
        const bool fallback_commit = has_symbol && (best_score >= kCharFallbackScoreFloor);
        bool commit_char = confident || fallback_commit;
        float char_confidence = 0.0f;
        if (commit_char) {
            const float margin_conf = std::clamp((margin - kCharConfidenceMargin) / 1.0f, 0.0f, 1.0f);
            const float score_conf = std::clamp((best_score - 0.75f) / 2.0f, 0.0f, 1.0f);
            const float snr_conf = std::clamp((obs.snr_db - 7.0f) / 16.0f, 0.0f, 1.0f);
            char_confidence = (0.54f * margin_conf) + (0.30f * score_conf) + (0.16f * snr_conf);
            if (!confident) {
                char_confidence = std::min(char_confidence, 0.22f);
            }

            // During acquisition, suppress weak first-character commits.
            if (state.text.empty() && state.accepted_pulses < 8 && char_confidence < 0.36f) {
                commit_char = false;
            }
        }

        if (commit_char) {
            if (state.decode_confidence <= 0.0f) {
                state.decode_confidence = char_confidence;
            } else {
                state.decode_confidence =
                    ((1.0f - kConfidenceEmaAlpha) * state.decode_confidence) + (kConfidenceEmaAlpha * char_confidence);
            }
            state.text.push_back(best_char);
        }

        state.beam.clear();
        state.beam.push_back(CarrierState::SymbolHypothesis{{}, 0.0f});
        state.char_committed_this_gap = true;

        if (commit_char) {
            if (state.text.size() > 120) {
                state.text.erase(0, state.text.size() - 120);
            }

            out->track_id = obs.track_id;
            out->freq_hz = obs.freq_hz;
            out->snr_db = obs.snr_db;
            out->wpm = estimateWpm(state.dot_frames);
            out->confidence = std::clamp(state.decode_confidence, 0.0f, 1.0f);
            out->text = state.text;
        }
    }

    if (!state.word_committed_this_gap && state.off_frames >= word_gap && !state.text.empty()) {
        if (state.text.back() != ' ') {
            state.text.push_back(' ');
            state.word_committed_this_gap = true;
            if (state.text.size() > 120) {
                state.text.erase(0, state.text.size() - 120);
            }

            out->track_id = obs.track_id;
            out->freq_hz = obs.freq_hz;
            out->snr_db = obs.snr_db;
            out->wpm = estimateWpm(state.dot_frames);
            out->confidence = std::clamp(state.decode_confidence, 0.0f, 1.0f);
            out->text = state.text;
        }
    }
}

void MorseDecoderPool::addSymbolFromPulse(CarrierState& state, float pulse_peak_snr_db) {
    if (state.on_frames < kMinPulseFrames) {
        return;
    }
    if (pulse_peak_snr_db < kMinPulseSnrDb) {
        return;
    }

    const float pulse = static_cast<float>(std::max(1, state.on_frames));
    const float dot = std::max(2.0f, state.dot_frames);
    const float dah = std::max(dot * 2.4f, state.dah_frames);
    const float split = 0.5f * (dot + dah);

    const float dot_err = std::fabs(pulse - dot) / std::max(1.0f, dot);
    const float dah_err = std::fabs(pulse - dah) / std::max(1.0f, dah);
    float dot_score = std::max(0.0f, 1.0f - dot_err);
    float dah_score = std::max(0.0f, 1.0f - dah_err);
    const float snr_bonus = std::clamp((pulse_peak_snr_db - kMinPulseSnrDb) * 0.05f, 0.0f, 0.7f);
    dot_score += snr_bonus;
    dah_score += snr_bonus;

    // Early in a track we are more likely to see short keying elements first; bias
    // slightly toward dot decisions until timing estimates settle.
    if (state.accepted_pulses < 8) {
        const float early = 1.0f - (static_cast<float>(state.accepted_pulses) / 8.0f);
        dot_score += 0.28f * early;
        if (pulse < (dot * 1.9f)) {
            dah_score *= (0.40f + (0.40f * (1.0f - early)));
        }
    }

    if (state.beam.empty()) {
        state.beam.push_back(CarrierState::SymbolHypothesis{{}, 0.0f});
    }

    std::vector<CarrierState::SymbolHypothesis> expanded;
    expanded.reserve(state.beam.size() * 2);
    for (const auto& hyp : state.beam) {
        if (hyp.symbol.size() >= kBeamMaxSymbolLen) {
            continue;
        }
        if (dot_score >= kBeamBranchFloor) {
            CarrierState::SymbolHypothesis next = hyp;
            next.symbol.push_back('.');
            next.score += dot_score;
            expanded.push_back(std::move(next));
        }
        if (dah_score >= kBeamBranchFloor) {
            CarrierState::SymbolHypothesis next = hyp;
            next.symbol.push_back('-');
            next.score += dah_score;
            expanded.push_back(std::move(next));
        }
    }

    if (expanded.empty()) {
        for (const auto& hyp : state.beam) {
            CarrierState::SymbolHypothesis next = hyp;
            next.symbol.push_back((pulse <= split) ? '.' : '-');
            next.score += std::max(dot_score, dah_score);
            expanded.push_back(std::move(next));
        }
    }

    std::sort(expanded.begin(), expanded.end(), [](const auto& a, const auto& b) {
        if (std::fabs(a.score - b.score) > kScoreTieEpsilon) {
            return a.score > b.score;
        }
        if (a.symbol.size() != b.symbol.size()) {
            return a.symbol.size() < b.symbol.size();
        }
        return a.symbol < b.symbol;
    });

    std::vector<CarrierState::SymbolHypothesis> unique;
    unique.reserve(std::min(kBeamWidth, expanded.size()));
    for (const auto& hyp : expanded) {
        bool dup = false;
        for (const auto& kept : unique) {
            if (kept.symbol == hyp.symbol) {
                dup = true;
                break;
            }
        }
        if (dup) {
            continue;
        }
        unique.push_back(hyp);
        if (unique.size() >= kBeamWidth) {
            break;
        }
    }
    state.beam = std::move(unique);

    state.accepted_pulses = std::min(state.accepted_pulses + 1, 1000000);

    if (pulse <= split) {
        state.dot_frames = 0.82f * dot + 0.18f * pulse;
        state.dah_frames = std::max(state.dah_frames, state.dot_frames * 2.8f);
    } else {
        state.dah_frames = 0.84f * dah + 0.16f * pulse;
        const float dot_from_dah = std::max(2.0f, state.dah_frames / 3.0f);
        state.dot_frames = 0.92f * dot + 0.08f * dot_from_dah;
    }
}

char MorseDecoderPool::decodeSymbol(const std::string& symbol) const {
    const auto it = morseMap().find(symbol);
    if (it == morseMap().end()) {
        return '?';
    }
    return it->second;
}

float MorseDecoderPool::estimateWpm(float dot_frames) {
    const float safe_dot = std::max(1.0f, dot_frames);
    const float dot_seconds = safe_dot / kFramesPerSecond;
    if (dot_seconds <= 0.0f) {
        return 0.0f;
    }
    return 1.2f / dot_seconds;
}

}  // namespace projectmorse::decoder
