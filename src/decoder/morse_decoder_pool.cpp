#include "projectmorse/decoder/morse_decoder_pool.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

namespace projectmorse::decoder {

namespace {

constexpr float kSnrOn = 9.0f;
constexpr float kSnrOff = 5.0f;
constexpr float kFramesPerSecond = 100.0f;  // 10 ms hop.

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

    if (state.last_frame > 0 && obs.frame_index > state.last_frame + 1) {
        const uint64_t missing = obs.frame_index - state.last_frame - 1;
        if (state.key_down) {
            state.on_frames += static_cast<int>(missing);
        } else {
            state.off_frames += static_cast<int>(missing);
        }
    }

    const bool keyed_now = state.key_down ? (obs.snr_db >= kSnrOff) : (obs.snr_db >= kSnrOn);

    DecodeUpdate pending_update;
    bool emit = false;

    if (keyed_now) {
        if (!state.key_down) {
            maybeFinalizeGap(state, obs, emit ? nullptr : &pending_update);
            if (!pending_update.text.empty()) {
                emit = true;
            }

            state.key_down = true;
            state.on_frames = 1;
            state.off_frames = 0;
            state.char_committed_this_gap = false;
            state.word_committed_this_gap = false;
        } else {
            state.on_frames++;
        }
    } else {
        if (state.key_down) {
            addSymbolFromPulse(state);
            state.key_down = false;
            state.off_frames = 1;
            state.on_frames = 0;
            state.char_committed_this_gap = false;
            state.word_committed_this_gap = false;
        } else {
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
        callback_(pending_update);
    }
}

void MorseDecoderPool::maybeFinalizeGap(CarrierState& state,
                                        const CarrierObservation& obs,
                                        DecodeUpdate* out) {
    if (!out) {
        return;
    }

    const int char_gap = std::max(3, static_cast<int>(std::lround(3.0f * state.dot_frames)));
    const int word_gap = std::max(7, static_cast<int>(std::lround(7.0f * state.dot_frames)));

    if (!state.symbol.empty() && !state.char_committed_this_gap && state.off_frames >= char_gap) {
        const char ch = decodeSymbol(state.symbol);
        state.text.push_back(ch);
        state.symbol.clear();
        state.char_committed_this_gap = true;

        if (state.text.size() > 120) {
            state.text.erase(0, state.text.size() - 120);
        }

        out->track_id = obs.track_id;
        out->freq_hz = obs.freq_hz;
        out->snr_db = obs.snr_db;
        out->wpm = estimateWpm(state.dot_frames);
        out->text = state.text;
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
            out->text = state.text;
        }
    }
}

void MorseDecoderPool::addSymbolFromPulse(CarrierState& state) {
    const float pulse = static_cast<float>(std::max(1, state.on_frames));
    const float dot = std::max(2.0f, state.dot_frames);

    if (pulse < (2.2f * dot)) {
        state.symbol.push_back('.');
        state.dot_frames = 0.8f * dot + 0.2f * pulse;
    } else {
        state.symbol.push_back('-');
        state.dot_frames = 0.9f * dot + 0.1f * (pulse / 3.0f);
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
