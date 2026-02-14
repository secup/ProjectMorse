#pragma once

#include <atomic>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

namespace projectmorse::decoder {

struct CarrierObservation {
    int track_id = 0;
    float freq_hz = 0.0f;
    float snr_db = 0.0f;
    uint64_t frame_index = 0;
};

struct DecodeUpdate {
    int track_id = 0;
    float freq_hz = 0.0f;
    float snr_db = 0.0f;
    float wpm = 0.0f;
    std::string text;
};

class MorseDecoderPool {
public:
    using UpdateCallback = std::function<void(const DecodeUpdate& update)>;

    MorseDecoderPool() = default;
    ~MorseDecoderPool();

    MorseDecoderPool(const MorseDecoderPool&) = delete;
    MorseDecoderPool& operator=(const MorseDecoderPool&) = delete;

    void start(size_t worker_count, UpdateCallback callback);
    void stop();

    void submit(const std::vector<CarrierObservation>& observations);

private:
    struct CarrierState {
        bool key_down = false;
        int on_frames = 0;
        int off_frames = 0;
        float dot_frames = 6.0f;
        bool char_committed_this_gap = false;
        bool word_committed_this_gap = false;

        uint64_t last_frame = 0;
        float last_freq_hz = 0.0f;
        float last_snr_db = 0.0f;

        std::string symbol;
        std::string text;
    };

    struct Worker {
        std::mutex mutex;
        std::condition_variable cv;
        std::deque<CarrierObservation> queue;
        std::unordered_map<int, CarrierState> states;
        std::thread thread;
    };

    void workerLoop(size_t worker_index);
    void processObservation(size_t worker_index, const CarrierObservation& obs);
    void maybeFinalizeGap(CarrierState& state, const CarrierObservation& obs, DecodeUpdate* out);
    void addSymbolFromPulse(CarrierState& state);
    char decodeSymbol(const std::string& symbol) const;

    static float estimateWpm(float dot_frames);

    std::vector<std::unique_ptr<Worker>> workers_;
    std::atomic<bool> running_{false};
    UpdateCallback callback_;
};

}  // namespace projectmorse::decoder
