#pragma once

#include <array>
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

enum class DecoderBackendKind {
    LegacyBeamV1,
    BayesSeqV1,
};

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
    float confidence = 0.0f;
    std::string text;
};

class MorseDecoderPool {
public:
    using UpdateCallback = std::function<void(const DecodeUpdate& update)>;

    MorseDecoderPool() = default;
    ~MorseDecoderPool();

    MorseDecoderPool(const MorseDecoderPool&) = delete;
    MorseDecoderPool& operator=(const MorseDecoderPool&) = delete;

    void start(size_t worker_count,
               UpdateCallback callback,
               DecoderBackendKind backend_kind = DecoderBackendKind::LegacyBeamV1);
    void stop();

    void submit(const std::vector<CarrierObservation>& observations);
    DecoderBackendKind backendKind() const { return backend_kind_; }
    const char* backendName() const;

private:
    struct CarrierState {
        struct SymbolHypothesis {
            std::string symbol;
            float score = 0.0f;
        };

        bool key_down = false;
        int key_on_streak = 0;
        int key_off_streak = 0;
        int on_frames = 0;
        int off_frames = 0;
        float dot_frames = 6.0f;
        float dah_frames = 18.0f;
        bool char_committed_this_gap = false;
        bool word_committed_this_gap = false;
        float pulse_peak_snr_db = -120.0f;
        float snr_ema_db = -120.0f;
        float snr_floor_db = -120.0f;
        float snr_peak_db = -120.0f;
        float matched_metric_db = -120.0f;
        std::array<float, 5> matched_hist{};
        int matched_hist_count = 0;
        int matched_hist_pos = 0;
        int accepted_pulses = 0;

        uint64_t last_frame = 0;
        float last_freq_hz = 0.0f;
        float last_snr_db = 0.0f;
        float decode_confidence = 0.0f;

        std::vector<SymbolHypothesis> beam;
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
    void processObservationLegacy(size_t worker_index, const CarrierObservation& obs);
    void processObservationBayes(size_t worker_index, const CarrierObservation& obs);
    void maybeFinalizeGap(CarrierState& state, const CarrierObservation& obs, DecodeUpdate* out);
    void addSymbolFromPulse(CarrierState& state, float pulse_peak_snr_db);
    char decodeSymbol(const std::string& symbol) const;

    static float estimateWpm(float dot_frames);

    std::vector<std::unique_ptr<Worker>> workers_;
    std::atomic<bool> running_{false};
    UpdateCallback callback_;
    DecoderBackendKind backend_kind_{DecoderBackendKind::LegacyBeamV1};
};

}  // namespace projectmorse::decoder
