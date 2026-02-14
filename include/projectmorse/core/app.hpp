#pragma once

#include "projectmorse/audio/audio_capture.hpp"
#include "projectmorse/core/concurrent_queue.hpp"
#include "projectmorse/core/spsc_ring_buffer.hpp"
#include "projectmorse/decoder/morse_decoder_pool.hpp"
#include "projectmorse/dsp/fft_engine.hpp"
#include "projectmorse/dsp/waterfall_model.hpp"
#include "projectmorse/ui/bitmap_font.hpp"
#include "projectmorse/ui/sdl_include.hpp"

#include <atomic>
#include <cstdint>
#include <memory>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

namespace projectmorse::core {

class App {
public:
    struct Settings {
        std::string input_device;
        int input_device_index = -1;
        bool force_demo_input = false;
        float waterfall_gain_db = 0.0f;
    };

    App();
    explicit App(Settings settings);
    ~App();

    App(const App&) = delete;
    App& operator=(const App&) = delete;

    bool init();
    int run();

private:
    struct TrackDisplay {
        float freq_hz = 0.0f;
        float snr_db = 0.0f;
        float wpm = 0.0f;
        uint32_t updated_ms = 0;
        std::string text;
    };

    struct Config {
        int sample_rate = 48000;
        int fft_size = 4096;
        int hop_size = 480;
        float passband_low_hz = 300.0f;
        float passband_high_hz = 3300.0f;
        int waterfall_height = 760;
        int window_width = 1600;
        int window_height = 940;
        int max_tracks = 64;
    };

    struct Peak {
        float freq_hz = 0.0f;
        float snr_db = 0.0f;
    };

    struct DspTrack {
        int id = 0;
        float freq_hz = 0.0f;
        float snr_db = 0.0f;
        bool seen = false;
        int missed_frames = 0;
    };

    struct UiLayout {
        SDL_Rect waterfall{0, 0, 0, 0};
        SDL_Rect panel{0, 0, 0, 0};
    };

    struct SettingsUiLayout {
        SDL_Rect panel{0, 0, 0, 0};
        SDL_Rect close_button{0, 0, 0, 0};
        SDL_Rect device_prev_button{0, 0, 0, 0};
        SDL_Rect device_next_button{0, 0, 0, 0};
        SDL_Rect apply_button{0, 0, 0, 0};
        SDL_Rect mode_toggle_button{0, 0, 0, 0};
        SDL_Rect gain_down_button{0, 0, 0, 0};
        SDL_Rect gain_up_button{0, 0, 0, 0};
        SDL_Rect refresh_button{0, 0, 0, 0};
        SDL_Rect save_button{0, 0, 0, 0};
    };

    bool initSdl();
    bool initTexture();
    bool resetAudioSubsystem();
    bool initAudioInput();
    void initDecoderPool();

    void shutdown();

    void audioSamplesCallback(const float* samples, size_t count);

    void startDspThread();
    void stopDspThread();
    void dspLoop();

    void startDemoThread();
    void stopDemoThread();
    void demoLoop();

    float estimateNoiseFloor(const std::vector<float>& row_db) const;
    std::vector<Peak> detectPeaks(const std::vector<float>& row_db, float noise_floor_db) const;
    std::vector<decoder::CarrierObservation> updateTrackers(const std::vector<Peak>& peaks,
                                                            float noise_floor_db,
                                                            uint64_t frame_index,
                                                            std::vector<DspTrack>& tracks,
                                                            int& next_track_id) const;

    void drainDecodeUpdates();
    void pruneOldTrackDisplays(uint32_t now_ms);
    void monitorLiveInput();

    void render();
    void renderHeader();
    void renderHotkeyBar();
    void renderWaterfall();
    void renderTrackPanel();
    void renderSettingsWindow();
    UiLayout computeLayout() const;
    SettingsUiLayout computeSettingsUiLayout(int rw, int rh) const;

    void handleKeyDown(SDL_Keycode key);
    void handleMouseDown(int x, int y, uint8_t button);
    bool handleSettingsWindowClick(int x, int y);

    void loadPersistedSettings();
    bool savePersistedSettings();

    void refreshInputDevices();
    void cycleSelectedInput(int delta);
    bool applySelectedInput();
    void applyWaterfallDisplayRange();
    void adjustWaterfallGain(float delta_db);
    void toggleDemoMode();
    std::string selectedInputLabel() const;
    void setSettingsStatus(std::string text, uint32_t ttl_ms = 3000);

    Config cfg_;
    Settings settings_;

    SDL_Window* window_ = nullptr;
    SDL_Renderer* renderer_ = nullptr;
    SDL_Texture* waterfall_texture_ = nullptr;

    int fft_start_bin_ = 0;
    int fft_end_bin_ = 0;
    int waterfall_width_ = 0;

    std::vector<uint8_t> waterfall_rgb_;
    UiLayout ui_layout_;

    audio::AudioCapture audio_capture_;
    bool using_demo_input_ = false;
    std::string active_input_label_ = "DEFAULT";
    std::vector<std::string> input_devices_;
    std::string selected_input_name_;
    std::string settings_file_path_ = "projectmorse_settings.ini";
    std::string settings_status_;
    uint32_t settings_status_until_ms_ = 0;
    bool settings_window_open_ = false;
    SDL_Rect hotkey_settings_button_{0, 0, 0, 0};
    std::atomic<uint64_t> last_audio_callback_ms_{0};
    uint64_t live_switch_started_ms_ = 0;
    bool waiting_for_live_callbacks_ = false;
    bool restore_previous_live_on_timeout_ = false;
    std::string previous_live_device_before_apply_;
    bool cli_input_override_ = false;
    bool cli_demo_override_ = false;

    SpscRingBuffer<float> audio_ring_;
    std::atomic<uint64_t> dropped_input_samples_{0};

    dsp::FftEngine fft_engine_;
    std::unique_ptr<dsp::WaterfallModel> waterfall_model_;

    decoder::MorseDecoderPool decoder_pool_;
    ConcurrentQueue<decoder::DecodeUpdate> decode_updates_;
    std::unordered_map<int, TrackDisplay> track_display_;

    ui::BitmapFont font_;

    std::thread dsp_thread_;
    std::thread demo_thread_;

    std::atomic<bool> running_{false};
    std::atomic<bool> dsp_running_{false};
    std::atomic<bool> demo_running_{false};
};

}  // namespace projectmorse::core
