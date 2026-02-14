#pragma once

#include "projectmorse/ui/sdl_include.hpp"

#include <atomic>
#include <cstdint>
#include <cstddef>
#include <functional>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace projectmorse::audio {

class AudioCapture {
public:
    struct Config {
        int sample_rate = 48000;
        int channels = 1;
        int frames_per_buffer = 480;
        std::string input_device;
        bool prefer_queue_capture = false;
    };

    using SampleCallback = std::function<void(const float* samples, size_t count)>;

    AudioCapture() = default;
    ~AudioCapture();

    AudioCapture(const AudioCapture&) = delete;
    AudioCapture& operator=(const AudioCapture&) = delete;

    bool start(const Config& config, SampleCallback callback);
    void stop();
    bool nudge(uint32_t settle_ms = 80);
    int deviceStatus() const;
    uint32_t queuedAudioBytes() const;
    bool isQueueMode() const { return queue_mode_.load(); }

    bool isRunning() const { return running_.load(); }
    std::string lastError() const { return last_error_; }

    static std::vector<std::string> listInputDevices();

private:
    static void SDLCALL captureCallback(void* userdata, Uint8* stream, int len);
    void onCallback(const float* samples, size_t count);
    void queueCaptureLoop();

    SDL_AudioDeviceID device_id_ = 0;
    Config config_;
    SampleCallback callback_;
    std::mutex callback_mutex_;
    std::atomic<bool> running_{false};
    std::atomic<bool> queue_mode_{false};
    std::atomic<bool> queue_thread_running_{false};
    std::thread queue_thread_;
    std::string last_error_;
};

}  // namespace projectmorse::audio
