#pragma once

#include "projectmorse/ui/sdl_include.hpp"

#include <atomic>
#include <cstddef>
#include <functional>
#include <string>
#include <vector>

namespace projectmorse::audio {

class AudioCapture {
public:
    struct Config {
        int sample_rate = 48000;
        int channels = 1;
        int frames_per_buffer = 480;
        std::string input_device;
    };

    using SampleCallback = std::function<void(const float* samples, size_t count)>;

    AudioCapture() = default;
    ~AudioCapture();

    AudioCapture(const AudioCapture&) = delete;
    AudioCapture& operator=(const AudioCapture&) = delete;

    bool start(const Config& config, SampleCallback callback);
    void stop();

    bool isRunning() const { return running_.load(); }
    std::string lastError() const { return last_error_; }

    static std::vector<std::string> listInputDevices();

private:
    static void SDLCALL captureCallback(void* userdata, Uint8* stream, int len);
    void onCallback(const float* samples, size_t count);

    SDL_AudioDeviceID device_id_ = 0;
    Config config_;
    SampleCallback callback_;
    std::atomic<bool> running_{false};
    std::string last_error_;
};

}  // namespace projectmorse::audio
