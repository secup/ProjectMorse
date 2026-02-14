#include "projectmorse/audio/audio_capture.hpp"

#include <algorithm>
#include <cstdio>

namespace projectmorse::audio {

AudioCapture::~AudioCapture() {
    stop();
}

bool AudioCapture::start(const Config& config, SampleCallback callback) {
    stop();

    config_ = config;
    queue_mode_.store(config_.prefer_queue_capture);
    {
        std::lock_guard<std::mutex> lock(callback_mutex_);
        callback_ = std::move(callback);
    }
    last_error_.clear();

    SDL_AudioSpec want{};
    want.freq = config_.sample_rate;
    want.format = AUDIO_F32SYS;
    want.channels = static_cast<Uint8>(config_.channels);
    want.samples = static_cast<Uint16>(config_.frames_per_buffer);
    if (queue_mode_.load()) {
        want.callback = nullptr;
        want.userdata = nullptr;
    } else {
        want.callback = &AudioCapture::captureCallback;
        want.userdata = this;
    }

    SDL_AudioSpec have{};
    const char* device_name = config_.input_device.empty() ? nullptr : config_.input_device.c_str();
    std::fprintf(stderr,
                 "[ProjectMorse/AudioCapture] Open input '%s' (req freq=%d, ch=%d, samples=%d, mode=%s)\n",
                 device_name ? device_name : "DEFAULT",
                 want.freq,
                 static_cast<int>(want.channels),
                 static_cast<int>(want.samples),
                 queue_mode_.load() ? "queue" : "callback");
    device_id_ = SDL_OpenAudioDevice(device_name, SDL_TRUE, &want, &have, 0);
    if (device_id_ == 0) {
        last_error_ = SDL_GetError();
        std::fprintf(stderr,
                     "[ProjectMorse/AudioCapture] Open failed for '%s': %s\n",
                     device_name ? device_name : "DEFAULT",
                     last_error_.c_str());
        {
            std::lock_guard<std::mutex> lock(callback_mutex_);
            callback_ = {};
        }
        queue_mode_.store(false);
        return false;
    }

    if (have.format != AUDIO_F32SYS || have.channels != config_.channels) {
        last_error_ = "Audio backend did not honor required float mono capture format";
        std::fprintf(stderr,
                     "[ProjectMorse/AudioCapture] Unsupported format for '%s' (have fmt=%u, ch=%d)\n",
                     device_name ? device_name : "DEFAULT",
                     static_cast<unsigned>(have.format),
                     static_cast<int>(have.channels));
        SDL_CloseAudioDevice(device_id_);
        device_id_ = 0;
        {
            std::lock_guard<std::mutex> lock(callback_mutex_);
            callback_ = {};
        }
        queue_mode_.store(false);
        return false;
    }

    std::fprintf(stderr,
                 "[ProjectMorse/AudioCapture] Opened '%s' (have freq=%d, ch=%d, samples=%d, mode=%s)\n",
                 device_name ? device_name : "DEFAULT",
                 have.freq,
                 static_cast<int>(have.channels),
                 static_cast<int>(have.samples),
                 queue_mode_.load() ? "queue" : "callback");
    running_.store(true);
    SDL_PauseAudioDevice(device_id_, 0);

    if (queue_mode_.load()) {
        queue_thread_running_.store(true);
        queue_thread_ = std::thread(&AudioCapture::queueCaptureLoop, this);
    }
    return true;
}

void AudioCapture::stop() {
    running_.store(false);
    if (queue_thread_running_.exchange(false)) {
        if (queue_thread_.joinable()) {
            queue_thread_.join();
        }
    } else if (queue_thread_.joinable()) {
        queue_thread_.join();
    }
    if (device_id_ != 0) {
        std::fprintf(stderr,
                     "[ProjectMorse/AudioCapture] Closing input device id=%u\n",
                     static_cast<unsigned>(device_id_));
        SDL_PauseAudioDevice(device_id_, 1);
        SDL_CloseAudioDevice(device_id_);
        device_id_ = 0;
    }
    {
        std::lock_guard<std::mutex> lock(callback_mutex_);
        callback_ = {};
    }
    queue_mode_.store(false);
}

bool AudioCapture::nudge(uint32_t settle_ms) {
    if (device_id_ == 0) {
        last_error_ = "No active input device to nudge";
        return false;
    }

    const SDL_AudioStatus before = SDL_GetAudioDeviceStatus(device_id_);
    std::fprintf(stderr,
                 "[ProjectMorse/AudioCapture] Nudge input device id=%u (status=%d, settle=%ums)\n",
                 static_cast<unsigned>(device_id_),
                 static_cast<int>(before),
                 static_cast<unsigned>(settle_ms));

    SDL_PauseAudioDevice(device_id_, 1);
    if (settle_ms > 0) {
        SDL_Delay(settle_ms);
    }
    SDL_PauseAudioDevice(device_id_, 0);

    const SDL_AudioStatus after = SDL_GetAudioDeviceStatus(device_id_);
    std::fprintf(stderr,
                 "[ProjectMorse/AudioCapture] Nudge result id=%u (status=%d)\n",
                 static_cast<unsigned>(device_id_),
                 static_cast<int>(after));
    return after != SDL_AUDIO_STOPPED;
}

int AudioCapture::deviceStatus() const {
    if (device_id_ == 0) {
        return static_cast<int>(SDL_AUDIO_STOPPED);
    }
    return static_cast<int>(SDL_GetAudioDeviceStatus(device_id_));
}

uint32_t AudioCapture::queuedAudioBytes() const {
    if (!queue_mode_.load() || device_id_ == 0) {
        return 0;
    }
    return SDL_GetQueuedAudioSize(device_id_);
}

std::vector<std::string> AudioCapture::listInputDevices() {
    std::vector<std::string> devices;
    const int count = SDL_GetNumAudioDevices(SDL_TRUE);
    for (int i = 0; i < count; ++i) {
        const char* name = SDL_GetAudioDeviceName(i, SDL_TRUE);
        devices.emplace_back(name ? name : "Unknown Input");
    }
    return devices;
}

void SDLCALL AudioCapture::captureCallback(void* userdata, Uint8* stream, int len) {
    auto* self = static_cast<AudioCapture*>(userdata);
    if (!self || !self->running_.load()) {
        return;
    }

    const auto* samples = reinterpret_cast<const float*>(stream);
    const size_t count = static_cast<size_t>(len) / sizeof(float);
    self->onCallback(samples, count);
}

void AudioCapture::onCallback(const float* samples, size_t count) {
    if (!samples || count == 0) {
        return;
    }

    SampleCallback callback_copy;
    {
        std::lock_guard<std::mutex> lock(callback_mutex_);
        callback_copy = callback_;
    }
    if (!callback_copy) {
        return;
    }
    callback_copy(samples, count);
}

void AudioCapture::queueCaptureLoop() {
    const size_t min_chunk = static_cast<size_t>(std::max(64, config_.frames_per_buffer));
    std::vector<float> scratch;
    scratch.reserve(min_chunk * 4);

    while (queue_thread_running_.load()) {
        if (!running_.load() || !queue_mode_.load() || device_id_ == 0) {
            SDL_Delay(2);
            continue;
        }

        const Uint32 queued_bytes = SDL_GetQueuedAudioSize(device_id_);
        if (queued_bytes < sizeof(float)) {
            SDL_Delay(2);
            continue;
        }

        const size_t queued_samples = static_cast<size_t>(queued_bytes) / sizeof(float);
        const size_t drain_samples = std::min(queued_samples, min_chunk * 4);
        if (drain_samples == 0) {
            SDL_Delay(1);
            continue;
        }

        scratch.resize(drain_samples, 0.0f);
        const Uint32 got_bytes = SDL_DequeueAudio(device_id_,
                                                  scratch.data(),
                                                  static_cast<Uint32>(drain_samples * sizeof(float)));
        const size_t got_samples = static_cast<size_t>(got_bytes) / sizeof(float);
        if (got_samples == 0) {
            SDL_Delay(1);
            continue;
        }

        onCallback(scratch.data(), got_samples);
    }
}

}  // namespace projectmorse::audio
