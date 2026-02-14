#include "projectmorse/audio/audio_capture.hpp"

namespace projectmorse::audio {

AudioCapture::~AudioCapture() {
    stop();
}

bool AudioCapture::start(const Config& config, SampleCallback callback) {
    stop();

    config_ = config;
    callback_ = std::move(callback);
    last_error_.clear();

    SDL_AudioSpec want{};
    want.freq = config_.sample_rate;
    want.format = AUDIO_F32SYS;
    want.channels = static_cast<Uint8>(config_.channels);
    want.samples = static_cast<Uint16>(config_.frames_per_buffer);
    want.callback = &AudioCapture::captureCallback;
    want.userdata = this;

    SDL_AudioSpec have{};
    const char* device_name = config_.input_device.empty() ? nullptr : config_.input_device.c_str();
    device_id_ = SDL_OpenAudioDevice(device_name, SDL_TRUE, &want, &have, 0);
    if (device_id_ == 0) {
        last_error_ = SDL_GetError();
        callback_ = {};
        return false;
    }

    if (have.format != AUDIO_F32SYS || have.channels != config_.channels) {
        last_error_ = "Audio backend did not honor required float mono capture format";
        SDL_CloseAudioDevice(device_id_);
        device_id_ = 0;
        callback_ = {};
        return false;
    }

    running_.store(true);
    SDL_PauseAudioDevice(device_id_, 0);
    return true;
}

void AudioCapture::stop() {
    running_.store(false);
    if (device_id_ != 0) {
        SDL_PauseAudioDevice(device_id_, 1);
        SDL_CloseAudioDevice(device_id_);
        device_id_ = 0;
    }
    callback_ = {};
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
    if (!callback_ || !samples || count == 0) {
        return;
    }
    callback_(samples, count);
}

}  // namespace projectmorse::audio
