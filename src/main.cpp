#include "projectmorse/audio/audio_capture.hpp"
#include "projectmorse/core/app.hpp"

#include <cctype>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <limits>
#include <string>

namespace {

void printUsage(const char* exe_name) {
    std::fprintf(stdout,
                 "Usage: %s [options]\n"
                 "Options:\n"
                 "  --list-inputs             List capture input devices and exit.\n"
                 "  --input-device <name>     Select capture device by exact name.\n"
                 "  --input-index <index>     Select capture device by index from --list-inputs.\n"
                 "  --input-file <file.f32>   Replay float32 mono samples from file.\n"
                 "  --replay-loop             Loop replay file continuously.\n"
                 "  --decoder-backend <id>    Decoder backend: legacy_beam_v1 | bayes_seq_v1.\n"
                 "  --demo                    Force demo signal source instead of live capture.\n"
                 "  -rec [file]               Record received float32 samples to file.\n"
                 "  --rec-file <file>         Record received float32 samples to file.\n"
                 "  -h, --help                Show this help.\n",
                 exe_name);
}

std::string defaultRecordingPath() {
    std::time_t now = std::time(nullptr);
    std::tm local_tm{};
#if defined(_WIN32)
    localtime_s(&local_tm, &now);
#else
    localtime_r(&now, &local_tm);
#endif

    char name[96];
    std::strftime(name,
                  sizeof(name),
                  "projectmorse_capture_%Y%m%d_%H%M%S.f32",
                  &local_tm);
    return name;
}

bool parseNonNegativeInt(const char* text, int* out) {
    if (!text || !out) {
        return false;
    }
    char* end = nullptr;
    const long value = std::strtol(text, &end, 10);
    if (end == text || *end != '\0') {
        return false;
    }
    if (value < 0 || value > std::numeric_limits<int>::max()) {
        return false;
    }
    *out = static_cast<int>(value);
    return true;
}

int listInputsAndExit() {
    if (SDL_Init(SDL_INIT_AUDIO) != 0) {
        std::fprintf(stderr, "SDL audio init failed: %s\n", SDL_GetError());
        return 1;
    }

    const auto devices = projectmorse::audio::AudioCapture::listInputDevices();
    if (devices.empty()) {
        std::fprintf(stdout, "No capture devices reported by SDL.\n");
    } else {
        std::fprintf(stdout, "Capture input devices:\n");
        for (size_t i = 0; i < devices.size(); ++i) {
            std::fprintf(stdout, "  %zu: %s\n", i, devices[i].c_str());
        }
    }
    std::fprintf(stdout, "Use --input-index N or --input-device \"name\" to select one.\n");

    SDL_Quit();
    return 0;
}

}  // namespace

int main(int argc, char** argv) {
    projectmorse::core::App::Settings settings;
    bool list_inputs = false;

    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "-h" || arg == "--help") {
            printUsage(argv[0]);
            return 0;
        }
        if (arg == "--list-inputs") {
            list_inputs = true;
            continue;
        }
        if (arg == "--demo") {
            settings.force_demo_input = true;
            continue;
        }
        if (arg == "--input-file") {
            if (i + 1 >= argc) {
                std::fprintf(stderr, "--input-file requires a value.\n");
                return 1;
            }
            settings.replay_input_path = argv[++i];
            continue;
        }
        if (arg == "--replay-loop") {
            settings.replay_loop = true;
            continue;
        }
        if (arg == "--decoder-backend") {
            if (i + 1 >= argc) {
                std::fprintf(stderr, "--decoder-backend requires a value.\n");
                return 1;
            }
            settings.decoder_backend = argv[++i];
            continue;
        }
        if (arg == "-rec" || arg == "--rec") {
            settings.record_input_samples = true;
            if (i + 1 < argc) {
                const std::string next = argv[i + 1];
                if (!next.empty() && next[0] != '-') {
                    settings.record_output_path = next;
                    ++i;
                }
            }
            continue;
        }
        if (arg == "--rec-file") {
            if (i + 1 >= argc) {
                std::fprintf(stderr, "--rec-file requires a value.\n");
                return 1;
            }
            settings.record_input_samples = true;
            settings.record_output_path = argv[++i];
            continue;
        }
        if (arg == "--input-device") {
            if (i + 1 >= argc) {
                std::fprintf(stderr, "--input-device requires a value.\n");
                return 1;
            }
            settings.input_device = argv[++i];
            continue;
        }
        if (arg == "--input-index") {
            if (i + 1 >= argc) {
                std::fprintf(stderr, "--input-index requires a value.\n");
                return 1;
            }
            int index = -1;
            if (!parseNonNegativeInt(argv[++i], &index)) {
                std::fprintf(stderr, "Invalid --input-index value.\n");
                return 1;
            }
            settings.input_device_index = index;
            continue;
        }

        std::fprintf(stderr, "Unknown option: %s\n", arg.c_str());
        printUsage(argv[0]);
        return 1;
    }

    if (list_inputs) {
        return listInputsAndExit();
    }

    if (!settings.input_device.empty() && settings.input_device_index >= 0) {
        std::fprintf(stderr, "Use either --input-device or --input-index, not both.\n");
        return 1;
    }
    if (settings.force_demo_input && !settings.replay_input_path.empty()) {
        std::fprintf(stderr, "Use either --demo or --input-file, not both.\n");
        return 1;
    }
    if (settings.replay_loop && settings.replay_input_path.empty()) {
        std::fprintf(stderr, "--replay-loop requires --input-file.\n");
        return 1;
    }
    if (!settings.replay_input_path.empty() &&
        (!settings.input_device.empty() || settings.input_device_index >= 0)) {
        std::fprintf(stderr, "--input-file cannot be combined with --input-device/--input-index.\n");
        return 1;
    }
    if (settings.record_input_samples && settings.record_output_path.empty()) {
        settings.record_output_path = defaultRecordingPath();
    }
    if (!settings.decoder_backend.empty()) {
        std::string normalized = settings.decoder_backend;
        for (char& ch : normalized) {
            ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
        }
        if (normalized == "legacy") {
            normalized = "legacy_beam_v1";
        } else if (normalized == "bayes") {
            normalized = "bayes_seq_v1";
        }
        if (normalized != "legacy_beam_v1" && normalized != "bayes_seq_v1") {
            std::fprintf(stderr, "Unknown decoder backend: %s\n", settings.decoder_backend.c_str());
            return 1;
        }
        settings.decoder_backend = normalized;
    }

    projectmorse::core::App app(settings);
    if (!app.init()) {
        std::fprintf(stderr, "ProjectMorse initialization failed.\n");
        return 1;
    }

    return app.run();
}
