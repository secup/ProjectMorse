#include "projectmorse/audio/audio_capture.hpp"
#include "projectmorse/core/app.hpp"

#include <cstdio>
#include <cstdlib>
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
                 "  --demo                    Force demo signal source instead of live capture.\n"
                 "  -h, --help                Show this help.\n",
                 exe_name);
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

    projectmorse::core::App app(settings);
    if (!app.init()) {
        std::fprintf(stderr, "ProjectMorse initialization failed.\n");
        return 1;
    }

    return app.run();
}
