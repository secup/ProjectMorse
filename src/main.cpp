#include "projectmorse/core/app.hpp"

#include <cstdio>

int main(int argc, char** argv) {
    (void)argc;
    (void)argv;

    projectmorse::core::App app;
    if (!app.init()) {
        std::fprintf(stderr, "ProjectMorse initialization failed.\n");
        return 1;
    }

    return app.run();
}
