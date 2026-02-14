cmake_minimum_required(VERSION 3.20)
project(ProjectMorse VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(PROJECTMORSE_WARNINGS_AS_ERRORS "Treat warnings as errors" OFF)

find_package(Threads REQUIRED)
find_package(SDL2 REQUIRED)

set(PROJECTMORSE_SOURCES
    src/main.cpp
    src/app.cpp
    src/audio/audio_capture.cpp
    src/dsp/fft_engine.cpp
    src/dsp/waterfall_model.cpp
    src/decoder/morse_decoder_pool.cpp
    src/ui/bitmap_font.cpp
)

add_executable(projectmorse ${PROJECTMORSE_SOURCES})
target_include_directories(projectmorse PRIVATE include src)

if(TARGET SDL2::SDL2main)
    target_link_libraries(projectmorse PRIVATE SDL2::SDL2main)
endif()

if(TARGET SDL2::SDL2)
    target_link_libraries(projectmorse PRIVATE SDL2::SDL2 Threads::Threads)
else()
    target_include_directories(projectmorse PRIVATE ${SDL2_INCLUDE_DIRS})
    target_link_libraries(projectmorse PRIVATE ${SDL2_LIBRARIES} Threads::Threads)
endif()

if(MSVC)
    target_compile_options(projectmorse PRIVATE /W4 /permissive-)
    if(PROJECTMORSE_WARNINGS_AS_ERRORS)
        target_compile_options(projectmorse PRIVATE /WX)
    endif()
else()
    target_compile_options(projectmorse PRIVATE -Wall -Wextra -Wpedantic)
    if(PROJECTMORSE_WARNINGS_AS_ERRORS)
        target_compile_options(projectmorse PRIVATE -Werror)
    endif()
endif()
