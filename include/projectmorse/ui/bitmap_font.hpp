#pragma once

#include "projectmorse/ui/sdl_include.hpp"

#include <string_view>

namespace projectmorse::ui {

class BitmapFont {
public:
    void drawText(SDL_Renderer* renderer,
                  int x,
                  int y,
                  std::string_view text,
                  SDL_Color color,
                  int scale = 2) const;

    int measureTextWidth(std::string_view text, int scale = 2) const;

private:
    void drawChar(SDL_Renderer* renderer,
                  int x,
                  int y,
                  char ch,
                  SDL_Color color,
                  int scale) const;
};

}  // namespace projectmorse::ui
