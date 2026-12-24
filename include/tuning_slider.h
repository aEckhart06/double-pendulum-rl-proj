#pragma once

#include "raylib.h"
#include <algorithm>
#include <cmath>

struct TuningSlider {
    int column;
    const char* label;
    const char* value_format;
    float value;
    float minimum;
    float maximum;
    float increment;
    bool logarithmic = false;
    bool dragging = false;

    Rectangle track() const {
        const float column_width = GetScreenWidth() / 4.0f;
        return {column * column_width + 16, 64, column_width - 32, 4};
    }

    void update() {
        const Rectangle bar = track();
        const Rectangle hit_area{bar.x - 6, bar.y - 10, bar.width + 12, bar.height + 20};
        const Vector2 mouse = GetMousePosition();
        if (IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) {
            dragging = CheckCollisionPointRec(mouse, hit_area);
        }
        if (dragging) {
            const float fraction = std::clamp((mouse.x - bar.x) / bar.width, 0.0f, 1.0f);
            const float raw = logarithmic ? minimum * std::pow(maximum / minimum, fraction)
                                          : minimum + fraction * (maximum - minimum);
            value = std::clamp(std::round(raw / increment) * increment, minimum, maximum);
            dragging = IsMouseButtonDown(MOUSE_BUTTON_LEFT);
        }
    }

    void draw() const {
        const Rectangle bar = track();
        const float fraction = logarithmic ? std::log(value / minimum) / std::log(maximum / minimum)
                                           : (value - minimum) / (maximum - minimum);
        const float handle_x = bar.x + bar.width * fraction;
        DrawText(label, static_cast<int>(bar.x), 12, 16, DARKGRAY);
        const char* value_text = TextFormat(value_format, static_cast<double>(value));
        const int text_width = MeasureText(value_text, 20);
        const int font_size = text_width > bar.width ? static_cast<int>(20 * bar.width / text_width) : 20;
        DrawText(value_text, static_cast<int>(bar.x), 33, font_size, DARKBLUE);
        DrawRectangleRec(bar, LIGHTGRAY);
        DrawRectangleRec({bar.x, bar.y, handle_x - bar.x, bar.height}, BLUE);
        DrawCircleV({handle_x, bar.y + bar.height / 2}, dragging ? 7.0f : 5.0f, DARKBLUE);
    }
};
