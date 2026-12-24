#pragma once

#include "tuning_slider.h"
#include <array>
#include <cerrno>
#include <cstdlib>
#include <string>
#include <string_view>

class SimulationSetup {
public:
    enum class Action { editing, start, cancel };
    using Sliders = std::array<TuningSlider*, 4>;

    SimulationSetup(const std::array<double, 4>& arm_defaults, const Sliders& sliders)
        : sliders_(sliders) {
        for (int i = 0; i < 4; ++i) {
            defaults_[i] = TextFormat("%.15g", arm_defaults[i]);
            defaults_[i + 4] = TextFormat("%.7g", static_cast<double>(sliders_[i]->value));
        }
        saved_ = defaults_;
        open();
    }

    // Angles and angular velocities are entered in degrees and degrees per second.
    std::array<double, 4> arm_values_deg{};

    void open() {
        draft_ = saved_;
        focus(0);
        error_.clear();
    }

    Action update(bool running) {
        const Vector2 mouse = GetMousePosition();
        const bool pressed = IsMouseButtonPressed(MOUSE_BUTTON_LEFT);
        const auto clicked = [&](Rectangle bounds) { return pressed && CheckCollisionPointRec(mouse, bounds); };
        if (running && clicked(cancel_button)) return Action::cancel;
        if (clicked(defaults_button)) {
            draft_ = defaults_;
            focus(0);
            error_.clear();
        }
        for (int i = 0; i < count; ++i) {
            if (clicked(input_box(i))) focus(i);
        }
        if (IsKeyPressed(KEY_TAB)) {
            const bool backwards = IsKeyDown(KEY_LEFT_SHIFT) || IsKeyDown(KEY_RIGHT_SHIFT);
            focus((active_ + (backwards ? count - 1 : 1)) % count);
        }

        auto& text = draft_[active_];
        if (IsKeyPressed(KEY_BACKSPACE) || IsKeyPressedRepeat(KEY_BACKSPACE)) {
            if (selected_) text.clear();
            else if (!text.empty()) text.pop_back();
            selected_ = false;
            error_.clear();
        }
        for (int ch = GetCharPressed(); ch > 0; ch = GetCharPressed()) {
            constexpr std::string_view numeric_chars = "0123456789+-.eE";
            if (ch > 127 || numeric_chars.find(static_cast<char>(ch)) == std::string_view::npos) continue;
            if (selected_) text.clear();
            selected_ = false;
            if (text.size() < 24) text.push_back(static_cast<char>(ch));
            error_.clear();
        }
        if (clicked(start_button) || IsKeyPressed(KEY_ENTER) || IsKeyPressed(KEY_KP_ENTER)) {
            if (apply()) return Action::start;
        }
        return Action::editing;
    }

    void draw(bool running) const {
        DrawText("Initial conditions", 28, 17, 28, DARKBLUE);
        DrawText("Both arms use absolute angles.  0° points right, 90° points down.  Positive rotation is clockwise.",
                 28, 54, 14, DARKGRAY);
        DrawText("Pendulum arms", 28, 92, 20, DARKBLUE);
        DrawText("Starting slider values", 414, 92, 20, DARKBLUE);
        for (int i = 0; i < count; ++i) {
            const Rectangle box = input_box(i);
            DrawText(TextFormat("%s (%s)", label(i), units[i]),
                     static_cast<int>(box.x), static_cast<int>(box.y) - 17, 14, DARKGRAY);
            DrawRectangleRec(box, WHITE);
            DrawRectangleLinesEx(box, i == active_ ? 2 : 1, i == active_ ? BLUE : LIGHTGRAY);
            const bool empty = draft_[i].empty();
            const char* text = (empty ? defaults_[i] : draft_[i]).c_str();
            const int x = static_cast<int>(box.x) + 9, y = static_cast<int>(box.y) + 6;
            const bool highlighted = i == active_ && selected_ && !empty;
            if (highlighted) DrawRectangle(x - 1, y - 1, MeasureText(text, 18) + 3, 20, DARKBLUE);
            DrawText(text, x, y, 18, empty ? GRAY : (highlighted ? WHITE : DARKGRAY));
            if (i == active_ && !selected_) {
                const int caret_x = empty ? x : x + MeasureText(text, 18) + 1;
                DrawLine(caret_x, y, caret_x, y + 18, DARKBLUE);
            }
        }
        if (error_.empty()) DrawText("Tab changes field. Enter starts the run. Blank fields use defaults.", 28, 362, 14, DARKGRAY);
        else DrawText(error_.c_str(), 28, 362, 15, MAROON);
        draw_button(defaults_button, "Use defaults", false);
        if (running) draw_button(cancel_button, "Cancel", false);
        draw_button(start_button, running ? "Restart simulation" : "Start simulation", true);
    }

private:
    static constexpr int count = 8;
    static constexpr const char* arm_labels[]{"Upper arm angle", "Lower arm angle", "Upper angular velocity", "Lower angular velocity"};
    static constexpr const char* units[]{"°", "°", "°/s", "°/s", "m/s²", "N·m·s/rad", "kg", "kg"};
    static constexpr Rectangle defaults_button{28, 393, 126, 35};
    static constexpr Rectangle cancel_button{484, 393, 96, 35};
    static constexpr Rectangle start_button{592, 393, 180, 35};
    Sliders sliders_;
    std::array<std::string, count> defaults_, saved_, draft_;
    std::string error_;
    int active_ = 0;
    bool selected_ = true;

    const char* label(int i) const { return i < 4 ? arm_labels[i] : sliders_[i - 4]->label; }
    static Rectangle input_box(int i) { return {i < 4 ? 28.f : 414.f, 142.f + (i % 4) * 57.f, 358, 30}; }
    void focus(int i) { active_ = i; selected_ = true; }

    static void draw_button(Rectangle box, const char* text, bool primary) {
        DrawRectangleRec(box, primary ? DARKBLUE : WHITE);
        DrawRectangleLinesEx(box, 1, primary ? DARKBLUE : LIGHTGRAY);
        const int x = static_cast<int>(box.x + (box.width - MeasureText(text, 16)) / 2);
        DrawText(text, x, static_cast<int>(box.y) + 9, 16, primary ? WHITE : DARKBLUE);
    }

    bool apply() {
        error_.clear();
        std::array<double, count> values;
        for (int i = 0; i < count; ++i) {
            const auto& text = draft_[i].empty() ? defaults_[i] : draft_[i];
            char* end = nullptr;
            errno = 0;
            // Parse slider inputs at the same precision as their inclusive limits.
            values[i] = i < 4 ? std::strtod(text.c_str(), &end) : std::strtof(text.c_str(), &end);
            if (end == text.c_str() || *end != '\0' || errno == ERANGE || !std::isfinite(values[i])) {
                error_ = TextFormat("Enter a finite number for %s.", label(i));
            } else if ((i == 2 || i == 3) && std::abs(values[i]) > 3600.0) {
                error_ = TextFormat("%s must be between -3600 and 3600 °/s.", label(i));
            } else if (i >= 4) {
                const auto& slider = *sliders_[i - 4];
                if (values[i] < slider.minimum || values[i] > slider.maximum) {
                    error_ = TextFormat("%s must be between %g and %g %s.",
                                        label(i), slider.minimum, slider.maximum, units[i]);
                }
            }
            if (!error_.empty()) {
                focus(i);
                return false;
            }
        }
        for (int i = 0; i < 4; ++i) {
            arm_values_deg[i] = values[i];
            sliders_[i]->value = static_cast<float>(values[i + 4]);
        }
        saved_ = draft_;
        return true;
    }
};
