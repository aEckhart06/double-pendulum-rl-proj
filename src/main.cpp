// #include "raylib-cpp.hpp"
#include "../include/objects.h"
#include "../include/engine.h"
#include "../include/simulation_setup.h"
#include "raylib.h"
#include "algorithm"
#include <vector>
#include <iostream>
#include <cmath>
#include <numbers>

namespace {
struct PendulumState {
    double theta_1, theta_2; // radians
    double omega_1, omega_2; // radians per second

    PendulumState operator+(const PendulumState& other) const {
        return {theta_1 + other.theta_1, theta_2 + other.theta_2,
                omega_1 + other.omega_1, omega_2 + other.omega_2};
    }

    PendulumState operator*(double scale) const {
        return {theta_1 * scale, theta_2 * scale, omega_1 * scale, omega_2 * scale};
    }
};

void advance_pendulum(PendulumState& state, double dt, double g, double acc_x,
                      double joint_mass, double tip_mass, double l_1, double l_2,
                      double drag_rate, double hinge_damping) {
    const double total_mass = joint_mass + tip_mass;
    const double mew = tip_mass / total_mass;
    const auto determinant = [mew](double cos_delta) {
        return 1.0 - mew * cos_delta * cos_delta;
    };
    const auto derivative = [=](const PendulumState& s) -> PendulumState {
        const double sin_delta = std::sin(s.theta_1 - s.theta_2);
        const double cos_delta = std::cos(s.theta_1 - s.theta_2);
        const double denominator = determinant(cos_delta);
        // Torque on the second link. The first link feels the opposite torque.
        const double hinge_torque = hinge_damping * (s.omega_1 - s.omega_2);
        // Project the pivot-frame acceleration (-acc_x, g) onto each link's tangent.
        const double B1 = g * std::cos(s.theta_1) + acc_x * std::sin(s.theta_1)
                        - mew * l_2 * s.omega_2 * s.omega_2 * sin_delta
                        - hinge_torque / (total_mass * l_1);
        const double B2 = g * std::cos(s.theta_2) + acc_x * std::sin(s.theta_2)
                        + l_1 * s.omega_1 * s.omega_1 * sin_delta
                        + hinge_torque / (tip_mass * l_2);
        // Mass-proportional drag on both bobs gives -drag_rate * omega after the solve.
        return {s.omega_1, s.omega_2,
                (B1 - mew * B2 * cos_delta) / (l_1 * denominator) - drag_rate * s.omega_1,
                (B2 - B1 * cos_delta) / (l_2 * denominator) - drag_rate * s.omega_2};
    };

    const double forcing_rate = std::sqrt((std::abs(g) + std::abs(acc_x)) / std::min(l_1, l_2));
    // Hinge friction relaxes the relative angular velocity fastest when the links line up.
    const double inverse_length_sum = 1.0 / l_1 + 1.0 / l_2;
    const double max_hinge_rate = hinge_damping * (inverse_length_sum * inverse_length_sum / joint_mass
                                                  + 1.0 / (tip_mass * l_2 * l_2));
    while (dt > 0.0) {
        // Near alignment the acceleration denominator is small. Limit angular travel
        // per RK4 step to resolve the rapid change as the links pass each other.
        const double alignment_scale = std::sqrt(determinant(std::cos(state.theta_1 - state.theta_2)));
        const double rate = forcing_rate + drag_rate + std::abs(state.omega_1) + std::abs(state.omega_2);
        const double step_rate = std::max(rate / (0.05 * alignment_scale), max_hinge_rate);
        const double h = step_rate > 0.0 ? std::min(dt, 1.0 / step_rate) : dt;

        const auto k1 = derivative(state);
        const auto k2 = derivative(state + k1 * (h / 2.0));
        const auto k3 = derivative(state + k2 * (h / 2.0));
        const auto k4 = derivative(state + k3 * h);
        state = state + (k1 + k2 * 2.0 + k3 * 2.0 + k4) * (h / 6.0);
        dt -= h;
    }
}
} // namespace


int main() {
    std::cout << "Hello" << std::endl;
    Vect2 dims_meters = Vect2(16, 9); // 16m X 9m
    float m = 50; // Scale factor: Number of pixels for 1 meter
    float screenWidth = dims_meters.x*m;
    float screenHeight = dims_meters.y*m;

    InitWindow(screenWidth, screenHeight, "Pendulum");
    SetTargetFPS(60);

    const Vect2 initial_position(400.0f, 300.0f);
    Vect2 pos = initial_position;
    Vect2 vel = Vect2(0.0f, 0.0f); // Pixels per second
    Vect2 size = Vect2(20,20); 

    PendulumState initial_pendulum{}, pendulum{};
    float l_1 = 75.0f;
    float l_2 = 75.0f;
    const float g = 9.81f * m;
    constexpr double drag_rate = 0.5; // per second, relative to the pivot
    TuningSlider acceleration{0, "Block acceleration", "%.6g m/s²", 24, 1, 80, 0.5f};
    TuningSlider friction{1, "Hinge friction", "%.6g N·m·s/rad", 0.2f, 0, 2, 0.05f};
    TuningSlider joint_mass{2, "Joint mass", "%.6g kg", 1, 0.001f, 10, 0.001f, true};
    TuningSlider tip_mass{3, "Tip mass", "%.6g kg", 1, 0.001f, 10, 0.001f, true};
    const SimulationSetup::Sliders sliders{&acceleration, &friction, &joint_mass, &tip_mass};
    SimulationSetup setup({-18000.0 / 201.0, -90.0, 0.0, 0.0}, sliders);
    bool setup_open = true;
    bool started = false;
    constexpr double radians_per_degree = std::numbers::pi / 180.0;

    World phys_world = World(g, {});

    while (!WindowShouldClose()) {
        if (!setup_open && IsKeyPressed(KEY_I)) {
            setup.open();
            setup_open = true;
            for (auto* slider : sliders) slider->dragging = false;
        }
        bool restart = false;
        const bool was_in_setup = setup_open;
        if (setup_open) {
            const auto action = setup.update(started);
            if (action == SimulationSetup::Action::editing) {
                BeginDrawing();
                ClearBackground(RAYWHITE);
                setup.draw(started);
                EndDrawing();
                continue;
            }
            setup_open = false;
            if (action == SimulationSetup::Action::start) {
                const auto& arm = setup.arm_values_deg;
                initial_pendulum = {std::remainder(arm[0], 360.0) * radians_per_degree,
                                    std::remainder(arm[1], 360.0) * radians_per_degree,
                                    arm[2] * radians_per_degree, arm[3] * radians_per_degree};
                restart = true;
                started = true;
            }
        } else {
            for (auto* slider : sliders) slider->update();
            restart = IsKeyPressed(KEY_R);
        }
        if (restart) {
            pos = initial_position;
            vel.x = 0.0f;
            pendulum = initial_pendulum;
        }

        const float dt = (restart || was_in_setup) ? 0.0f : GetFrameTime();
        constexpr float speed_limit = 1000.0f;
        float target_vel_x = 0.0f;
        if (IsKeyDown(KEY_LEFT)) target_vel_x = -speed_limit;
        else if (IsKeyDown(KEY_RIGHT)) target_vel_x = speed_limit;
        const float max_speed_change = acceleration.value * m * dt;
        const float next_vel_x = vel.x + std::clamp(target_vel_x - vel.x, -max_speed_change, max_speed_change);
        const double acc_x = dt > 0.0f ? (next_vel_x - vel.x) / dt : 0.0;
        const double hinge_damping = friction.value * m * m; // use pixel units in the solver
        advance_pendulum(pendulum, dt, g, acc_x, joint_mass.value, tip_mass.value, l_1, l_2,
                         drag_rate, hinge_damping);
        pos.x += 0.5f * (vel.x + next_vel_x) * dt;
        vel.x = next_vel_x;

        const float theta_1 = static_cast<float>(pendulum.theta_1);
        const float theta_2 = static_cast<float>(pendulum.theta_2);
        const Vector2 joint{pos.x + l_1 * std::cos(theta_1), pos.y + l_1 * std::sin(theta_1)};
        const Vector2 tip{joint.x + l_2 * std::cos(theta_2), joint.y + l_2 * std::sin(theta_2)};

        BeginDrawing();
        ClearBackground(RAYWHITE);
        DrawLineEx({pos.x, pos.y}, joint, 10, BLUE);
        DrawLineEx(joint, tip, 10, GREEN);
        DrawRectanglePro({pos.x, pos.y, size.x, size.y}, {size.x / 2, size.y / 2}, 0.0f, RED);
        for (const auto* slider : sliders) {
            slider->draw();
        }
        DrawText("Left / Right   Move block       R   Restart swing       I   Initial conditions", 16, 86, 14, DARKGRAY);
        EndDrawing();
    }
    CloseWindow();
    


    // UnloadTexture() and CloseWindow() are called automatically.

    return 0;
}
