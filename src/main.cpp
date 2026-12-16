// #include "raylib-cpp.hpp"
#include "../include/objects.h"
#include "../include/engine.h"
#include "raylib.h"
#include "algorithm"
#include <vector>
#include <iostream>
#include <cmath>
#include <numbers>

float dwdt_1(float theta_1, float theta_2, float omega_1, float omega_2, float g, float mew, Vect2 acc, float l_1, float l_2) {

    float theta_1_rad = (std::numbers::pi * theta_1) / 180.0;
    float theta_2_rad = (std::numbers::pi * theta_2) / 180.0;

    float B1 = g*std::sin(theta_1_rad) - acc.x*std::cos(theta_1_rad) - mew * l_2 * std::pow(omega_2, 2) * std::sin(theta_1_rad - theta_2_rad);
    float B2 = g*std::sin(theta_2_rad) - acc.x*std::cos(theta_2_rad) + l_1 * std::pow(omega_1, 2) * std::sin(theta_1_rad - theta_2_rad);
    return (B1 - mew * B2 * std::cos(theta_1_rad - theta_2_rad)) / (l_1 * (1 - mew * std::cos(theta_1_rad - theta_2_rad)));
}

Vect2 compute_state_1(Vect2 state) {
    return Vect2(state.y, dwdt_1());
}


int main() {
    std::cout << "Hello" << std::endl;
    Vect2 dims_meters = Vect2(16, 9); // 16m X 9m
    float m = 50; // Scale factor: Number of pixels for 1 meter
    float screenWidth = dims_meters.x*m;
    float screenHeight = dims_meters.y*m;

    InitWindow(screenWidth, screenHeight, "test");
    SetTargetFPS(60);

    Vect2 pos = Vect2(400.0f, 300.0f);
    Vect2 vel = Vect2(0.0f, 0.0f); // Pixels per second
    Vect2 acc = Vect2(0.0f, 0.0f);
    Vect2 size = Vect2(20,20); 

    float theta_1 = 45.0f;
    float theta_2 = -45.0f;
    float omega_1 = 0.0f;
    float omega_2 = 0.0f;
    float alpha_1 = 0.0f;
    float alpha_2 = 0.0f;
    float l_1 = 75.0f;
    float l_2 = 75.0f;
    float mass = 10.0f;
    float joint_mass = 0.001f;
    float g = -9.81*m;
    float mew = mass / (joint_mass + mass);


    World phys_world = World(9.81*m, {});

    float t = 0.0f;
    while (!WindowShouldClose()) {

        // INPUT KEYS
        if (IsKeyDown(KEY_LEFT)) {
            acc.x = -4000;
        }
        else if (IsKeyDown(KEY_RIGHT)) {
            acc.x = 4000;
        }
        else {acc.x = -50*vel.x;}

        float dt = GetFrameTime();
        
        // //////////////////////////
        // phys_world.update_state(dt);   


        float theta_1_rad = (std::numbers::pi * theta_1) / 180.0;
        float theta_2_rad = (std::numbers::pi * theta_2) / 180.0;

        // first pendulum
        DrawLineEx({pos.x, pos.y},{pos.x + l_1 * std::cos(theta_1_rad), pos.y + l_1 * std::sin(theta_1_rad)}, 10,BLUE);

        // second pendulum
        DrawLineEx({pos.x + l_1 * std::cos(theta_1_rad), pos.y + l_1 * std::sin(theta_1_rad)},{pos.x + l_1 * std::cos(theta_1_rad) + l_2 * std::cos(theta_2_rad), pos.y + l_1 * std::sin(theta_1_rad) + l_2 * std::sin(theta_2_rad)}, 10,GREEN);
        
        
        float B1 = g*std::sin(theta_1_rad) - acc.x*std::cos(theta_1_rad) - mew * l_2 * std::pow(omega_2, 2) * std::sin(theta_1_rad - theta_2_rad);
        float B2 = g*std::sin(theta_2_rad) - acc.x*std::cos(theta_2_rad) + l_1 * std::pow(omega_1, 2) * std::sin(theta_1_rad - theta_2_rad);

        
        float dwdt_2 = (B2 - B1 * std::cos(theta_1_rad - theta_2_rad)) / (l_2 * (1 - mew * std::cos(theta_1_rad - theta_2_rad)));

        // compute alpha_1 and alpha_2 using RK4
        Vect2 state_1 = Vect2(theta_1, omega_1);
        Vect2 state_1_dt = Vect2(omega_1, dwdt_1());


        // float k1 = dt * dwdt_1;

        theta_1_rad = (std::numbers::pi * theta_1 + omega_1*(dt/2)) / 180.0;
        theta_2_rad = (std::numbers::pi * theta_2 + omega_2*(dt/2)) / 180.0;
        float _B1 = g*std::sin(theta_1_rad) - acc.x*std::cos(theta_1_rad) - mew * l_2 * std::pow(omega_2 + alpha_2 * (dt/2), 2) * std::sin(theta_1_rad - theta_2_rad);
        float _B2 = g*std::sin(theta_2_rad) - acc.x*std::cos(theta_2_rad) + l_1 * std::pow(omega_1 + alpha_1 * (dt/2), 2) * std::sin(theta_1_rad - theta_2_rad);
        // float k2 = dt* (omega_1 + k1/2);
        //float k2 = dt * (_B1 - mew * _B2 * std::cos(theta_1_rad - theta_2_rad)) / (l_1 * (1 - mew * std::cos(theta_1_rad - theta_2_rad)));

        // float k3 = dt* 


        // update system state
        omega_1 += alpha_1 * dt;
        omega_2 += alpha_2 * dt;
        theta_1 += omega_1 * dt;
        theta_2 += omega_2 * dt;

        // theta_1 = theta_1 + (1/6) * (k1 + 2*k2 + 2*k3 + k4);



        // //////////////////////////

        BeginDrawing();
        ClearBackground(RAYWHITE);

        DrawRectanglePro({pos.x, pos.y, size.x, size.y}, {size.x / 2, size.y / 2}, 0.0f, RED);

        if (vel.x <= 0) { vel.x = std::max(vel.x+acc.x*dt, -1000.0f); }
        else if (vel.x > 0) { vel.x = std::min(vel.x+acc.x*dt, 1000.0f); }
        
        pos.x += vel.x*dt;
        
        
        EndDrawing();
        t += dt;
    }
    CloseWindow();
    


    // UnloadTexture() and CloseWindow() are called automatically.

    return 0;
}