// #include "raylib-cpp.hpp"
#include "../include/objects.h"
#include "../include/engine.h"
#include "raylib.h"
#include "algorithm"
#include <vector>
#include <iostream>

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
    float theta_1 = 0.0f;
    float theta_2 = 0.0f;
    float omega_1 = 0.0f;
    float omega_2 = 0.0f;
    float alpha_1 = 0.0f;
    float alpha_2 = 0.0f;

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





        // //////////////////////////

        BeginDrawing();
        ClearBackground(RAYWHITE);

        DrawRectangleV({pos.x, pos.y}, {size.x, size.y}, RED);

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