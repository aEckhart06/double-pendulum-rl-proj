// #include "raylib-cpp.hpp"
#include "../include/objects.h"
#include "../include/engine.h"
#include "raylib.h"
#include <vector>
#include <iostream>
using namespace std;

int main() {
    Vector2 dims_meters = {16, 9}; // 16m X 9m
    float m = 50; // Scale factor: Number of pixes for 1 meter
    float screenWidth = dims_meters.x*m;
    float screenHeight = dims_meters.y*m;

    InitWindow(screenWidth, screenHeight, "test");
    SetTargetFPS(60);


    vector<Body> bodies = {
        Body(20.0f, Vect2(screenWidth/2, screenHeight/2), Vect2(0,0), Vect2(0,0), 0, 1)
    };
    World phys_world = World(9.81*m, bodies);

    float t = 0.0f;
    while (!WindowShouldClose()) {

        float dt = GetFrameTime();

        // Test code for applying an impulse 
        if (t < 0.1) {
            phys_world.bodies[0].apply_impulse(Vect2(300,-300), Vect2(phys_world.bodies[0].pos.x-10, phys_world.bodies[0].pos.y-10));
        }

        phys_world.update_state(dt);

        BeginDrawing();
        ClearBackground(RAYWHITE);
        
        for (Body& b : phys_world.bodies) {
            DrawPoly({b.pos.x, b.pos.y}, 4, 25, b.theta, RED); 
        }
        
        EndDrawing();
        t += dt;
    }
    CloseWindow();
    


    // UnloadTexture() and CloseWindow() are called automatically.

    return 0;
}