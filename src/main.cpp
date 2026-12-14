#include "raylib.h"

int main() {
    InitWindow(960, 640, "Core Relay Starter");
    SetTargetFPS(60);

    while (!WindowShouldClose()) {
        // Warm-up. Read mouse input and update the practice counter here.
        BeginDrawing();
        ClearBackground(RAYWHITE);
        DrawText("Core Relay starter project", 32, 32, 28, DARKGRAY);
        // Warm-up. Draw the practice grid and controls here.
        EndDrawing();
    }

    CloseWindow();
    return 0;
}
