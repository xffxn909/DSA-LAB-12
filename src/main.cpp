#include "raylib.h"
#include "relay_sim.hpp"

#include <algorithm>
#include <cctype>
#include <string>

namespace {
using namespace relay;

enum class Mode { Planning, Running, Paused, Finished };
enum class Screen { Game, Warmup };

struct AppState {
    Level level = trainingLevel();
    Planner planner{level};
    Simulation simulation{level};
    Mode mode = Mode::Planning;
    Screen screen = Screen::Game;
    float playbackTimer = 0.0f;
    Robot selected = Robot::Engineer;
    std::string seedText = "42";
    std::string message = "Select a robot, then click a destination.";
    bool seedFocused = false;
    int warmupTick = 0;
    int warmupSelected = -1;
    bool warmupRunning = false;
    bool warmupPaused = false;
    float warmupTimer = 0.0f;
};

constexpr int screenWidth = 1180;
constexpr int screenHeight = 780;

void drawButton(Rectangle bounds, const char* label, bool enabled = true) {
    const bool hover = CheckCollisionPointRec(GetMousePosition(), bounds);
    Color fill = enabled ? (hover ? Color{213, 229, 246, 255} : Color{232, 239, 247, 255})
                         : Color{225, 225, 225, 255};
    DrawRectangleRec(bounds, fill);
    DrawRectangleLinesEx(bounds, 1.0f, Color{105, 124, 145, 255});
    const int fontSize = 17;
    DrawText(label, static_cast<int>(bounds.x + 10), static_cast<int>(bounds.y + (bounds.height - fontSize) / 2),
             fontSize, enabled ? DARKGRAY : GRAY);
}

bool button(Rectangle bounds, const char* label, bool enabled = true) {
    drawButton(bounds, label, enabled);
    return enabled && CheckCollisionPointRec(GetMousePosition(), bounds) && IsMouseButtonPressed(MOUSE_BUTTON_LEFT);
}

const char* modeName(Mode mode) {
    switch (mode) {
    case Mode::Planning: return "Planning";
    case Mode::Running: return "Running";
    case Mode::Paused: return "Paused";
    case Mode::Finished: return "Finished";
    }
    return "Planning";
}

Cell robotPosition(const AppState& app, Robot robot) {
    if (app.mode == Mode::Planning) {
        if (robot == Robot::Engineer) return app.level.engineer;
        if (robot == Robot::Scout) return app.level.scout;
        return app.level.runner;
    }
    return app.simulation.position(robot);
}

std::string commandText(const Plans::Command& command) {
    return command ? "Move " + cellName(*command) : "Wait";
}

void drawRobot(Cell cell, const char* label, Color color, int x, int y, int tileSize, bool selected) {
    const Vector2 center{static_cast<float>(x + cell.col * tileSize + tileSize / 2),
                         static_cast<float>(y + cell.row * tileSize + tileSize / 2)};
    DrawCircleV(center, tileSize * 0.29f, color);
    DrawCircleLines(static_cast<int>(center.x), static_cast<int>(center.y), tileSize * 0.29f,
                    selected ? GOLD : DARKGRAY);
    DrawText(label, static_cast<int>(center.x) - 8, static_cast<int>(center.y) - 10, 20, WHITE);
}

void drawPlan(const AppState& app, Robot robot, int originX, int originY, int tileSize, Color color) {
    const auto& commands = robot == Robot::Engineer ? app.planner.plans().engineer
                         : robot == Robot::Scout ? app.planner.plans().scout
                                                 : app.planner.plans().runner;
    for (const auto& command : commands) {
        if (!command) continue;
        const Cell cell = *command;
        DrawRectangle(originX + cell.col * tileSize + 5, originY + cell.row * tileSize + 5,
                      tileSize - 10, tileSize - 10, Fade(color, 0.34f));
    }
}

bool pointInBoard(Vector2 point, int x, int y, int cols, int rows, int tileSize) {
    return point.x >= x && point.y >= y && point.x < x + cols * tileSize && point.y < y + rows * tileSize;
}

void startSimulation(AppState& app) {
    app.simulation.start(app.planner.plans());
    app.mode = Mode::Running;
    app.playbackTimer = 0.0f;
    app.message = "Simulation started.";
}

void stepSimulation(AppState& app) {
    const ReplayResult result = app.simulation.stepTick();
    if (result == ReplayResult::Delivered) {
        app.mode = Mode::Finished;
        app.message = "Mission delivered.";
    } else if (result == ReplayResult::Failed) {
        app.mode = Mode::Finished;
        app.message = "Mission failed or reached the tick limit.";
    }
}

void handleGameInput(AppState& app, int boardX, int boardY, int tileSize) {
    const bool editable = app.mode == Mode::Planning;
    const int panelX = 610;
    const bool mousePressed = IsMouseButtonPressed(MOUSE_BUTTON_LEFT);

    if (button({panelX, 78, 145, 34}, "Load Fixed Map")) {
        app.level = trainingLevel();
        app.planner.setLevel(app.level);
        app.planner.clearAll();
        app.simulation.setLevel(app.level);
        app.mode = Mode::Planning;
        app.playbackTimer = 0.0f;
        app.message = "Fixed training map loaded.";
    }
    if (button({panelX + 155, 78, 105, 34}, "Generate")) {
        const unsigned seed = app.seedText.empty() ? 0u : static_cast<unsigned>(std::stoul(app.seedText));
        GenerationReport report;
        const auto generated = generateLevel(seed, report);
        if (generated) {
            app.level = *generated;
            app.planner.setLevel(app.level);
            app.planner.clearAll();
            app.simulation.setLevel(app.level);
            app.mode = Mode::Planning;
            app.message = "Generated seed " + std::to_string(seed) + ", attempt " +
                          std::to_string(report.attempt) + ". Plan a mission.";
        } else {
            app.message = report.failureMessage + " Loaded fixed map instead.";
            app.level = trainingLevel();
            app.planner.setLevel(app.level);
            app.planner.clearAll();
            app.simulation.setLevel(app.level);
            app.mode = Mode::Planning;
        }
    }

    if (app.seedFocused) {
        int key = GetCharPressed();
        while (key > 0) {
            if (std::isdigit(key) && app.seedText.size() < 10) app.seedText.push_back(static_cast<char>(key));
            key = GetCharPressed();
        }
        if (IsKeyPressed(KEY_BACKSPACE) && !app.seedText.empty()) app.seedText.pop_back();
    }
    Rectangle seedBox{panelX + 270.0f, 78.0f, 120.0f, 34.0f};
    if (mousePressed && CheckCollisionPointRec(GetMousePosition(), seedBox)) app.seedFocused = true;
    else if (mousePressed && !CheckCollisionPointRec(GetMousePosition(), seedBox)) app.seedFocused = false;

    if (button({panelX, 120, 100, 34}, "Run", editable || app.mode == Mode::Paused)) {
        if (editable) startSimulation(app);
        else app.mode = Mode::Running;
    }
    if (button({panelX + 110, 120, 100, 34}, "Pause", app.mode == Mode::Running)) app.mode = Mode::Paused;
    if (button({panelX + 220, 120, 100, 34}, "Step", editable || app.mode == Mode::Paused)) {
        if (editable) {
            startSimulation(app);
            app.mode = Mode::Paused;
        }
        stepSimulation(app);
        if (app.mode != Mode::Finished) app.mode = Mode::Paused;
    }
    if (button({panelX + 330, 120, 100, 34}, "Reset", app.mode != Mode::Planning)) {
        app.simulation.reset();
        app.playbackTimer = 0.0f;
        app.mode = Mode::Planning;
        app.message = "Reset to the start. Plans are kept.";
    }

    if (!editable || !mousePressed) return;
    const Vector2 mouse = GetMousePosition();
    const int cols = app.level.terrain.empty() ? 0 : static_cast<int>(app.level.terrain.front().size());
    const int rows = static_cast<int>(app.level.terrain.size());
    if (!pointInBoard(mouse, boardX, boardY, cols, rows, tileSize)) return;
    const Cell clicked{static_cast<int>((mouse.y - boardY) / tileSize),
                       static_cast<int>((mouse.x - boardX) / tileSize)};
    for (Robot robot : {Robot::Engineer, Robot::Scout, Robot::Runner}) {
        if (robotPosition(app, robot) == clicked) {
            app.selected = robot;
            app.message = std::string(robotName(robot)) + " selected.";
            return;
        }
    }
    if (app.planner.appendRoute(app.selected, clicked)) {
        app.message = std::string(robotName(app.selected)) + " route extended to " + cellName(clicked) + ".";
    } else {
        app.message = app.planner.lastError();
    }
}

void drawGame(AppState& app) {
    const int rows = static_cast<int>(app.level.terrain.size());
    const int cols = rows ? static_cast<int>(app.level.terrain.front().size()) : 0;
    const int tileSize = std::max(1, std::min(520 / std::max(cols, 1), 570 / std::max(rows, 1)));
    const int boardX = 42;
    const int boardY = 145;
    const int panelX = 610;

    DrawText("Core Relay", 32, 22, 32, Color{35, 54, 78, 255});
    DrawText("Planning, simulation playback, and map generation", 34, 58, 17, GRAY);
    DrawText("Map", boardX, 105, 18, DARKGRAY);
    DrawText(TextFormat("%d x %d", cols, rows), boardX + 56, 105, 18, GRAY);

    for (int row = 0; row < rows; ++row) {
        for (int col = 0; col < cols; ++col) {
            const bool wall = app.level.terrain[row][col] == '#';
            const Rectangle tile{static_cast<float>(boardX + col * tileSize),
                                 static_cast<float>(boardY + row * tileSize),
                                 static_cast<float>(tileSize), static_cast<float>(tileSize)};
            DrawRectangleRec(tile, wall ? Color{74, 81, 91, 255} : Color{242, 245, 239, 255});
            DrawRectangleLinesEx(tile, 1.0f, Color{177, 187, 193, 255});
            if (row == 0) DrawText(TextFormat("%c", 'A' + col), boardX + col * tileSize + tileSize / 2 - 5, boardY - 23, 16, DARKGRAY);
            if (col == 0) DrawText(TextFormat("%d", row + 1), boardX - 20, boardY + row * tileSize + tileSize / 2 - 8, 16, DARKGRAY);
        }
    }
    drawPlan(app, Robot::Engineer, boardX, boardY, tileSize, BLUE);
    drawPlan(app, Robot::Scout, boardX, boardY, tileSize, GREEN);
    drawPlan(app, Robot::Runner, boardX, boardY, tileSize, ORANGE);
    const auto marker = [&](Cell cell, const char* text, Color color) {
        const int x = boardX + cell.col * tileSize;
        const int y = boardY + cell.row * tileSize;
        DrawCircle(x + tileSize - 12, y + 12, 8, color);
        DrawText(text, x + tileSize - 17, y + 6, 10, WHITE);
    };
    marker(app.level.plate, "P", PURPLE);
    marker(app.level.switchTile, "S", GREEN);
    marker(app.level.exit, "X", RED);
    marker(app.level.cartParking, "C", DARKBLUE);
    const bool gateOpen = app.mode == Mode::Planning ? app.level.engineer == app.level.plate : app.simulation.gateOpen();
    const int gateX = boardX + app.level.gate.col * tileSize;
    const int gateY = boardY + app.level.gate.row * tileSize;
    DrawRectangle(gateX + tileSize / 3, gateY + tileSize / 3, tileSize / 3, tileSize / 3, gateOpen ? SKYBLUE : MAROON);
    DrawText("G", gateX + tileSize / 2 - 6, gateY + tileSize / 2 - 9, 18, WHITE);

    const Cell coreCell = app.mode != Mode::Planning && app.simulation.carryingCore()
                              ? app.simulation.position(Robot::Runner) : app.level.core;
    marker(coreCell, app.mode != Mode::Planning && app.simulation.carryingCore() ? "*" : "K", GOLD);
    const Cell cart = app.mode == Mode::Planning ? app.level.cartParking : app.simulation.cartPosition();
    DrawRectangle(boardX + cart.col * tileSize + tileSize / 4, boardY + cart.row * tileSize + tileSize / 4,
                  tileSize / 2, tileSize / 2, app.mode != Mode::Planning && app.simulation.cartFrozen() ? GRAY : DARKBLUE);

    drawRobot(robotPosition(app, Robot::Engineer), "E", BLUE, boardX, boardY, tileSize, app.selected == Robot::Engineer);
    drawRobot(robotPosition(app, Robot::Scout), "S", GREEN, boardX, boardY, tileSize, app.selected == Robot::Scout);
    drawRobot(robotPosition(app, Robot::Runner), "R", ORANGE, boardX, boardY, tileSize, app.selected == Robot::Runner);

    const auto& eventHistory = app.simulation.events();
    const auto blocked = std::find_if(eventHistory.rbegin(), eventHistory.rend(),
                                      [](const Event& event) { return event.blocked; });
    if (blocked != eventHistory.rend()) {
        DrawRectangleLinesEx({static_cast<float>(boardX + blocked->attempted.col * tileSize + 3),
                              static_cast<float>(boardY + blocked->attempted.row * tileSize + 3),
                              static_cast<float>(tileSize - 6), static_cast<float>(tileSize - 6)}, 4.0f, RED);
    }

    DrawText("Map controls", panelX, 25, 20, DARKGRAY);
    drawButton({static_cast<float>(panelX), 78, 145, 34}, "Load Fixed Map");
    drawButton({static_cast<float>(panelX + 155), 78, 105, 34}, "Generate");
    Rectangle seedBox{static_cast<float>(panelX + 270), 78, 120, 34};
    DrawRectangleRec(seedBox, WHITE);
    DrawRectangleLinesEx(seedBox, 1.0f, app.seedFocused ? BLUE : GRAY);
    DrawText(app.seedText.c_str(), panelX + 279, 86, 18, DARKGRAY);
    DrawText("Seed", panelX + 395, 87, 16, GRAY);

    drawButton({static_cast<float>(panelX), 120, 100, 34}, "Run", app.mode == Mode::Planning || app.mode == Mode::Paused);
    drawButton({static_cast<float>(panelX + 110), 120, 100, 34}, "Pause", app.mode == Mode::Running);
    drawButton({static_cast<float>(panelX + 220), 120, 100, 34}, "Step", app.mode == Mode::Planning || app.mode == Mode::Paused);
    drawButton({static_cast<float>(panelX + 330), 120, 100, 34}, "Reset", app.mode != Mode::Planning);

    DrawText("Mission planning", panelX, 184, 20, DARKGRAY);
    const std::string selectedName = robotName(app.selected);
    DrawText(TextFormat("Selected: %s    Mode: %s", selectedName.c_str(), modeName(app.mode)), panelX, 211, 17, DARKGRAY);
    if (button({static_cast<float>(panelX), 244, 115, 32}, "Add Wait", app.mode == Mode::Planning)) {
        app.planner.appendWait(app.selected);
        app.message = std::string("Wait added for ") + robotName(app.selected) + ".";
    }
    if (button({static_cast<float>(panelX + 125), 244, 125, 32}, "Clear Plan", app.mode == Mode::Planning)) {
        app.planner.clearPlan(app.selected);
        app.message = std::string(robotName(app.selected)) + " plan cleared.";
    }
    const auto drawCommands = [&](Robot robot, int y, Color color) {
        DrawText(robotName(robot).c_str(), panelX, y, 17, color);
        const auto& commands = robot == Robot::Engineer ? app.planner.plans().engineer
                             : robot == Robot::Scout ? app.planner.plans().scout
                                                     : app.planner.plans().runner;
        std::string line;
        for (const auto& command : commands) {
            const std::string part = commandText(command);
            if (!line.empty()) line += "  |  ";
            line += part;
        }
        DrawText(line.empty() ? "(no commands)" : line.c_str(), panelX + 105, y, 15, DARKGRAY);
    };
    drawCommands(Robot::Engineer, 290, BLUE);
    drawCommands(Robot::Scout, 318, GREEN);
    drawCommands(Robot::Runner, 346, ORANGE);
    DrawText("Planned route cells are tinted by robot.", panelX, 376, 14, GRAY);

    const ReplayResult result = app.simulation.result();
    const char* outcome = result == ReplayResult::Delivered ? "Delivered" : result == ReplayResult::Failed ? "Failed" : "Running";
    DrawText(TextFormat("Tick %d / %d    Outcome: %s", app.simulation.tick(), tickLimit, outcome), panelX, 412, 19, DARKGRAY);
    DrawText(TextFormat("Cart: %s", app.mode == Mode::Planning || !app.simulation.cartFrozen() ? "moving" : "frozen"), panelX, 440, 16, DARKGRAY);
    DrawText("Next commands", panelX, 473, 18, DARKGRAY);
    int commandY = 499;
    for (Robot robot : {Robot::Engineer, Robot::Scout, Robot::Runner}) {
        const auto next = app.simulation.nextCommand(robot);
        const std::string text = next ? commandText(*next) : "(empty)";
        DrawText(TextFormat("%s: %s", robotName(robot).c_str(), text.c_str()), panelX, commandY, 15, DARKGRAY);
        commandY += 22;
    }
    DrawText("Recent events", panelX, 574, 18, DARKGRAY);
    const auto& events = app.simulation.events();
    const std::size_t first = events.size() > 5 ? events.size() - 5 : 0;
    int eventY = 600;
    for (std::size_t i = first; i < events.size(); ++i) {
        const Event& event = events[i];
        DrawText(event.line.c_str(), panelX, eventY, 13, event.blocked ? RED : DARKGRAY);
        eventY += 20;
    }
    DrawText(app.message.c_str(), panelX, 720, 14, DARKGRAY);

    handleGameInput(app, boardX, boardY, tileSize);
}

void drawWarmup(AppState& app) {
    constexpr int originX = 150;
    constexpr int originY = 125;
    constexpr int tile = 78;
    DrawText("Raylib warm-up: practice grid", 36, 28, 28, Color{35, 54, 78, 255});
    DrawText(TextFormat("Tick %d", app.warmupTick), 600, 125, 30, DARKGRAY);
    for (int row = 0; row < 5; ++row) {
        for (int col = 0; col < 5; ++col) {
            const Rectangle rect{static_cast<float>(originX + col * tile), static_cast<float>(originY + row * tile),
                                 static_cast<float>(tile), static_cast<float>(tile)};
            DrawRectangleRec(rect, row * 5 + col == app.warmupSelected ? SKYBLUE : Color{239, 243, 247, 255});
            DrawRectangleLinesEx(rect, 1.0f, DARKGRAY);
            DrawText(TextFormat("%c%d", 'A' + col, row + 1), originX + col * tile + 25, originY + row * tile + 28, 18, DARKGRAY);
        }
    }
    if (button({600, 180, 115, 38}, app.warmupRunning ? "Running" : "Run", !app.warmupRunning)) {
        app.warmupRunning = true;
        app.warmupPaused = false;
    }
    if (button({730, 180, 115, 38}, "Pause", app.warmupRunning)) app.warmupRunning = false;
    if (button({860, 180, 115, 38}, "Step", !app.warmupRunning)) ++app.warmupTick;
    if (button({600, 230, 180, 38}, "Back to Core Relay")) app.screen = Screen::Game;
    DrawText("Click tiles to select. Outside clicks are ignored.", 600, 300, 17, GRAY);
    if (app.warmupRunning) {
        app.warmupTimer += GetFrameTime();
        while (app.warmupTimer >= 0.5f) {
            ++app.warmupTick;
            app.warmupTimer -= 0.5f;
        }
    }
    if (IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) {
        const Vector2 mouse = GetMousePosition();
        if (pointInBoard(mouse, originX, originY, 5, 5, tile)) {
            const int col = static_cast<int>((mouse.x - originX) / tile);
            const int row = static_cast<int>((mouse.y - originY) / tile);
            app.warmupSelected = row * 5 + col;
        }
    }
}
} // namespace

int main() {
    AppState app;
    InitWindow(screenWidth, screenHeight, "Core Relay");
    SetTargetFPS(60);
    while (!WindowShouldClose()) {
        if (app.mode == Mode::Running) {
            app.playbackTimer += GetFrameTime();
            while (app.playbackTimer >= 0.5f && app.mode == Mode::Running) {
                app.playbackTimer -= 0.5f;
                stepSimulation(app);
            }
        }
        BeginDrawing();
        ClearBackground(Color{250, 251, 253, 255});
        if (button({1010, 22, 135, 34}, app.screen == Screen::Game ? "Warm-up" : "Game")) {
            app.screen = app.screen == Screen::Game ? Screen::Warmup : Screen::Game;
        }
        if (app.screen == Screen::Game) drawGame(app);
        else drawWarmup(app);
        EndDrawing();
    }
    CloseWindow();
    return 0;
}
