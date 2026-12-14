#pragma once

#include <array>
#include <functional>
#include <optional>
#include <string>
#include <vector>

namespace relay {

inline constexpr int tickLimit = 12;

struct Cell {
    int row;
    int col;
};

inline bool operator==(Cell a, Cell b) {
    return a.row == b.row && a.col == b.col;
}

struct Level {
    std::vector<std::string> terrain; // '#' is a wall, '.' is walkable.
    Cell engineer;
    Cell scout;
    Cell runner;
    Cell plate;
    Cell gate;
    Cell switchTile;
    Cell core;
    Cell exit;
    Cell cartParking;
};

struct SupportPlacement {
    Cell engineer;
    Cell plate;
    Cell scout;
    Cell switchTile;
};

struct Plans {
    // A destination is a Move. std::nullopt is a one-tick Wait.
    using Command = std::optional<Cell>;
    std::vector<Command> engineer;
    std::vector<Command> scout;
    std::vector<Command> runner;
};

Level trainingLevel();
Plans trainingPlan();

// Supply the floor tiles reachable with the gate blocked.
// runnerRoute includes the Runner start and exit.
std::vector<SupportPlacement> supportPlacements(
    const std::vector<Cell>& reachable, const std::vector<Cell>& runnerRoute);

enum class ReplayResult { Running, Delivered, Failed };

struct ReplayHooks {
    std::function<void(const Level&, const Plans&)> start;
    std::function<ReplayResult()> step;
};

struct WinningReplay {
    Plans plans;
    int deliveryTick;
};

// Routes exclude each robot's start and include its objective.
// The Runner route must pass through the core before ending at the exit.
std::optional<WinningReplay> validateReplay(
    const Level& level, const Plans& directRoutes, const ReplayHooks& replay);

} // namespace relay
