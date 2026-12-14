#pragma once

#include "relay_support.hpp"

#include <optional>
#include <queue>
#include <random>
#include <string>
#include <vector>

namespace relay {

// Identifies which robot a command list, move, or event belongs to.
enum class Robot { Engineer, Scout, Runner };

// Converts a zero-based cell coordinate (e.g., {2, 0}) to A3-style notation ("A3").
std::string cellName(Cell cell);

// Converts a Robot enum to a readable name ("Engineer", "Scout", "Runner").
std::string robotName(Robot robot);

// Task 1: Board terrain helpers and BFS pathfinding.
bool inBounds(const Level& level, Cell cell);
bool isWall(const Level& level, Cell cell);

struct BfsResult {
    int rows = 0;
    int cols = 0;
    std::vector<std::vector<int>> distance;
    std::vector<std::vector<Cell>> parent;
};

// Computes BFS distances and parent links from `start`, optionally treating `blockedTile` as impassable.
BfsResult runBfs(const Level& level, Cell start, std::optional<Cell> blockedTile = std::nullopt);

// Finds a shortest path from `start` to `goal` using BFS (neighbor order: up, right, down, left).
// Returns std::nullopt if start/goal are out of bounds, walls, or unreachable.
// Returns an empty vector if start == goal. Excludes `start` from the returned route.
std::optional<std::vector<Cell>> findPath(
    const Level& level, Cell start, Cell goal, std::optional<Cell> blockedTile = std::nullopt);

// Task 2: Editable per-robot command plans built with BFS routes and Wait ticks.
class Planner {
public:
    Planner();
    explicit Planner(const Level& level);

    void setLevel(const Level& level);
    const Level& level() const { return level_; }

    bool appendRoute(Robot robot, Cell dest);
    void appendWait(Robot robot);
    void clearPlan(Robot robot);
    void clearAll();

    Cell plannedEnd(Robot robot) const;
    const Plans& plans() const { return plans_; }
    const std::string& lastError() const { return lastError_; }

private:
    std::vector<Plans::Command>& listFor(Robot robot);
    const std::vector<Plans::Command>& listFor(Robot robot) const;
    Cell startFor(Robot robot) const;

    Level level_;
    Plans plans_;
    std::string lastError_;
};

// Task 3: Event log record for each robot move attempt during a tick.
struct Event {
    int tick = 0;
    Robot robot = Robot::Engineer;
    Cell from{0, 0};
    Cell attempted{0, 0};
    bool blocked = false;
    std::string reason;
    std::string line; // Formatted summary line, e.g. "Tick 2 | Runner at B3 | C3 blocked by closed gate | Move retained"
};

// Task 3: Deterministic tick-by-tick mission simulation engine.
class Simulation {
public:
    explicit Simulation(const Level& level = trainingLevel());

    void setLevel(const Level& level);
    void start(const Plans& plans);
    ReplayResult stepTick();
    void reset();

    int tick() const { return tick_; }
    Cell position(Robot robot) const;
    bool gateOpen() const { return gateOpen_; }
    bool carryingCore() const { return carryingCore_; }
    Cell cartPosition() const { return cartPos_; }
    bool cartFrozen() const { return cartFrozen_; }
    ReplayResult result() const { return result_; }

    // Returns std::nullopt when the robot's queue is empty; otherwise returns the front Plans::Command
    // (where inner std::nullopt is a Wait and a Cell is a Move).
    std::optional<Plans::Command> nextCommand(Robot robot) const;

    const std::vector<Event>& events() const { return events_; }
    const Level& initialLevel() const { return initialLevel_; }

    std::string formatTickSummary() const;

private:
    std::queue<Plans::Command>& queueFor(Robot robot);
    const std::queue<Plans::Command>& queueFor(Robot robot) const;
    Cell& posRef(Robot robot);
    bool isOccupiedByActor(Cell target, std::optional<Robot> movingRobot) const;
    void updateGateState();

    Level initialLevel_;
    int tick_ = 0;
    Cell engineerPos_{0, 0};
    Cell scoutPos_{0, 0};
    Cell runnerPos_{0, 0};
    Cell cartPos_{0, 0};
    bool gateOpen_ = false;
    bool carryingCore_ = false;
    bool cartFrozen_ = false;
    ReplayResult result_ = ReplayResult::Running;

    std::queue<Plans::Command> engineerQueue_;
    std::queue<Plans::Command> scoutQueue_;
    std::queue<Plans::Command> runnerQueue_;
    std::vector<Event> events_;
    std::vector<std::string> tickLogs_;
};

// Task 5: Maze generation verification counts and seeded iterative DFS maze carver.
struct MazeStats {
    int visitedRooms = 0;
    int carvedPassages = 0;
    int reachableFloor = 0;
};

Level carveMaze7x7(std::mt19937& rng, MazeStats* stats = nullptr);

// Task 6: Report populated by generateLevel() across up to 100 attempts.
struct GenerationReport {
    unsigned int seed = 0;
    int attempt = 0;
    int totalAttempts = 0;
    int visitedRooms = 0;
    int carvedPassages = 0;
    int reachableFloor = 0;
    int routeLength = 0;
    int gateIndex = 0;
    int coreIndex = 0;
    int scoutDelay = 0;
    int deliveryTick = 0;
    Plans winningPlans{};
    std::string failureMessage;
};

// Tasks 5-6: Generates a validated 7x7 Core Relay level from `seed` within 100 attempts.
std::optional<Level> generateLevel(unsigned int seed, GenerationReport& out);

// Task 6 test hook: forces every replay validation to fail so the 100-attempt failure path can be tested.
void setForceReject(bool enabled);

} // namespace relay
