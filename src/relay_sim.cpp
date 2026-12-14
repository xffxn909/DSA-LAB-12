#include "relay_sim.hpp"

#include <algorithm>
#include <sstream>

namespace relay {

std::string cellName(Cell cell) {
    if (cell.row >= 0 && cell.col >= 0 && cell.col < 26) {
        return std::string(1, static_cast<char>('A' + cell.col)) + std::to_string(cell.row + 1);
    }
    return "(" + std::to_string(cell.row) + "," + std::to_string(cell.col) + ")";
}

std::string robotName(Robot robot) {
    switch (robot) {
    case Robot::Engineer: return "Engineer";
    case Robot::Scout: return "Scout";
    case Robot::Runner: return "Runner";
    }
    return "Unknown";
}

// Checks whether cell coordinates fall inside the level's rectangular terrain grid.
bool inBounds(const Level& level, Cell cell) {
    if (cell.row < 0 || cell.row >= static_cast<int>(level.terrain.size())) {
        return false;
    }
    return cell.col >= 0 && cell.col < static_cast<int>(level.terrain[cell.row].size());
}

// Returns true when a cell is out of bounds or marked as a wall ('#').
bool isWall(const Level& level, Cell cell) {
    if (!inBounds(level, cell)) {
        return true;
    }
    return level.terrain[cell.row][cell.col] == '#';
}

// Runs breadth-first search from `start`, exploring neighbors in UP, RIGHT, DOWN, LEFT order.
// Cells are marked visited (distance >= 0) and given a parent when enqueued.
BfsResult runBfs(const Level& level, Cell start, std::optional<Cell> blockedTile) {
    BfsResult result;
    result.rows = static_cast<int>(level.terrain.size());
    result.cols = result.rows > 0 ? static_cast<int>(level.terrain[0].size()) : 0;
    result.distance.assign(result.rows, std::vector<int>(result.cols, -1));
    result.parent.assign(result.rows, std::vector<Cell>(result.cols, Cell{-1, -1}));

    if (isWall(level, start) || (blockedTile && start == *blockedTile)) {
        return result;
    }

    // Exact neighbor order mandated by Task 1: up, right, down, left.
    constexpr int dRow[4] = {-1, 0, 1, 0};
    constexpr int dCol[4] = {0, 1, 0, -1};

    std::queue<Cell> frontier;
    result.distance[start.row][start.col] = 0;
    frontier.push(start);

    while (!frontier.empty()) {
        const Cell curr = frontier.front();
        frontier.pop();

        for (int dir = 0; dir < 4; ++dir) {
            const Cell next{curr.row + dRow[dir], curr.col + dCol[dir]};
            if (isWall(level, next)) {
                continue;
            }
            if (blockedTile && next == *blockedTile) {
                continue;
            }
            if (result.distance[next.row][next.col] != -1) {
                continue;
            }
            // Mark visited and record parent at enqueue time to avoid duplicate pushes.
            result.distance[next.row][next.col] = result.distance[curr.row][curr.col] + 1;
            result.parent[next.row][next.col] = curr;
            frontier.push(next);
        }
    }

    return result;
}

// Reconstructs a shortest BFS path from `start` to `goal`, omitting `start`.
// Returns std::nullopt if either endpoint is invalid/unreachable; returns {} if start == goal.
std::optional<std::vector<Cell>> findPath(
    const Level& level, Cell start, Cell goal, std::optional<Cell> blockedTile) {
    if (isWall(level, start) || isWall(level, goal)) {
        return std::nullopt;
    }
    if (blockedTile && (start == *blockedTile || goal == *blockedTile)) {
        return std::nullopt;
    }
    if (start == goal) {
        return std::vector<Cell>{};
    }

    const BfsResult bfs = runBfs(level, start, blockedTile);
    if (bfs.distance[goal.row][goal.col] == -1) {
        return std::nullopt;
    }

    // Walk parent pointers backward from goal to start, then reverse.
    std::vector<Cell> path;
    for (Cell curr = goal; !(curr == start); curr = bfs.parent[curr.row][curr.col]) {
        path.push_back(curr);
    }
    std::reverse(path.begin(), path.end());
    return path;
}

Planner::Planner() : level_(trainingLevel()) {}
Planner::Planner(const Level& level) : level_(level) {}
void Planner::setLevel(const Level& level) { level_ = level; clearAll(); }
bool Planner::appendRoute(Robot, Cell) { return false; }
void Planner::appendWait(Robot) {}
void Planner::clearPlan(Robot) {}
void Planner::clearAll() { plans_ = {}; lastError_.clear(); }
Cell Planner::plannedEnd(Robot robot) const { return startFor(robot); }
std::vector<Plans::Command>& Planner::listFor(Robot robot) {
    switch (robot) {
    case Robot::Engineer: return plans_.engineer;
    case Robot::Scout: return plans_.scout;
    case Robot::Runner: return plans_.runner;
    }
    return plans_.runner;
}
const std::vector<Plans::Command>& Planner::listFor(Robot robot) const {
    switch (robot) {
    case Robot::Engineer: return plans_.engineer;
    case Robot::Scout: return plans_.scout;
    case Robot::Runner: return plans_.runner;
    }
    return plans_.runner;
}
Cell Planner::startFor(Robot robot) const {
    switch (robot) {
    case Robot::Engineer: return level_.engineer;
    case Robot::Scout: return level_.scout;
    case Robot::Runner: return level_.runner;
    }
    return level_.runner;
}

Simulation::Simulation(const Level& level) : initialLevel_(level) { reset(); }
void Simulation::setLevel(const Level& level) { initialLevel_ = level; reset(); }
void Simulation::start(const Plans&) { reset(); }
ReplayResult Simulation::stepTick() { return result_; }
void Simulation::reset() {
    tick_ = 0;
    engineerPos_ = initialLevel_.engineer;
    scoutPos_ = initialLevel_.scout;
    runnerPos_ = initialLevel_.runner;
    cartPos_ = initialLevel_.cartParking;
    gateOpen_ = (engineerPos_ == initialLevel_.plate);
    carryingCore_ = false;
    cartFrozen_ = false;
    result_ = ReplayResult::Running;
    engineerQueue_ = {};
    scoutQueue_ = {};
    runnerQueue_ = {};
    events_.clear();
    tickLogs_.clear();
}
Cell Simulation::position(Robot robot) const {
    switch (robot) {
    case Robot::Engineer: return engineerPos_;
    case Robot::Scout: return scoutPos_;
    case Robot::Runner: return runnerPos_;
    }
    return runnerPos_;
}
std::optional<Plans::Command> Simulation::nextCommand(Robot) const { return std::nullopt; }
std::string Simulation::formatTickSummary() const { return ""; }
std::queue<Plans::Command>& Simulation::queueFor(Robot robot) {
    switch (robot) {
    case Robot::Engineer: return engineerQueue_;
    case Robot::Scout: return scoutQueue_;
    case Robot::Runner: return runnerQueue_;
    }
    return runnerQueue_;
}
const std::queue<Plans::Command>& Simulation::queueFor(Robot robot) const {
    switch (robot) {
    case Robot::Engineer: return engineerQueue_;
    case Robot::Scout: return scoutQueue_;
    case Robot::Runner: return runnerQueue_;
    }
    return runnerQueue_;
}
Cell& Simulation::posRef(Robot robot) {
    switch (robot) {
    case Robot::Engineer: return engineerPos_;
    case Robot::Scout: return scoutPos_;
    case Robot::Runner: return runnerPos_;
    }
    return runnerPos_;
}
bool Simulation::isOccupiedByActor(Cell, std::optional<Robot>) const { return false; }
void Simulation::updateGateState() { gateOpen_ = (engineerPos_ == initialLevel_.plate); }

Level carveMaze7x7(std::mt19937&, MazeStats*) { return {}; }
std::optional<Level> generateLevel(unsigned int, GenerationReport&) { return std::nullopt; }
void setForceReject(bool) {}

} // namespace relay
