#include "relay_sim.hpp"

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

bool inBounds(const Level&, Cell) { return false; }
bool isWall(const Level&, Cell) { return true; }
BfsResult runBfs(const Level&, Cell, std::optional<Cell>) { return {}; }
std::optional<std::vector<Cell>> findPath(const Level&, Cell, Cell, std::optional<Cell>) { return std::nullopt; }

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
