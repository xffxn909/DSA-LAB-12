#include "relay_sim.hpp"

#include <algorithm>
#include <memory>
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

// Appends a BFS route from the robot's last planned endpoint to `dest`.
// Rejects invalid/unreachable targets without modifying the existing plan.
bool Planner::appendRoute(Robot robot, Cell dest) {
    if (!inBounds(level_, dest)) {
        lastError_ = cellName(dest) + " is out of bounds";
        return false;
    }
    if (isWall(level_, dest)) {
        lastError_ = cellName(dest) + " is a wall";
        return false;
    }

    const Cell origin = plannedEnd(robot);
    const std::optional<std::vector<Cell>> route = findPath(level_, origin, dest);
    if (!route.has_value()) {
        lastError_ = cellName(dest) + " is unreachable from " + cellName(origin);
        return false;
    }

    // Empty route means origin == dest: adds zero moves and succeeds cleanly.
    std::vector<Plans::Command>& targetList = listFor(robot);
    for (const Cell step : *route) {
        targetList.push_back(step);
    }
    lastError_.clear();
    return true;
}

// Appends a one-tick Wait (std::nullopt) without changing plannedEnd().
void Planner::appendWait(Robot robot) {
    listFor(robot).push_back(std::nullopt);
    lastError_.clear();
}

// Clears only the specified robot's editable command list.
void Planner::clearPlan(Robot robot) {
    listFor(robot).clear();
    lastError_.clear();
}

void Planner::clearAll() { plans_ = {}; lastError_.clear(); }

// Returns the last Move destination in the robot's list, or its start cell if none.
Cell Planner::plannedEnd(Robot robot) const {
    const std::vector<Plans::Command>& cmds = listFor(robot);
    for (auto it = cmds.rbegin(); it != cmds.rend(); ++it) {
        if (it->has_value()) {
            return **it;
        }
    }
    return startFor(robot);
}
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

// Copies the three editable command lists into FIFO queues at the start of a run.
void Simulation::start(const Plans& plans) {
    reset();
    for (const auto& cmd : plans.engineer) {
        engineerQueue_.push(cmd);
    }
    for (const auto& cmd : plans.scout) {
        scoutQueue_.push(cmd);
    }
    for (const auto& cmd : plans.runner) {
        runnerQueue_.push(cmd);
    }
}

ReplayResult Simulation::stepTick() {
    if (result_ != ReplayResult::Running) {
        return result_;
    }

    ++tick_;
    const std::size_t tickEventStart = events_.size();

    auto formatCmdBrief = [](const std::optional<Plans::Command>& cmd) -> std::string {
        if (!cmd.has_value()) return "Empty";
        if (!cmd->has_value()) return "Wait";
        return "Move(" + cellName(**cmd) + ")";
    };

    const std::string preFronts =
        "E:" + formatCmdBrief(nextCommand(Robot::Engineer)) +
        " S:" + formatCmdBrief(nextCommand(Robot::Scout)) +
        " R:" + formatCmdBrief(nextCommand(Robot::Runner));

    const Robot order[3] = {Robot::Engineer, Robot::Scout, Robot::Runner};
    for (Robot r : order) {
        std::queue<Plans::Command>& q = queueFor(r);
        if (q.empty()) {
            continue;
        }

        const Cell from = posRef(r);
        const Plans::Command cmd = q.front();

        if (!cmd.has_value()) {
            // Wait consumes one tick and leaves the robot in place.
            q.pop();
            Event ev;
            ev.tick = tick_;
            ev.robot = r;
            ev.from = from;
            ev.attempted = from;
            ev.blocked = false;
            ev.line = "Tick " + std::to_string(tick_) + " | " + robotName(r) +
                      " at " + cellName(from) + " | Wait";
            events_.push_back(std::move(ev));
            continue;
        }

        const Cell dest = *cmd;
        std::string blockReason;

        if (!inBounds(initialLevel_, dest)) {
            blockReason = "out of bounds";
        } else if (isWall(initialLevel_, dest)) {
            blockReason = "wall";
        } else if (dest == initialLevel_.gate && !gateOpen_) {
            // Blocking applies only on entry; a robot inside a closed gate may leave.
            blockReason = "closed gate";
        } else {
            for (Robot other : order) {
                if (other != r && posRef(other) == dest) {
                    blockReason = robotName(other);
                    break;
                }
            }
            if (blockReason.empty() && dest == cartPos_) {
                blockReason = "cart";
            }
        }

        if (!blockReason.empty()) {
            // Blocked move: retain at the front of the queue for retry.
            Event ev;
            ev.tick = tick_;
            ev.robot = r;
            ev.from = from;
            ev.attempted = dest;
            ev.blocked = true;
            ev.reason = blockReason;
            ev.line = "Tick " + std::to_string(tick_) + " | " + robotName(r) +
                      " at " + cellName(from) + " | " + cellName(dest) +
                      " blocked by " + blockReason + " | Move retained";
            events_.push_back(std::move(ev));
            continue;
        }

        // Legal move: pop from queue, update position, and apply tile effects immediately.
        q.pop();
        posRef(r) = dest;
        std::string note;

        if (r == Robot::Engineer) {
            const bool wasOpen = gateOpen_;
            updateGateState();
            if (!wasOpen && gateOpen_) note = " (opened gate)";
            else if (wasOpen && !gateOpen_) note = " (closed gate)";
        } else if (r == Robot::Scout) {
            if (scoutPos_ == initialLevel_.switchTile && !cartFrozen_) {
                cartFrozen_ = true;
                note = " (froze cart at " + cellName(cartPos_) + ")";
            }
        } else if (r == Robot::Runner) {
            if (runnerPos_ == initialLevel_.core && !carryingCore_) {
                carryingCore_ = true;
                note = " (collected core)";
            }
            if (runnerPos_ == initialLevel_.exit && carryingCore_) {
                result_ = ReplayResult::Delivered;
                note = " (delivered core - WIN)";
            }
        }

        Event ev;
        ev.tick = tick_;
        ev.robot = r;
        ev.from = from;
        ev.attempted = dest;
        ev.blocked = false;
        ev.line = "Tick " + std::to_string(tick_) + " | " + robotName(r) +
                  " moved " + cellName(from) + " -> " + cellName(dest) + note;
        events_.push_back(std::move(ev));

        if (result_ == ReplayResult::Delivered) {
            break;
        }
    }

    // Moving cart alternates between parking tile and exit if unfrozen and mission still running.
    if (result_ == ReplayResult::Running && !cartFrozen_) {
        const Cell otherEndpoint =
            (cartPos_ == initialLevel_.cartParking) ? initialLevel_.exit : initialLevel_.cartParking;
        if (!isOccupiedByActor(otherEndpoint, std::nullopt)) {
            cartPos_ = otherEndpoint;
        }
    }

    if (result_ == ReplayResult::Running && tick_ >= tickLimit) {
        result_ = ReplayResult::Failed;
    }

    // Record concise per-tick summary line for console trace output.
    std::string resultStr = "Running";
    if (result_ == ReplayResult::Delivered) resultStr = "Delivered";
    else if (result_ == ReplayResult::Failed) resultStr = "Failed";

    std::string blockedSummary;
    for (std::size_t i = tickEventStart; i < events_.size(); ++i) {
        if (events_[i].blocked) {
            if (!blockedSummary.empty()) blockedSummary += "; ";
            blockedSummary += robotName(events_[i].robot) + "->" +
                              cellName(events_[i].attempted) + " (" + events_[i].reason + ")";
        }
    }
    if (blockedSummary.empty()) blockedSummary = "none";

    std::ostringstream oss;
    oss << "Tick " << tick_
        << " | Cmds[" << preFronts << "]"
        << " | Pos[E:" << cellName(engineerPos_)
        << " S:" << cellName(scoutPos_)
        << " R:" << cellName(runnerPos_)
        << " Cart:" << cellName(cartPos_) << (cartFrozen_ ? "(frozen)" : "(moving)") << "]"
        << " | Gate:" << (gateOpen_ ? "Open" : "Closed")
        << " | Core:" << (carryingCore_ ? "Carried" : cellName(initialLevel_.core))
        << " | Blocked:" << blockedSummary
        << " | Result:" << resultStr;
    tickLogs_.push_back(oss.str());

    return result_;
}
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
std::optional<Plans::Command> Simulation::nextCommand(Robot robot) const {
    const std::queue<Plans::Command>& q = queueFor(robot);
    if (q.empty()) {
        return std::nullopt;
    }
    return q.front();
}
std::string Simulation::formatTickSummary() const {
    if (tickLogs_.empty()) {
        return "Tick 0 | Initial state";
    }
    return tickLogs_.back();
}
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
bool Simulation::isOccupiedByActor(Cell target, std::optional<Robot> movingRobot) const {
    if ((!movingRobot || *movingRobot != Robot::Engineer) && engineerPos_ == target) return true;
    if ((!movingRobot || *movingRobot != Robot::Scout) && scoutPos_ == target) return true;
    if ((!movingRobot || *movingRobot != Robot::Runner) && runnerPos_ == target) return true;
    return false;
}
void Simulation::updateGateState() { gateOpen_ = (engineerPos_ == initialLevel_.plate); }

// Carves a 7x7 maze with iterative DFS using an explicit stack and the caller's RNG.
// Rooms occupy the 9 odd-row/odd-col coordinates; outer border stays walls.
Level carveMaze7x7(std::mt19937& rng, MazeStats* stats) {
    Level level{};
    level.terrain.assign(7, std::string(7, '#'));

    bool visited[7][7] = {};
    std::vector<Cell> stack;

    const Cell startRoom{1, 1};
    level.terrain[startRoom.row][startRoom.col] = '.';
    visited[startRoom.row][startRoom.col] = true;
    stack.push_back(startRoom);

    int visitedRooms = 1;
    int carvedPassages = 0;

    // Cardinal offsets two tiles away (up, right, down, left).
    constexpr int dRow[4] = {-2, 0, 2, 0};
    constexpr int dCol[4] = {0, 2, 0, -2};

    while (!stack.empty()) {
        const Cell curr = stack.back();
        std::vector<Cell> candidates;

        for (int dir = 0; dir < 4; ++dir) {
            const int nr = curr.row + dRow[dir];
            const int nc = curr.col + dCol[dir];
            if (nr >= 1 && nr <= 5 && nc >= 1 && nc <= 5 && !visited[nr][nc]) {
                candidates.push_back(Cell{nr, nc});
            }
        }

        if (!candidates.empty()) {
            // Use rng() % candidates.size() so sequence is standard-library-independent.
            const Cell next = candidates[rng() % candidates.size()];
            const Cell wall{(curr.row + next.row) / 2, (curr.col + next.col) / 2};
            level.terrain[wall.row][wall.col] = '.';
            level.terrain[next.row][next.col] = '.';
            visited[next.row][next.col] = true;
            ++visitedRooms;
            ++carvedPassages;
            stack.push_back(next);
        } else {
            stack.pop_back();
        }
    }

    if (stats != nullptr) {
        const BfsResult bfs = runBfs(level, startRoom);
        int reachable = 0;
        for (int r = 0; r < 7; ++r) {
            for (int c = 0; c < 7; ++c) {
                if (bfs.distance[r][c] != -1) {
                    ++reachable;
                }
            }
        }
        stats->visitedRooms = visitedRooms;
        stats->carvedPassages = carvedPassages;
        stats->reachableFloor = reachable;
    }

    return level;
}
namespace {
bool g_forceReject = false;
} // namespace

void setForceReject(bool enabled) {
    g_forceReject = enabled;
}

// Places objectives and validates a winning replay within a single budget of 100 attempts.
std::optional<Level> generateLevel(unsigned int seed, GenerationReport& out) {
    out = GenerationReport{};
    out.seed = seed;

    std::mt19937 rng(seed);
    constexpr int kMaxAttempts = 100;
    int attempts = 0;

    const std::vector<Cell> rooms = {
        {1, 1}, {1, 3}, {1, 5},
        {3, 1}, {3, 3}, {3, 5},
        {5, 1}, {5, 3}, {5, 5}
    };

    while (attempts < kMaxAttempts) {
        // Carving a maze is one attempt, even if it is rejected before placement.
        ++attempts;
        MazeStats stats{};
        Level level = carveMaze7x7(rng, &stats);
        if (stats.visitedRooms != 9 || stats.carvedPassages != 8 || stats.reachableFloor != 17) {
            continue;
        }

        const Cell runnerStart = rooms[rng() % rooms.size()];
        const BfsResult bfs = runBfs(level, runnerStart);

        // Pick farthest floor tile; row-major scan naturally breaks ties by smallest row then col.
        Cell farthest = runnerStart;
        int maxDist = -1;
        for (int r = 0; r < 7; ++r) {
            for (int c = 0; c < 7; ++c) {
                if (bfs.distance[r][c] > maxDist) {
                    maxDist = bfs.distance[r][c];
                    farthest = Cell{r, c};
                }
            }
        }

        if (maxDist < 5) {
            // Need at least 5 steps from start to parking so removing parking leaves >= 4 moves.
            continue;
        }

        std::vector<Cell> runnerRoute;
        for (Cell curr = farthest; !(curr == runnerStart); curr = bfs.parent[curr.row][curr.col]) {
            runnerRoute.push_back(curr);
        }
        runnerRoute.push_back(runnerStart);
        std::reverse(runnerRoute.begin(), runnerRoute.end());

        // Reserve final dead end for cart parking and preceding tile for exit.
        level.cartParking = runnerRoute.back();
        runnerRoute.pop_back();
        level.exit = runnerRoute.back();

        const int L = static_cast<int>(runnerRoute.size()) - 1;
        if (L < 4) {
            continue;
        }

        const int gateIdx = L / 2;
        const int coreIdx = gateIdx + 1;
        level.runner = runnerStart;
        level.gate = runnerRoute[gateIdx];
        level.core = runnerRoute[coreIdx];

        // Confirm core is unreachable with the gate closed and collect off-route reachable tiles.
        const BfsResult closedGateBfs = runBfs(level, runnerStart, level.gate);
        if (closedGateBfs.distance[level.core.row][level.core.col] != -1) {
            continue;
        }

        std::vector<Cell> reachable;
        for (int r = 0; r < 7; ++r) {
            for (int c = 0; c < 7; ++c) {
                if (closedGateBfs.distance[r][c] != -1) {
                    reachable.push_back(Cell{r, c});
                }
            }
        }

        const std::vector<SupportPlacement> placements = supportPlacements(reachable, runnerRoute);
        if (placements.empty()) {
            continue;
        }

        for (const SupportPlacement& p : placements) {
            if (attempts >= kMaxAttempts) {
                break;
            }
            // Every candidate placement consumes budget, including invalid routes.
            ++attempts;

            const auto engRoute = findPath(level, p.engineer, p.plate, level.gate);
            if (!engRoute.has_value()) {
                continue;
            }
            const auto scoutRoute = findPath(level, p.scout, p.switchTile, level.gate);
            if (!scoutRoute.has_value()) {
                continue;
            }

            if (attempts >= kMaxAttempts) {
                break;
            }
            // Replay validation is a separate attempt from choosing a placement.
            ++attempts;

            level.engineer = p.engineer;
            level.plate = p.plate;
            level.scout = p.scout;
            level.switchTile = p.switchTile;

            Plans directRoutes;
            directRoutes.engineer.assign(engRoute->begin(), engRoute->end());
            directRoutes.scout.assign(scoutRoute->begin(), scoutRoute->end());
            directRoutes.runner.assign(runnerRoute.begin() + 1, runnerRoute.end());

            // Build a brand-new Simulation instance inside ReplayHooks so player state is untouched.
            auto replaySim = std::make_shared<Simulation>(level);
            ReplayHooks hooks;
            hooks.start = [replaySim](const Level& lv, const Plans& pl) {
                replaySim->setLevel(lv);
                replaySim->start(pl);
            };
            hooks.step = [replaySim]() -> ReplayResult {
                if (g_forceReject) {
                    return ReplayResult::Failed;
                }
                return replaySim->stepTick();
            };

            const std::optional<WinningReplay> win = validateReplay(level, directRoutes, hooks);
            if (win.has_value() && !g_forceReject) {
                int delay = 0;
                for (const auto& cmd : win->plans.scout) {
                    if (!cmd.has_value()) {
                        ++delay;
                    } else {
                        break;
                    }
                }

                out.attempt = attempts;
                out.totalAttempts = attempts;
                out.visitedRooms = stats.visitedRooms;
                out.carvedPassages = stats.carvedPassages;
                out.reachableFloor = stats.reachableFloor;
                out.routeLength = L;
                out.gateIndex = gateIdx;
                out.coreIndex = coreIdx;
                out.scoutDelay = delay;
                out.deliveryTick = win->deliveryTick;
                out.winningPlans = win->plans;
                out.failureMessage.clear();
                return level;
            }
        }

    }
    out.attempt = 0;
    out.totalAttempts = attempts;
    out.failureMessage = "Generation failed: exhausted " + std::to_string(kMaxAttempts) +
                         " attempts for seed " + std::to_string(seed) +
                         " (fixed map remains playable).";
    return std::nullopt;
}

} // namespace relay
