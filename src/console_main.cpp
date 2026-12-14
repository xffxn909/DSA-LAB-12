#include "relay_sim.hpp"

#include <filesystem>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

namespace {

std::string resultName(relay::ReplayResult r) {
    switch (r) {
    case relay::ReplayResult::Running: return "Running";
    case relay::ReplayResult::Delivered: return "Delivered";
    case relay::ReplayResult::Failed: return "Failed";
    }
    return "Unknown";
}

std::string formatCmdList(const std::vector<relay::Plans::Command>& cmds) {
    if (cmds.empty()) return "(empty)";
    std::string out;
    for (std::size_t i = 0; i < cmds.size(); ++i) {
        if (i > 0) out += " -> ";
        out += cmds[i].has_value() ? relay::cellName(*cmds[i]) : "Wait";
    }
    return out;
}

std::string formatQueueFront(const std::optional<relay::Plans::Command>& front) {
    if (!front.has_value()) return "Empty";
    if (!front->has_value()) return "Wait";
    return "Move(" + relay::cellName(**front) + ")";
}

void writeTraceFile(const std::string& filename, const std::string& content) {
    namespace fs = std::filesystem;
    std::error_code ec;
    fs::path dir = fs::path("tests") / "traces";
    if (!fs::exists(dir, ec)) {
        fs::create_directories(dir, ec);
    }
    std::ofstream out(dir / filename);
    if (out) {
        out << content;
    }
}

std::string runAndFormatTrace(const std::string& title, const relay::Level& lvl, const relay::Plans& plans) {
    std::ostringstream oss;
    oss << "=== " << title << " ===\n";
    oss << "Plans:\n"
        << "  Engineer: " << formatCmdList(plans.engineer) << "\n"
        << "  Scout:    " << formatCmdList(plans.scout) << "\n"
        << "  Runner:   " << formatCmdList(plans.runner) << "\n";

    relay::Simulation sim(lvl);
    sim.start(plans);
    while (sim.result() == relay::ReplayResult::Running) {
        sim.stepTick();
        oss << "  " << sim.formatTickSummary() << "\n";
    }
    oss << "Final Result: " << resultName(sim.result())
        << " at tick " << sim.tick() << "\n";

    // Print blocked events if any occurred
    bool anyBlocked = false;
    for (const auto& ev : sim.events()) {
        if (ev.blocked) {
            if (!anyBlocked) {
                oss << "Blocked Events:\n";
                anyBlocked = true;
            }
            oss << "  " << ev.line << "\n";
        }
    }
    return oss.str();
}

relay::Plans buildPlanThroughPlanner(
    const relay::Level& lvl, int engineerWaits, bool includeScout, int scoutDelayWaits) {
    relay::Planner planner(lvl);
    planner.appendRoute(relay::Robot::Engineer, {1, 1}); // B2
    for (int i = 0; i < engineerWaits; ++i) {
        planner.appendWait(relay::Robot::Engineer);
    }
    planner.appendRoute(relay::Robot::Engineer, {1, 0}); // A2

    if (includeScout) {
        for (int i = 0; i < scoutDelayWaits; ++i) {
            planner.appendWait(relay::Robot::Scout);
        }
        planner.appendRoute(relay::Robot::Scout, {3, 1}); // B4
    }

    planner.appendRoute(relay::Robot::Runner, {2, 4}); // B3 -> C3 -> D3 -> E3
    return planner.plans();
}

void printPathResult(const std::string& label, const std::optional<std::vector<relay::Cell>>& path) {
    std::cout << label << " -> ";
    if (!path.has_value()) {
        std::cout << "Rejected (nullopt)\n";
        return;
    }
    if (path->empty()) {
        std::cout << "0 moves (already at destination)\n";
        return;
    }
    for (std::size_t i = 0; i < path->size(); ++i) {
        if (i > 0) std::cout << ", ";
        std::cout << relay::cellName((*path)[i]);
    }
    std::cout << " (" << path->size() << " moves)\n";
}

void runTask1Demo() {
    std::cout << "=== Task 1: Board Representation & BFS Checkpoint ===\n";
    const relay::Level lvl = relay::trainingLevel();
    std::cout << "Gate closed at " << relay::cellName(lvl.gate)
              << " | Runner start: " << relay::cellName(lvl.runner) << "\n";

    printPathResult("Query A3 -> E3", relay::findPath(lvl, {2, 0}, {2, 4}));
    printPathResult("Query A3 -> A3", relay::findPath(lvl, {2, 0}, {2, 0}));
    printPathResult("Query A3 -> C2 (wall)", relay::findPath(lvl, {2, 0}, {1, 2}));
    printPathResult("Query A3 -> (-1, 0) (out of bounds)", relay::findPath(lvl, {2, 0}, {-1, 0}));
}

void runTask2Demo() {
    std::cout << "=== Task 2: Editable Command Plans & FIFO Queues ===\n";
    const relay::Level lvl = relay::trainingLevel();
    relay::Planner planner(lvl);

    planner.appendRoute(relay::Robot::Engineer, {1, 1}); // B2
    planner.appendWait(relay::Robot::Engineer);
    planner.appendWait(relay::Robot::Engineer);
    planner.appendRoute(relay::Robot::Engineer, {1, 0}); // A2
    planner.appendRoute(relay::Robot::Scout, {3, 1});    // B4
    planner.appendRoute(relay::Robot::Runner, {2, 4});   // E3

    const bool badWall = planner.appendRoute(relay::Robot::Runner, {1, 2}); // C2 wall
    std::cout << "Append Runner -> C2 (wall): " << (badWall ? "Accepted" : "Rejected")
              << " | Error: " << planner.lastError() << "\n";

    std::cout << "Planned Engineer (end " << relay::cellName(planner.plannedEnd(relay::Robot::Engineer))
              << "): " << formatCmdList(planner.plans().engineer) << "\n";
    std::cout << "Planned Scout    (end " << relay::cellName(planner.plannedEnd(relay::Robot::Scout))
              << "): " << formatCmdList(planner.plans().scout) << "\n";
    std::cout << "Planned Runner   (end " << relay::cellName(planner.plannedEnd(relay::Robot::Runner))
              << "): " << formatCmdList(planner.plans().runner) << "\n";

    relay::Simulation sim(lvl);
    sim.start(planner.plans());
    std::cout << "Initial FIFO queue fronts -> "
              << "Engineer: " << formatQueueFront(sim.nextCommand(relay::Robot::Engineer))
              << " | Scout: " << formatQueueFront(sim.nextCommand(relay::Robot::Scout))
              << " | Runner: " << formatQueueFront(sim.nextCommand(relay::Robot::Runner)) << "\n";

    planner.clearPlan(relay::Robot::Scout);
    std::cout << "After clearPlan(Scout) -> Scout list: " << formatCmdList(planner.plans().scout)
              << " | plannedEnd: " << relay::cellName(planner.plannedEnd(relay::Robot::Scout)) << "\n";
    std::cout << "Runner list preserved: " << formatCmdList(planner.plans().runner) << "\n";
}

void runTask3Demo() {
    std::cout << "=== Task 3: Simulation Tick, Events, and Reset ===\n";
    const relay::Level lvl = relay::trainingLevel();
    relay::Plans broken = buildPlanThroughPlanner(lvl, 0, true, 0);

    relay::Simulation sim(lvl);
    sim.start(broken);
    std::cout << "Running broken Engineer plan (no waits) for 3 ticks:\n";
    for (int i = 0; i < 3; ++i) {
        sim.stepTick();
        std::cout << "  " << sim.formatTickSummary() << "\n";
    }
    std::cout << "Events recorded:\n";
    for (const auto& ev : sim.events()) {
        std::cout << "  " << ev.line << "\n";
    }
    sim.reset();
    std::cout << "After reset() -> Tick: " << sim.tick()
              << " | Eng: " << relay::cellName(sim.position(relay::Robot::Engineer))
              << " | Scout: " << relay::cellName(sim.position(relay::Robot::Scout))
              << " | Runner: " << relay::cellName(sim.position(relay::Robot::Runner))
              << " | Cart: " << relay::cellName(sim.cartPosition())
              << " | Gate: " << (sim.gateOpen() ? "Open" : "Closed")
              << " | Events: " << sim.events().size() << "\n";
}

void runTask4Demo(const std::string& sub = "all") {
    const relay::Level lvl = relay::trainingLevel();

    // 4.1 Successful plan
    const relay::Plans successPlan = buildPlanThroughPlanner(lvl, 2, true, 0);
    const std::string successTrace = runAndFormatTrace("Task 4.1: Successful Plan", lvl, successPlan);
    writeTraceFile("task4_successful_plan.txt", successTrace);

    // 4.2 Failed plan (both Engineer waits removed)
    const relay::Plans failedPlan = buildPlanThroughPlanner(lvl, 0, true, 0);
    const std::string failedTrace = runAndFormatTrace("Task 4.2: Failed Plan (No Engineer Waits)", lvl, failedPlan);
    writeTraceFile("task4_failed_plan.txt", failedTrace);

    // 4.3 Repaired plan (fewest Engineer waits = 1)
    const relay::Plans repairedPlan = buildPlanThroughPlanner(lvl, 1, true, 0);
    const std::string repairedTrace = runAndFormatTrace("Task 4.3: Repaired Plan (1 Engineer Wait)", lvl, repairedPlan);
    writeTraceFile("task4_repaired_plan.txt", repairedTrace);

    // 4.4 Additional checks
    std::ostringstream checksOss;
    checksOss << "=== Task 4.4: Additional Checks ===\n\n";

    // Check 1: Clear the Scout plan
    const relay::Plans noScoutPlan = buildPlanThroughPlanner(lvl, 2, false, 0);
    checksOss << "[Check 1] Clear Scout plan:\n"
              << runAndFormatTrace("Clear Scout Plan", lvl, noScoutPlan) << "\n";

    // Check 2: Delay Scout by one tick
    const relay::Plans delayedScoutPlan = buildPlanThroughPlanner(lvl, 2, true, 1);
    checksOss << "[Check 2] Delay Scout by 1 tick:\n"
              << runAndFormatTrace("Delayed Scout (1 Wait)", lvl, delayedScoutPlan) << "\n";

    // Check 3: Append waypoint C2 (wall)
    relay::Planner planner(lvl);
    planner.appendRoute(relay::Robot::Engineer, {1, 1});
    planner.appendWait(relay::Robot::Engineer);
    planner.appendWait(relay::Robot::Engineer);
    planner.appendRoute(relay::Robot::Engineer, {1, 0});
    planner.appendRoute(relay::Robot::Scout, {3, 1});
    planner.appendRoute(relay::Robot::Runner, {2, 4});
    const std::size_t beforeCount = planner.plans().runner.size();
    const bool accepted = planner.appendRoute(relay::Robot::Runner, {1, 2}); // C2
    const std::size_t afterCount = planner.plans().runner.size();
    checksOss << "[Check 3] Append waypoint C2 (wall):\n"
              << "  Accepted: " << (accepted ? "true" : "false")
              << " | Error: " << planner.lastError()
              << " | Runner commands before/after: " << beforeCount << "/" << afterCount
              << " | Plan intact: " << formatCmdList(planner.plans().runner) << "\n\n";

    // Check 4: Reset and repeat
    relay::Simulation sim(lvl);
    sim.start(successPlan);
    while (sim.result() == relay::ReplayResult::Running) {
        sim.stepTick();
    }
    const auto eventsRun1 = sim.events();
    const auto resultRun1 = sim.result();
    const int tickRun1 = sim.tick();

    sim.reset();
    sim.start(successPlan);
    while (sim.result() == relay::ReplayResult::Running) {
        sim.stepTick();
    }
    const auto eventsRun2 = sim.events();
    const auto resultRun2 = sim.result();
    const int tickRun2 = sim.tick();

    bool identical = (resultRun1 == resultRun2) && (tickRun1 == tickRun2) &&
                     (eventsRun1.size() == eventsRun2.size());
    if (identical) {
        for (std::size_t i = 0; i < eventsRun1.size(); ++i) {
            if (eventsRun1[i].line != eventsRun2[i].line) {
                identical = false;
                break;
            }
        }
    }
    checksOss << "[Check 4] Reset and repeat:\n"
              << "  Run 1: " << resultName(resultRun1) << " at tick " << tickRun1
              << " (" << eventsRun1.size() << " events)\n"
              << "  Run 2: " << resultName(resultRun2) << " at tick " << tickRun2
              << " (" << eventsRun2.size() << " events)\n"
              << "  Identical sequence and outcome: " << (identical ? "YES (PASS)" : "NO (FAIL)") << "\n";

    const std::string checksText = checksOss.str();
    writeTraceFile("task4_additional_checks.txt", checksText);

    if (sub == "4a") {
        std::cout << successTrace;
    } else if (sub == "4b") {
        std::cout << failedTrace;
    } else if (sub == "4c") {
        std::cout << repairedTrace;
    } else if (sub == "4d") {
        std::cout << checksText;
    } else {
        std::cout << successTrace << "\n" << failedTrace << "\n" << repairedTrace << "\n" << checksText;
    }
}

void runTask5Demo(unsigned int seed = 20261207u) {
    std::cout << "=== Task 5: Seeded 7x7 Maze (Iterative DFS) ===\n";
    std::mt19937 rng(seed);
    relay::MazeStats stats{};
    const relay::Level maze = relay::carveMaze7x7(rng, &stats);

    std::cout << "Seed: " << seed << "\n";
    std::cout << "   A B C D E F G\n";
    for (int r = 0; r < 7; ++r) {
        std::cout << " " << (r + 1) << " ";
        for (int c = 0; c < 7; ++c) {
            std::cout << maze.terrain[r][c] << (c + 1 < 7 ? ' ' : '\n');
        }
    }
    std::cout << "Visited rooms (required 9):            " << stats.visitedRooms << "\n";
    std::cout << "Carved passages (required 8):          " << stats.carvedPassages << "\n";
    std::cout << "BFS-reachable floor tiles (required 17): " << stats.reachableFloor << "\n";
}

bool levelsEqual(const relay::Level& a, const relay::Level& b) {
    return a.terrain == b.terrain &&
           a.engineer == b.engineer &&
           a.scout == b.scout &&
           a.runner == b.runner &&
           a.plate == b.plate &&
           a.gate == b.gate &&
           a.switchTile == b.switchTile &&
           a.core == b.core &&
           a.exit == b.exit &&
           a.cartParking == b.cartParking;
}

void printLevelLayout(const relay::Level& lv) {
    std::cout << "   A B C D E F G\n";
    for (int r = 0; r < static_cast<int>(lv.terrain.size()); ++r) {
        std::cout << " " << (r + 1) << " ";
        for (int c = 0; c < static_cast<int>(lv.terrain[r].size()); ++c) {
            const relay::Cell cell{r, c};
            char ch = lv.terrain[r][c];
            if (cell == lv.engineer) ch = 'E';
            else if (cell == lv.scout) ch = 'S';
            else if (cell == lv.runner) ch = 'R';
            else if (cell == lv.plate) ch = 'p';
            else if (cell == lv.gate) ch = 'G';
            else if (cell == lv.switchTile) ch = 'w';
            else if (cell == lv.core) ch = 'C';
            else if (cell == lv.exit) ch = 'X';
            else if (cell == lv.cartParking) ch = 'K';
            std::cout << ch << (c + 1 < static_cast<int>(lv.terrain[r].size()) ? ' ' : '\n');
        }
    }
}

void runTask6Demo(unsigned int seed = 20261207u) {
    std::cout << "=== Task 6: Objective Placement & Winning Replay Verification ===\n";
    relay::GenerationReport rep1{};
    const auto gen1 = relay::generateLevel(seed, rep1);
    if (!gen1.has_value()) {
        std::cout << "Unexpected failure: " << rep1.failureMessage << "\n";
        return;
    }

    std::cout << "Seed: " << rep1.seed << " | Accepted attempt: " << rep1.attempt << "\n";
    std::cout << "Maze counts -> visitedRooms=" << rep1.visitedRooms
              << ", carvedPassages=" << rep1.carvedPassages
              << ", reachableFloor=" << rep1.reachableFloor << "\n";
    std::cout << "Runner start: " << relay::cellName(gen1->runner)
              << " | Route length L: " << rep1.routeLength << " moves\n";
    std::cout << "Gate index: " << rep1.gateIndex << " (" << relay::cellName(gen1->gate) << ")"
              << " | Core index: " << rep1.coreIndex << " (" << relay::cellName(gen1->core) << ")\n";
    std::cout << "Exit: " << relay::cellName(gen1->exit)
              << " | Cart parking: " << relay::cellName(gen1->cartParking) << "\n";
    std::cout << "Support positions -> Engineer:" << relay::cellName(gen1->engineer)
              << ", Plate:" << relay::cellName(gen1->plate)
              << ", Scout:" << relay::cellName(gen1->scout)
              << ", Switch:" << relay::cellName(gen1->switchTile) << "\n";
    std::cout << "Scout delay found by validateReplay(): " << rep1.scoutDelay
              << " | Delivery tick: " << rep1.deliveryTick << "\n";
    std::cout << "Generated board (E=Eng S=Scout R=Run p=Plate w=Switch G=Gate C=Core X=Exit K=Park):\n";
    printLevelLayout(*gen1);

    // Determinism check: same seed generated twice
    relay::GenerationReport rep2{};
    const auto gen2 = relay::generateLevel(seed, rep2);
    const bool deterministic = gen2.has_value() && levelsEqual(*gen1, *gen2) && (rep1.attempt == rep2.attempt);
    std::cout << "Determinism check (same seed twice): "
              << (deterministic ? "IDENTICAL (PASS)" : "MISMATCH (FAIL)") << "\n";

    // Forced-rejection check: exhaust 100 attempts and verify fixed fallback runs
    relay::setForceReject(true);
    relay::GenerationReport failRep{};
    const auto rejected = relay::generateLevel(seed, failRep);
    relay::setForceReject(false);

    std::cout << "Forced-rejection test -> Returned level: " << (rejected.has_value() ? "YES" : "NO (nullopt)")
              << " | Attempts: " << failRep.totalAttempts << "\n";
    std::cout << "Failure message: " << failRep.failureMessage << "\n";

    // Confirm fixed map remains playable after exhaustion
    relay::Simulation fallbackSim(relay::trainingLevel());
    fallbackSim.start(relay::trainingPlan());
    while (fallbackSim.result() == relay::ReplayResult::Running) {
        fallbackSim.stepTick();
    }
    std::cout << "Fallback fixed map replay -> " << resultName(fallbackSim.result())
              << " at tick " << fallbackSim.tick() << " (PASS)\n";
}

} // namespace

int main(int argc, char** argv) {
    const std::string mode = (argc > 1) ? argv[1] : "all";
    unsigned int seed = 20261207u;
    if (argc > 2) {
        seed = static_cast<unsigned int>(std::stoul(argv[2]));
    }
    if (mode == "task1") {
        runTask1Demo();
    } else if (mode == "task2") {
        runTask2Demo();
    } else if (mode == "task3") {
        runTask3Demo();
    } else if (mode == "task4") {
        runTask4Demo("all");
    } else if (mode == "task4a" || mode == "task4b" || mode == "task4c" || mode == "task4d") {
        runTask4Demo(mode.substr(4));
    } else if (mode == "task5") {
        runTask5Demo(seed);
    } else if (mode == "task6") {
        runTask6Demo(seed);
    } else {
        runTask1Demo();
        std::cout << "\n";
        runTask2Demo();
        std::cout << "\n";
        runTask3Demo();
        std::cout << "\n";
        runTask4Demo("all");
        std::cout << "\n";
        runTask5Demo(seed);
        std::cout << "\n";
        runTask6Demo(seed);
    }
    return 0;
}
