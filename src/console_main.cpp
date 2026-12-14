#include "relay_sim.hpp"

#include <iostream>
#include <string>
#include <vector>

namespace {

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
    planner.appendRoute(relay::Robot::Runner, {2, 4});   // E3 (via B3, C3, D3, E3)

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

    // Demonstrate clearPlan on a single robot without affecting others.
    planner.clearPlan(relay::Robot::Scout);
    std::cout << "After clearPlan(Scout) -> Scout list: " << formatCmdList(planner.plans().scout)
              << " | plannedEnd: " << relay::cellName(planner.plannedEnd(relay::Robot::Scout)) << "\n";
    std::cout << "Runner list preserved: " << formatCmdList(planner.plans().runner) << "\n";
}

void runTask3Demo() {
    std::cout << "=== Task 3: Simulation Tick, Events, and Reset ===\n";
    const relay::Level lvl = relay::trainingLevel();
    relay::Plans broken = relay::trainingPlan();
    // Use broken plan briefly to demonstrate a blocked move, event log, and reset().
    broken.engineer = {relay::Cell{1, 1}, relay::Cell{1, 0}};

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

} // namespace

int main(int argc, char** argv) {
    const std::string mode = (argc > 1) ? argv[1] : "all";
    if (mode == "task1") {
        runTask1Demo();
    } else if (mode == "task2") {
        runTask2Demo();
    } else if (mode == "task3") {
        runTask3Demo();
    } else {
        runTask1Demo();
        std::cout << "\n";
        runTask2Demo();
        std::cout << "\n";
        runTask3Demo();
    }
    return 0;
}
